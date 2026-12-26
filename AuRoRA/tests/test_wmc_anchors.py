"""Working memory handles absent and opposed episodic anchors."""
from types import SimpleNamespace
from pathlib import Path
import sys
import pytest

for package in ("scs", "hrs", "gms"):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / package))

pytest.importorskip('rclpy')
from scs.wmc import WorkingMemoryCortex


def test_missing_anchors_do_not_crash():
    wmc = WorkingMemoryCortex.__new__(WorkingMemoryCortex)
    pmt = SimpleNamespace(vector=[1.0, 0.0])
    assert wmc._static_anchor_gate(pmt, None) == (0.0, 1.0)
    assert wmc._static_anchor_gate(pmt, []) == (0.0, 1.0)


def test_opposed_anchor_keeps_depth_and_novelty_in_range():
    wmc = WorkingMemoryCortex.__new__(WorkingMemoryCortex)
    pmt = SimpleNamespace(vector=[1.0, 0.0])
    assert wmc._static_anchor_gate(pmt, [[-1.0, 0.0]]) == (0.0, 1.0)
    assert wmc._static_anchor_gate(pmt, [[1.0, 0.0]]) == (1.0, 0.0)


def test_regular_memories_do_not_join_reserved_anchor_cluster():
    from unittest.mock import Mock
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    when = __import__('datetime').datetime.now(__import__('datetime').timezone.utc)
    anchored = SimpleNamespace(anchored=True, vector=[1.0, 0.0], generated_at=when, cluster_id=-1)
    ordinary = SimpleNamespace(anchored=False, vector=[1.0, 0.0], generated_at=when, cluster_id=-1)
    assert wmc._semantic_clustering(anchored) == 0
    assert wmc._semantic_clustering(ordinary) == 1


def test_forgetting_clears_cluster_state():
    from unittest.mock import Mock
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    wmc._cluster_registry[1] = [[1.0]]
    wmc._cluster_ages[1] = object()
    wmc.forget_pmt_schema()
    assert not wmc._cluster_registry
    assert not wmc._cluster_ages
    assert wmc._dynamic_anchor is None


def test_eviction_respects_anchor_flag_after_induction():
    from unittest.mock import Mock
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock(), pmt_slot_limit=1, pmt_slot_buffer=1)
    protected = SimpleNamespace(anchored=True, cluster_id=1, retention_score=0.0, chunk_count=1, vector=[])
    regular = SimpleNamespace(anchored=False, cluster_id=2, retention_score=1.0, chunk_count=1, vector=[])
    wmc._pmt_slot.extend([protected, regular])
    wmc._sustained_chunks = 2
    assert wmc._evict_pmt(1) == [regular]


def test_coordinator_accepts_working_memory_eviction_list():
    import asyncio
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger = Mock()
    node._chunk_sampler = Mock()
    node._static_anchors = None
    node._dynamic_anchor = None
    node._encoding_engine = Mock()
    node.wmc = Mock()
    pmt = SimpleNamespace(trace='full exchange', vector=[], retention_score=0.0)
    node.wmc.induce.return_value = pmt
    node.wmc.fill_pmt.return_value = []
    node._score_pmt_at_induction = Mock(return_value=(False, 0.6))
    asyncio.run(node.register_memory(SimpleNamespace(text='hello', role='assistant')))
    node.wmc.fill_pmt.assert_called_once_with(pmt)
    assert pmt.retention_score == 0.6
    assert node.wmc.induce.call_args.kwargs['encode_vector'] == node._encoding_engine.encode_engram


def test_evicted_trace_uses_generated_at_for_binding():
    from datetime import datetime, timezone
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger = Mock()
    node.emc = Mock()
    timestamp = datetime(2026, 1, 2, tzinfo=timezone.utc)
    node._bind_to_episodic_buffer([SimpleNamespace(user_id='oppa', generated_at=timestamp, trace='hello')])
    node.emc.bind_pmt.assert_called_once_with(user_id='oppa', timestamp=timestamp.isoformat(), trace='hello')


def test_consecutive_user_turns_pair_without_missing_signal_fields():
    from unittest.mock import Mock
    from gms.csb import SSS
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    wmc.chunk_sampler.probe.return_value = 4
    assert wmc.induce(SSS(role='user', content='First', user_id='oppa', salience=0.3), None) is None
    assert wmc.induce(SSS(role='user', content='Second', user_id='oppa', salience=0.8), None) is None
    completed = wmc.induce(SSS(role='assistant', content='Hello', user_id='oppa'), None)
    assert completed.salience_score == 0.8
    assert 'First' in completed.trace and 'Second' in completed.trace and 'Hello' in completed.trace
    assert completed.chunk_count == 4


def test_user_and_assistant_exchange_reaches_episodic_binding():
    import asyncio
    from concurrent.futures import ThreadPoolExecutor
    from unittest.mock import Mock
    from gms.csb import SSS
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger = Mock()
    node._chunk_sampler = Mock()
    node._chunk_sampler.probe.return_value = 4
    node._static_anchors = None
    node._dynamic_anchor = None
    node._encoding_engine = Mock()
    node._encoding_engine.encode_engram.return_value = [1.0, 0.0]
    node.wmc = WorkingMemoryCortex(logger=node.logger, chunk_sampler=node._chunk_sampler)
    node.emc = Mock()
    node._score_pmt_at_induction = Mock(return_value=(True, 0.8))
    with ThreadPoolExecutor(max_workers=1) as executor:
        node._executor = executor
        async def exchange():
            await node.register_memory(SSS(role='user', content='Hi', user_id='oppa'))
            await node.register_memory(SSS(role='assistant', content='Hello', user_id='oppa'))
        asyncio.run(exchange())
    pmt = node.wmc.recall_pmt_schema()[0]
    assert pmt.vector == [1.0, 0.0]
    assert pmt.anchored
    assert 'Hi' in pmt.trace and 'Hello' in pmt.trace
    assert node.emc.bind_pmt.call_args.kwargs == {
        'user_id': 'oppa', 'timestamp': pmt.generated_at.isoformat(), 'trace': pmt.trace}
    assert pmt.episodic_bound


def test_cluster_collapse_moves_vectors_and_preserves_unmatched_clusters():
    from datetime import datetime, timedelta, timezone
    from unittest.mock import Mock
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    now = datetime.now(timezone.utc)
    old = SimpleNamespace(cluster_id=1, vector=[1.0, 0.0])
    wmc._pmt_slot.append(old)
    wmc._cluster_registry = {1: [[1.0, 0.0]], 2: [[0.9, 0.1]], 3: []}
    wmc._cluster_ages = {1: now - timedelta(seconds=2), 2: now - timedelta(seconds=1), 3: now}
    wmc._collapse_oldest_cluster(exclude_id=3)
    assert old.cluster_id == 2
    assert wmc._cluster_registry[2] == [[0.9, 0.1], [1.0, 0.0]]
    assert 1 not in wmc._cluster_registry

    old.cluster_id = 2
    old.vector = []
    wmc._collapse_oldest_cluster(exclude_id=3)
    assert old.cluster_id == 2
    assert 2 in wmc._cluster_registry


def test_close_flushes_timestamp_and_always_drains_pending_work():
    from datetime import datetime, timezone
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.emc, node.wmc = Mock(), Mock(), Mock()
    node._score_pmt_at_induction = Mock(return_value=(True, 1.0))
    timestamp = datetime(2026, 1, 2, tzinfo=timezone.utc)
    node.wmc.forget_pmt_schema.return_value = [SimpleNamespace(user_id='oppa', generated_at=timestamp, trace='hello')]
    node.close()
    node.emc.bind_pmt.assert_called_once_with(user_id='oppa', timestamp=timestamp.isoformat(), trace='hello')
    node.emc.drain_encoding_cycle.assert_called_once()
    node.emc.terminate.assert_called_once()
    node.emc.reset_mock()
    node.wmc.forget_pmt_schema.return_value = []
    node.close()
    node.emc.drain_encoding_cycle.assert_called_once()
    node.emc.terminate.assert_called_once()


def test_timeout_does_not_stage_late_episode(monkeypatch):
    import asyncio
    import threading
    from concurrent.futures import ThreadPoolExecutor
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore, SCS
    from scs.emc import EpisodicBuffer
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.wmc, node.emc, node._chunk_sampler = Mock(), Mock(), Mock(), Mock()
    node._chunk_sampler.probe.return_value = 1
    node.wmc.recall_pmt_schema.return_value = []
    node.wmc.reinstate_pmt_schema.return_value = []
    node.emc.episodic_buffer = EpisodicBuffer()
    release = threading.Event()
    seen = []
    def lookup(user, cue, stage, threshold):
        seen.append(stage)
        release.wait(2)
        return [SimpleNamespace(date='2026-01-02', trace='old reply', encoding=b'')]
    node.emc.reinstate_episodes.side_effect = lookup
    node.emc.stage_reinstated_episodes.side_effect = lambda episodes: [
        node.emc.episodic_buffer.stage_single_episode({'role': 'system', 'content': e.trace}) for e in episodes
    ]
    monkeypatch.setattr(SCS.EMC, 'RECALL_TIMEOUT', 0.02)
    with ThreadPoolExecutor(max_workers=1) as executor:
        node._executor = executor
        try:
            context = asyncio.run(node.assemble_memory_context('oppa', 'hello'))
            assert context == []
        finally:
            release.set()
    assert seen == [False]
    assert node.emc.episodic_buffer.assess_recall_stream() == []


def test_reset_clears_stale_dynamic_anchor():
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.wmc = Mock(), Mock()
    node._dynamic_anchor = [1.0]
    node._build_dynamic_anchor([], [])
    assert node._dynamic_anchor is None
    node._dynamic_anchor = [1.0]
    node.forget_memory()
    assert node._dynamic_anchor is None


def test_recall_can_run_without_staging_until_result_is_accepted():
    from unittest.mock import Mock
    from scs.emc import EpisodicBuffer, EpisodicMemoryCortex
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    episode = SimpleNamespace(relevancy=1.0, date='2026-01-02', trace='a memory')
    emc.recall_episodes = Mock(return_value=[episode])
    emc._episodic_scaffold = Mock()
    emc._episodic_scaffold.fragment.side_effect = lambda value: value
    emc._episodic_scaffold.sequence.side_effect = lambda value: value
    emc.episodic_buffer = EpisodicBuffer()
    result = emc.reinstate_episodes('oppa', 'hello', False)
    assert result == [episode]
    assert emc.episodic_buffer.assess_recall_stream() == []
    emc.stage_reinstated_episodes(result)
    assert 'a memory' in emc.episodic_buffer.assess_recall_stream()[0]['content']


def test_failed_eviction_binding_does_not_drop_following_memories():
    from datetime import datetime, timezone
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.emc = Mock(), Mock()
    node.emc.bind_pmt.side_effect = [RuntimeError('one failure'), True]
    when = datetime(2026, 1, 2, tzinfo=timezone.utc)
    traces = [SimpleNamespace(user_id='oppa', generated_at=when, trace=text) for text in ('first', 'second')]
    node._bind_to_episodic_buffer(traces)
    assert node.emc.bind_pmt.call_count == 2
    assert node.emc.bind_pmt.call_args.kwargs['trace'] == 'second'


def test_recall_error_still_returns_working_context():
    import asyncio
    from concurrent.futures import ThreadPoolExecutor
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    from scs.emc import EpisodicBuffer
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.wmc, node.emc, node._chunk_sampler = Mock(), Mock(), Mock(), Mock()
    node._chunk_sampler.probe.return_value = 1
    node.wmc.recall_pmt_schema.return_value = []
    node.wmc.reinstate_pmt_schema.return_value = [{'role': 'user', 'content': 'working memory'}]
    node.emc.episodic_buffer = EpisodicBuffer()
    node.emc.reinstate_episodes.side_effect = OSError('temporarily unavailable')
    with ThreadPoolExecutor(max_workers=1) as executor:
        node._executor = executor
        context = asyncio.run(node.assemble_memory_context('oppa', 'hello'))
    assert context == [{'role': 'user', 'content': 'working memory'}]
    node.logger.warning.assert_called()


def test_concurrent_binding_and_close_write_one_copy():
    import threading
    from concurrent.futures import ThreadPoolExecutor
    from datetime import datetime, timezone
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.wmc, node.emc = Mock(), Mock(), Mock()
    node._score_pmt_at_induction = Mock(return_value=(True, 1.0))
    pmt = SimpleNamespace(user_id='oppa', generated_at=datetime.now(timezone.utc), trace='hello')
    node.wmc.forget_pmt_schema.return_value = [pmt]
    entered, release, closed = threading.Event(), threading.Event(), threading.Event()
    def bind(**kwargs):
        entered.set()
        assert release.wait(2)
        return True
    node.emc.bind_pmt.side_effect = bind
    with ThreadPoolExecutor(max_workers=1) as executor:
        node._executor = executor
        node._schedule_binding(node._bind_pmt_once, pmt)
        assert entered.wait(2)
        thread = threading.Thread(target=lambda: (node.close(), closed.set()))
        thread.start()
        assert not closed.wait(0.05)
        release.set()
        thread.join(2)
        assert closed.is_set()
    node.emc.bind_pmt.assert_called_once()
    node.emc.terminate.assert_called_once()


def test_failed_binding_is_retried_on_close():
    from datetime import datetime, timezone
    from unittest.mock import Mock
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    node._init_binding_state()
    node.logger, node.wmc, node.emc = Mock(), Mock(), Mock()
    node._score_pmt_at_induction = Mock(return_value=(True, 1.0))
    node.wmc.forget_pmt_schema.return_value = []
    node.emc.bind_pmt.side_effect = [False, True]
    pmt = SimpleNamespace(user_id='oppa', generated_at=datetime.now(timezone.utc), trace='hello')
    assert not node._bind_pmt_once(pmt)
    node.close()
    assert node.emc.bind_pmt.call_count == 2
    assert pmt.episodic_bound
    assert not node._failed_bindings


def test_topic_boundary_keeps_both_completed_turns():
    from unittest.mock import Mock
    from gms.csb import SSS
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    wmc.chunk_sampler.probe.return_value = 4
    def turn(text, vector):
        assert wmc.induce(SSS(role='user', content=text, user_id='oppa'), None) is None
        pmt = wmc.induce(SSS(role='assistant', content='reply', user_id='oppa'), None,
                         encode_vector=lambda trace: vector)
        wmc.fill_pmt(pmt)
        return pmt
    first = turn('first topic', [1.0, 0.0])
    second = turn('different topic', [0.0, 1.0])
    assert not first.topic_boundary
    assert second.topic_boundary
    assert wmc.recall_pmt_schema() == [first, second]
    assert wmc._cluster_registry[first.cluster_id] == [[1.0, 0.0]]
    assert wmc._cluster_registry[second.cluster_id] == [[0.0, 1.0]]


def test_durable_staging_recovers_after_queue_fills(tmp_path, monkeypatch):
    import threading
    from unittest.mock import Mock
    from scs.emc import EpisodicBuffer, EpisodicMemoryCortex, EncodingCycle, EMC, EMC_SCHEMA
    from scs.msb import EngramComplex
    monkeypatch.setattr(EMC, 'BINDING_STREAM_LIMIT', 2)
    logger = Mock()
    ecx = EngramComplex(logger, 'EMC', str(tmp_path / 'memory.db'), EMC_SCHEMA, 3)
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    emc.logger, emc._ecx = logger, ecx
    emc._chunk_sampler = Mock()
    emc._chunk_sampler.truncate.side_effect = lambda text, limit: text
    emc._episodic_buffer_lock = threading.Lock()
    emc.episodic_buffer = EpisodicBuffer()
    cycle = EncodingCycle.__new__(EncodingCycle)
    cycle._inscription_lock = threading.RLock()
    cycle._episodic_buffer_lock = emc._episodic_buffer_lock
    cycle._episodic_buffer = emc.episodic_buffer
    cycle._recovered_staging_ids = set()
    cycle._ecx = ecx
    cycle.trigger_theta_rhythm = Mock()
    emc._encoding_cycle = cycle
    try:
        for text in ('one', 'two', 'three'):
            assert emc.bind_pmt('oppa', '2026-01-02T00:00:00Z', text)
        assert [episode.trace for episode in emc.episodic_buffer._binding_stream] == ['one', 'two']
        staged = ecx.retrieve_staged_batch(batch_size=10, offset=0)
        assert [row['trace'] for row in staged] == ['one', 'two', 'three']
        emc.episodic_buffer._binding_stream.popleft()
        assert cycle._recover_staged_capacity() == 1
        assert [episode.trace for episode in emc.episodic_buffer._binding_stream] == ['two', 'three']
    finally:
        ecx._ecx_conn.close()


def test_requeue_full_preserves_queued_memory_and_marks_retryable(monkeypatch):
    import threading
    from scs.emc import EpisodicBuffer, EncodingCycle, Episode, EMC
    monkeypatch.setattr(EMC, 'BINDING_STREAM_LIMIT', 1)
    cycle = EncodingCycle.__new__(EncodingCycle)
    cycle._episodic_buffer_lock = threading.Lock()
    cycle._episodic_buffer = EpisodicBuffer()
    queued = Episode(staging_id=1, trace='queued')
    retry = Episode(staging_id=2, trace='retry')
    cycle._episodic_buffer._binding_stream.append(queued)
    cycle._recovered_staging_ids = {1, 2}
    cycle._requeue_episode(retry)
    assert list(cycle._episodic_buffer._binding_stream) == [queued]
    assert cycle._recovered_staging_ids == {1}


def test_drain_waits_for_staged_work_even_if_queue_is_empty(monkeypatch):
    import threading
    from unittest.mock import Mock
    from scs.emc import EpisodicMemoryCortex
    import scs.emc as emc_module
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    emc.logger = Mock()
    emc._ecx = Mock()
    emc._ecx.retrieve_staged_batch.side_effect = [[{'id': 1}], []]
    emc._encoding_cycle = Mock()
    emc._encoding_cycle._inscription_lock = threading.RLock()
    monkeypatch.setattr(emc_module.time, 'sleep', lambda _: None)
    emc.drain_encoding_cycle(timeout=1)
    assert emc._ecx.retrieve_staged_batch.call_count == 2
    emc._encoding_cycle.trigger_theta_rhythm.assert_called_once()


def test_staging_commit_is_success_even_if_queue_or_wakeup_fails():
    import threading
    from unittest.mock import Mock
    from scs.emc import EpisodicMemoryCortex
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    emc.logger, emc._ecx, emc._chunk_sampler = Mock(), Mock(), Mock()
    emc._ecx.stage_engram.return_value = 7
    emc._chunk_sampler.truncate.side_effect = lambda text, limit: text
    emc._episodic_buffer_lock = threading.Lock()
    class BrokenQueue:
        def __len__(self): return 0
        def append(self, episode): raise RuntimeError('queue failure')
    emc.episodic_buffer = SimpleNamespace(_binding_stream=BrokenQueue())
    emc._encoding_cycle = Mock()
    emc._encoding_cycle._inscription_lock = threading.RLock()
    emc._encoding_cycle._recovered_staging_ids = set()
    emc._encoding_cycle.trigger_theta_rhythm.side_effect = RuntimeError('wakeup failure')
    assert emc.bind_pmt('oppa', '2026-01-02T00:00:00Z', 'keep me')
    emc._ecx.stage_engram.assert_called_once()
    assert not emc._encoding_cycle._recovered_staging_ids


def test_staging_failure_is_reported_before_queueing():
    import threading
    from unittest.mock import Mock
    from scs.emc import EpisodicBuffer, EpisodicMemoryCortex
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    emc.logger, emc._ecx, emc._chunk_sampler = Mock(), Mock(), Mock()
    emc._ecx.stage_engram.side_effect = OSError('disk unavailable')
    emc._chunk_sampler.truncate.side_effect = lambda text, limit: text
    emc._episodic_buffer_lock = threading.Lock()
    emc.episodic_buffer = EpisodicBuffer()
    emc._encoding_cycle = Mock()
    emc._encoding_cycle._inscription_lock = threading.RLock()
    emc._encoding_cycle._recovered_staging_ids = set()
    assert not emc.bind_pmt('oppa', '2026-01-02T00:00:00Z', 'keep me')
    assert not emc.episodic_buffer._binding_stream


def test_episodic_recall_uses_numeric_depth_and_finds_sqlite_memory(tmp_path):
    from unittest.mock import Mock
    from scs.emc import Episode, EpisodicMemoryCortex, EMC_SCHEMA, _translate_engram
    from scs.msb import EngramComplex
    from scs.stc import RecallCue, pack_vector
    logger = Mock()
    ecx = EngramComplex(logger, 'EMC', str(tmp_path / 'recall.db'), EMC_SCHEMA, 3)
    try:
        episode = Episode(user_id='oppa', timestamp='2026-01-02T00:00:00Z',
                          date='2026-01-02', trace='We discussed a blue mug')
        identifier = ecx.inscribe_engram(_translate_engram(episode, encoding=pack_vector([1.0, 0.0, 0.0])))
        ecx.inscribe_lexical_index(identifier, episode.trace)
        emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
        emc._ecx = ecx
        emc._encoding_engine = Mock()
        emc._encoding_engine.encode_cue.return_value = RecallCue(vector=[], text='mug')
        result = emc.recall_episodes('oppa', 'mug')
        assert len(result) == 1
        assert result[0].trace == episode.trace
        assert emc.recall_episodes('', 'mug') == []
        assert len(emc.recall_episodes(None, 'mug')) == 1
    finally:
        ecx._ecx_conn.close()


def test_lexical_date_range_includes_entire_end_date(tmp_path):
    from unittest.mock import Mock
    from scs.emc import Episode, EMC_SCHEMA, _translate_engram
    from scs.msb import EngramComplex
    from scs.stc import pack_vector
    ecx = EngramComplex(Mock(), 'EMC', str(tmp_path / 'dates.db'), EMC_SCHEMA, 3)
    try:
        for date, timestamp in [('2026-01-02', '2026-01-02T23:30:00+00:00'),
                                ('2026-01-03', '2026-01-03T00:00:00+00:00')]:
            episode = Episode(user_id='oppa', timestamp=timestamp, date=date, trace='blue mug')
            identifier = ecx.inscribe_engram(_translate_engram(episode, encoding=pack_vector([1.0, 0.0, 0.0])))
            ecx.inscribe_lexical_index(identifier, episode.trace)
        matches = ecx._lexical_recall('oppa', 'mug', 10, ('2026-01-02', '2026-01-02'))
        assert [match['timestamp'] for match in matches] == ['2026-01-02T23:30:00+00:00']
    finally:
        ecx._ecx_conn.close()


def test_reinstated_turns_preserve_user_words_without_narration():
    from unittest.mock import Mock
    from gms.csb import SSS
    wmc = WorkingMemoryCortex(logger=Mock(), chunk_sampler=Mock())
    wmc.chunk_sampler.probe.return_value = 4
    wmc.induce(SSS(role='user', content='First question', user_id='oppa'), None)
    wmc.induce(SSS(role='user', content='Second thought', user_id='oppa'), None)
    pmt = wmc.induce(SSS(role='assistant', content='My answer', user_id='oppa'), None)
    wmc.fill_pmt(pmt)
    assert pmt.user_prompt == 'First question\nSecond thought'
    assert pmt.ai_response == 'My answer'
    assert wmc.reinstate_pmt_schema() == [
        {'role': 'user', 'content': 'First question\nSecond thought'},
        {'role': 'assistant', 'content': 'My answer'},
    ]


def test_induction_stages_every_turn_without_overwriting_wmc_score():
    from scs.mcc import MemoryCoordinationCore
    node = MemoryCoordinationCore.__new__(MemoryCoordinationCore)
    assert node._score_pmt_at_induction(SimpleNamespace(retention_score=0.37)) == (True, 0.37)


def test_profile_bias_is_session_data_and_invalid_profile_falls_back(tmp_path, monkeypatch):
    from unittest.mock import Mock
    from scs import iru
    from hrs.hrm import AGi
    from hrs.hru import UserAccessLevel
    profile = tmp_path / 'users.yaml'
    profile.write_text('''users:
  oppa:
    name: Oppa
    known_as: Oppa
    location: Home
    access_level: admin
    memory_salience_bias: 0.15
  invalid:
    name: Bad
    known_as: Bad
    location: Home
    access_level: unknown
''')
    monkeypatch.setattr(iru, 'GatewayMap', lambda: SimpleNamespace(user_profiles=profile))
    original_threshold = AGi.SCS.EMC.RELEVANCE_THRESHOLD
    unit = iru.IdentityRecognitionUnit(Mock())
    unit.recognize_user('oppa')
    unit.recognize_user('oppa')
    assert unit.user_profile.memory_salience_bias == 0.15
    assert AGi.SCS.EMC.RELEVANCE_THRESHOLD == original_threshold
    unit.recognize_user('invalid')
    assert unit.user_profile.access_level == UserAccessLevel.GUEST
    assert unit.user_profile.user_id == 'demo'


def test_recall_threshold_is_selected_per_request():
    from unittest.mock import Mock
    from scs.emc import EpisodicBuffer, EpisodicMemoryCortex
    emc = EpisodicMemoryCortex.__new__(EpisodicMemoryCortex)
    episode = SimpleNamespace(relevancy=0.6, date='2026-01-02', trace='a memory')
    emc.recall_episodes = Mock(return_value=[episode])
    emc._episodic_scaffold = Mock()
    emc._episodic_scaffold.fragment.side_effect = lambda value: value
    emc._episodic_scaffold.sequence.side_effect = lambda value: value
    emc.episodic_buffer = EpisodicBuffer()
    assert emc.reinstate_episodes('a', 'cue', False, 0.7) == []
    assert emc.reinstate_episodes('b', 'cue', False, 0.5) == [episode]


def test_recall_ranking_keeps_match_strength_for_relevance_gate():
    from scs.msb import EngramComplex
    weak = {'id': 1, 'trace': 'unrelated', 'relevancy': 0.1}
    result = EngramComplex._converge_memories([weak], [], 3)
    assert result[0]['relevancy'] == 0.1
    assert weak == {'id': 1, 'trace': 'unrelated', 'relevancy': 0.1}
    semantic = {'id': 2, 'trace': 'relevant', 'relevancy': 0.3}
    lexical = {'id': 2, 'trace': 'relevant', 'relevancy': 0.8}
    result = EngramComplex._converge_memories([semantic], [lexical], 3)
    assert result[0]['relevancy'] == 0.8
