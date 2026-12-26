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
    def lookup(user, cue, stage):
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
