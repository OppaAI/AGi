"""The cache must not merge different long memory traces."""
from pathlib import Path
import sys
import threading
from unittest.mock import Mock
import numpy as np
import pytest

for package in ('scs', 'hrs', 'gms'):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / package))
pytest.importorskip('rclpy')
from scs.stc import EncodingEngine


def make_engine(capacity=8):
    engine = EncodingEngine.__new__(EncodingEngine)
    engine.logger = Mock()
    engine._core = Mock()
    engine._core.encode.side_effect = [np.array([1.0, 0.0]), np.array([0.0, 1.0])]
    engine._prime = {}
    engine._prime_lock = threading.Lock()
    engine._prime_capacity = capacity
    engine._prime_key_len = 4
    return engine


def test_long_shared_prefix_does_not_alias_distinct_traces():
    engine = make_engine()
    assert engine._encode('same prefix first memory', '') == [1.0, 0.0]
    assert engine._encode('same prefix second memory', '') == [0.0, 1.0]
    assert engine._encode('same prefix first memory', '') == [1.0, 0.0]
    assert engine._core.encode.call_count == 2


def test_zero_capacity_still_returns_encoding_without_caching():
    engine = make_engine(capacity=0)
    assert engine._encode('first', '') == [1.0, 0.0]
    assert engine._encode('first', '') == [0.0, 1.0]
    assert engine._prime == {}
