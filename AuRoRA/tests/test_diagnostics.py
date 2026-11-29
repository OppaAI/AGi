"""Diagnostics should be safe to import during test discovery."""
from pathlib import Path
import subprocess
import sys

import pytest


@pytest.mark.parametrize('script', ['test_encoding_engine.py', 'test_sqlite_vec.py'])
def test_diagnostic_import_has_no_side_effects(script):
    path = Path(__file__).with_name(script)
    result = subprocess.run(
        [sys.executable, '-I', '-c', 'import runpy, sys; runpy.run_path(sys.argv[1])', str(path)],
        capture_output=True, text=True, timeout=5, check=True,
    )
    assert result.stdout == ''
    assert result.stderr == ''
