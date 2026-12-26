"""Check component routes against the identity manifest."""
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path

SPEC_PATH = Path(__file__).resolve().parents[1] / 'spec.yaml'
spec = spec_from_file_location('aiva_wakeup', SPEC_PATH.with_name('wakeup.py'))
wakeup = module_from_spec(spec)
spec.loader.exec_module(wakeup)


def test_repo_routes_follow_agi_root_override(tmp_path):
    resolver = wakeup.AIVAWakeup(SPEC_PATH, agi_root_override=str(tmp_path))
    expected = {
        'canvas_source': 'capability/canvas',
        'imaging_source': 'capability/imaging',
        'augmented_reality': 'augmented-reality',
        'telekinesis_source': 'capability/telekinesis',
        'toolbox_source': 'capability/toolbox',
        'research_source': 'capability/research',
        'scorecard_dir': 'diagnostic/scorecard',
    }
    for name, relative in expected.items():
        assert resolver.resolve(name) == tmp_path / relative


def test_repo_routes_resolve_to_checkout_by_default():
    resolver = wakeup.AIVAWakeup(SPEC_PATH)
    root = SPEC_PATH.parent.parent
    for name in ('canvas_source', 'imaging_source', 'augmented_reality',
                 'telekinesis_source', 'toolbox_source', 'research_source', 'scorecard_dir'):
        assert resolver.resolve(name).is_relative_to(root)
        assert resolver.resolve(name).exists()
