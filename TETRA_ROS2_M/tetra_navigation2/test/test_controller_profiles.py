"""Prevent algorithm selection from changing shared experiment conditions."""
import copy
import importlib.util
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location('tetra_navigation_launch', ROOT / 'launch/navigation_launch.py')
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


@pytest.mark.parametrize('selection', ['dwb', 'rpp', 'mppi'])
def test_only_controller_changes(selection):
    source = yaml.safe_load((ROOT / 'params/navigation.yaml').read_text())
    original = copy.deepcopy(source)
    result = LAUNCH.select_controller_parameters(source, selection, ROOT / 'params/controllers')
    assert source == original
    assert result['controller_server']['ros__parameters']['FollowPath']['plugin'] == LAUNCH.CONTROLLER_PLUGINS[selection][1]
    if selection == 'dwb':
        assert result == original
    else:
        assert 'vx_samples' not in result['controller_server']['ros__parameters']['FollowPath']
    result['controller_server']['ros__parameters']['FollowPath'] = original['controller_server']['ros__parameters']['FollowPath']
    assert result == original  # Includes costmaps, depth filter, planner, smoother and checkers.


def test_custom_preserves_user_controllers():
    source = {'controller_server': {'ros__parameters': {
        'controller_plugins': ['ResearchController'],
        'ResearchController': {'plugin': 'example::Controller', 'gain': 7.0}}}}
    assert LAUNCH.select_controller_parameters(source, 'custom', ROOT) == source
    with pytest.raises(ValueError, match='local_planner:=custom'):
        LAUNCH.select_controller_parameters(source, 'dwb', ROOT)


def test_invalid_selection_or_profile_is_rejected(tmp_path):
    with pytest.raises(ValueError, match='Unknown local_planner'):
        LAUNCH.select_controller_parameters({}, 'typo', tmp_path)
    with pytest.raises(ValueError, match='controller_server'):
        LAUNCH.select_controller_parameters({}, 'mppi', tmp_path)
    source = yaml.safe_load((ROOT / 'params/navigation.yaml').read_text())
    (tmp_path / 'rpp.yaml').write_text('FollowPath: {}\nlocal_costmap: {}\n')
    with pytest.raises(ValueError, match='only a FollowPath'):
        LAUNCH.select_controller_parameters(source, 'rpp', tmp_path)
