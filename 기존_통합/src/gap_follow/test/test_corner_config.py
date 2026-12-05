"""Reject duplicate configuration keys and keep entry and baseline speeds distinct."""
import ast
from pathlib import Path

import pytest
import yaml

from gap_follow.core import GapFollowConfig

ROOT = Path(__file__).resolve().parents[2]


class UniqueLoader(yaml.SafeLoader):
    pass


def unique_mapping(loader, node):
    values = {}
    for key_node, value_node in node.value:
        key = loader.construct_object(key_node)
        if key in values:
            raise ValueError(f'duplicate YAML key: {key}')
        values[key] = loader.construct_object(value_node)
    return values


UniqueLoader.add_constructor(yaml.resolver.BaseResolver.DEFAULT_MAPPING_TAG, unique_mapping)


@pytest.mark.parametrize('filename', ['params.yaml', 'gap_safe.yaml', 'gap_fast.yaml'])
def test_corner_presets_have_unique_keys(filename):
    doc = yaml.load((ROOT / 'team1_bringup/config' / filename).read_text(), Loader=UniqueLoader)
    cfg = GapFollowConfig.from_dict(doc['gap_follow']['ros__parameters']).validate()
    assert cfg.corner_entry_speed == .35
    assert cfg.corner_speed == 1.0
    assert cfg.max_steering_angle_deg == 18.0


def test_config_dataclass_has_no_duplicate_field_declarations():
    tree = ast.parse((ROOT / 'gap_follow/gap_follow/core.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'GapFollowConfig')
    fields = [n.target.id for n in cls.body if isinstance(n, ast.AnnAssign)]
    assert len(fields) == len(set(fields))


def test_latest_field_settings_retained():
    doc = yaml.load((ROOT / 'team1_bringup/config/params.yaml').read_text(), Loader=UniqueLoader)
    params = doc['gap_follow']['ros__parameters']
    assert params['gap_threshold'] == 1.3
    assert params['max_steer_rate_deg'] == 180.0
    assert doc['deadman_gate']['ros__parameters']['max_speed'] == .8
