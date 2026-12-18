import math
from pathlib import Path
import pytest
import yaml
from coursework_v15.configuration import load_config
from coursework_v15.map_processing import extend_unknown
from coursework_v15.core.grid import GridMap

CONFIG = Path(__file__).parents[1] / 'src/coursework_v15/config/variant15.yaml'


def test_baseline_and_speed_only_override():
    base = load_config(CONFIG)
    changed = load_config(CONFIG, .9, 'T5')
    assert base['motion']['max_speed_mps'] == .7
    assert changed['motion']['max_speed_mps'] == .9
    assert base['offsets_m'] == changed['offsets_m']
    assert base['map'] == changed['map']
    assert base['planner'] == changed['planner']


@pytest.mark.parametrize('section,key,value', [('planner','neighbors',8),
    ('motion','max_speed_mps',1.1), ('map','clearance_m',.2),
    ('map','unknown_policy','free'), ('motion','goal_tolerance_m',0),
    ('timeouts_s','service',-1), ('safety','critical_range_m',1)])
def test_invalid_parameters_rejected(tmp_path, section, key, value):
    raw = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    raw[section][key] = value
    target = tmp_path / 'config.yaml'
    target.write_text(yaml.safe_dump(raw),encoding='utf-8')
    with pytest.raises(ValueError): load_config(target)


def test_rotated_map_padding_preserves_values_and_coordinates():
    original = GridMap(2,2,.5,[0,100,-1,0],3.,4.,math.pi/2,unknown_policy='penalized')
    extra = extend_unknown(original, [(0.,0.), (8.,7.)],1.)
    for r in range(2):
        for c in range(2):
            p = original.cell_to_world((c,r))
            assert extra.value(extra.world_to_cell(p)) == original.value((c,r))
    assert extra.origin_yaw == original.origin_yaw
    assert extra.value(extra.world_to_cell((0.,0.))) == -1


def test_invalid_padding_and_too_large():
    grid = GridMap(2,2,1.,[0]*4)
    with pytest.raises(ValueError): extend_unknown(grid, [(0,0)], -1)
    with pytest.raises(ValueError): extend_unknown(grid, [(1e7,0)], 1)
