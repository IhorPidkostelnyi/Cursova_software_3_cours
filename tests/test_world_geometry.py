from pathlib import Path
import pytest
from coursework_v15.world_geometry import read_boxes,validate_route,StaticBox
from coursework_v15.core.geometry import SE2

ASSETS = Path(__file__).parents[1]/'src/coursework_v15/assets'
OFFSETS = [[4.6,.8],[6.4,1.4],[8.2,.5],[6.4,-.4],[4.6,-1.4]]


def test_sdf_candidate_and_default_clearance_are_distinct():
    boxes = read_boxes(ASSETS/'maze.sdf')
    candidate = validate_route(boxes,(8.7,3.),OFFSETS,1.7,.5,.1)
    default = validate_route(boxes,(0.,0.),OFFSETS,1.7,.5,.1)
    assert candidate['valid']
    assert not default['valid']
    assert candidate['coordinate_corrections']==[]
    assert candidate['points'][1]['point_world_m']==pytest.approx((4.1,2.2))
    assert min(r['clearance_m'] for r in candidate['points'])>=.6

    outside = validate_route(boxes,(800.,3.),OFFSETS,1.7,.5,.1)
    assert not outside['valid'] and not outside['points'][0]['inside_maze_bounds']
    goal_outside = validate_route(boxes,(8.7,3.),[(-10.,0.)],1.7,.5,.1)
    assert not goal_outside['valid'] and not goal_outside['points'][1]['inside_maze_bounds']


def test_box_distance_rotated_and_inside():
    box = StaticBox('wall',SE2(0,0,1.5707963267948966),4,.2,0,3)
    assert box.clearance((0,0))==0
    assert box.clearance((1.,0))==pytest.approx(.9)


def test_unsupported_world_does_not_succeed(tmp_path):
    path = tmp_path/'empty.sdf'
    path.write_text('<sdf><world/></sdf>')
    with pytest.raises(ValueError): read_boxes(path)
