import math
import random
import pytest
from coursework_v15.core.geometry import SE2, point_error, reached, targets_from_offsets, segment_distance
from coursework_v15.core.grid import GridMap


def grid(w=12,h=12,res=1.,obstacles=(),**kwargs):
    data=[0]*(w*h)
    for c,r in obstacles:data[r*w+c]=100
    return GridMap(w,h,res,data,**kwargs)


def test_se2_inverse_compose_and_vector_translation_independence():
    a=SE2(4,-2,.7); b=SE2(-1,3,-.2); p=(2.3,-7.1)
    assert a.inverse().point(a.point(p))==pytest.approx(p)
    assert a.compose(b).point(p)==pytest.approx(a.point(b.point(p)))
    assert a.vector(p)==pytest.approx(SE2(0,0,.7).point(p))
    assert SE2(5,-2,math.pi/2).vector((1,0))==pytest.approx((0,1))


@pytest.mark.parametrize("args",[(math.nan,0,0),(0,math.inf,0),(0,0,math.nan)])
def test_nonfinite_transform_rejected(args):
    with pytest.raises(ValueError):SE2(*args)


def test_variant_offsets_are_from_same_start_with_manual_minus_signs():
    offsets=((4.6,.8),(6.4,1.4),(8.2,.5),(6.4,-.4),(4.6,-1.4))
    expected=((5.4,1.2),(3.6,.6),(1.8,1.5),(3.6,2.4),(5.4,3.4))
    assert all(a==pytest.approx(b) for a,b in zip(targets_from_offsets((10,2),offsets),expected))
    with pytest.raises(ValueError):targets_from_offsets((0,0),[(math.nan,1)])


def test_euclidean_goal_tolerance_boundary():
    assert point_error((0,0),(.12,.16))==pytest.approx(.2)
    assert reached((0,0),(.12,.16),.2)
    assert not reached((0,0),(.1201,.16),.2)
    assert reached((1,2),(1,2),0)
    assert not reached((math.nan,0),(0,0),.2)
    with pytest.raises(ValueError):reached((0,0),(0,0),-.1)
    with pytest.raises(ValueError):reached((0,0),(0,0),math.nan)


def test_segment_distance_projection_and_endpoint_clamping():
    assert segment_distance((2,1),(0,0),(4,0))==1
    assert segment_distance((-2,0),(0,0),(4,0))==2
    assert segment_distance((6,0),(0,0),(4,0))==2
    assert segment_distance((3,4),(0,0),(0,0))==5


@pytest.mark.parametrize("yaw",[0,math.pi/2,-math.pi/3,math.pi])
def test_grid_rotated_origin_roundtrip_all_cells(yaw):
    g=grid(7,5,.2,origin_x=-3.1,origin_y=5.2,origin_yaw=yaw)
    for c in range(g.width):
        for r in range(g.height):assert g.world_to_cell(g.cell_to_world((c,r)))==(c,r)


def test_floor_conversion_bounds_and_cell_center():
    g=grid(3,4,.5,origin_x=2,origin_y=-1)
    assert g.world_to_cell((1.99999,-.9))==(-1,0)
    assert g.world_to_cell((3.5,-1))==(3,0)
    assert g.cell_to_world((0,0))==(2.25,-.75)
    assert not g.in_bounds((-1,0)) and not g.in_bounds((3,0))
    assert not g.is_free((0,4))
    with pytest.raises(ValueError):g.value((3,0))
    with pytest.raises(ValueError):g.cell_to_world((-1,0))
    with pytest.raises(ValueError):g.world_to_cell((math.inf,0))


@pytest.mark.parametrize("args",[
    {"width":0},{"height":-1},{"width":1.5},{"width":True},
    {"resolution":0},{"resolution":math.nan},{"data":[0]},
    {"data":[0]*143+[101]},{"data":[0]*143+[-2]},
    {"occupied_threshold":0},{"occupied_threshold":101},
    {"unknown_policy":"optimistic_magic"},{"unknown_cost":.9},{"unknown_cost":math.inf},
])
def test_map_parameter_validation(args):
    defaults=dict(width=12,height=12,resolution=1.,data=[0]*144);defaults.update(args)
    with pytest.raises(ValueError):GridMap(**defaults)


def test_occupancy_threshold_and_unknown_cost_policies():
    for policy in ("blocked","penalized","free"):
        g=GridMap(4,1,1.,[-1,64,65,100],unknown_policy=policy,unknown_cost=4)
        assert g.is_free((0,0))==(policy!="blocked")
        assert g.cost((0,0))==({"blocked":math.inf,"penalized":4,"free":1}[policy])
        assert g.is_free((1,0)) and not g.is_free((2,0)) and not g.is_free((3,0))
        assert g.cost((2,0))==math.inf


def test_data_snapshot_cannot_be_mutated_through_input():
    data=[0]*4;g=GridMap(2,2,1,data);data[0]=100
    assert g.is_free((0,0))


def test_inflation_conservative_square_distance_and_map_boundary():
    g=grid(15,15,.1,obstacles=[(7,7)])
    inflated=g.inflated(.2)
    assert g.is_free((6,7)) and not inflated.is_free((6,7))
    assert not inflated.is_free((5,7))
    assert inflated.is_free((4,7))
    assert not inflated.is_free((0,7)) and not inflated.is_free((1,7))
    assert inflated.is_free((2,7))
    assert g.inflated(0) is g
    for value in (-.1,math.nan):
        with pytest.raises(ValueError):g.inflated(value)


def test_unknown_is_inflated_only_if_policy_blocks_it():
    data=[0]*49;data[24]=-1
    assert not GridMap(7,7,1,data).inflated(.2).is_free((2,3))
    assert GridMap(7,7,1,data,unknown_policy="penalized").inflated(.2).is_free((2,3))


def test_supercover_detects_diagonal_corner_touch_and_gridline_wall():
    g=grid(6,6,obstacles=[(2,1)])
    assert not g.segment_free((1.5,1.5),(3.5,3.5))
    assert not g.segment_free((1.5,2.0),(3.5,2.0))
    assert g.segment_free((.5,3.5),(4.5,3.5))
    assert g.segment_free((4.5,3.5),(.5,3.5))


def test_segment_and_path_bounds_empty_singleton_and_nan():
    g=grid(5,5)
    assert not g.path_free([])
    assert g.path_free([(.5,.5)])
    assert not g.path_free([(0,.5)])
    assert not g.segment_free((1,1),(math.nan,1))
    assert not g.segment_free((.5,.5),(5.1,1))
    assert g.path_free([(.5,.5),(1.5,.5),(2.5,1.5)])


def test_supercover_rotates_with_map():
    g=grid(6,6,obstacles=[(2,2)],origin_x=2,origin_y=-3,origin_yaw=.8)
    a=g._transform.point((.5,2.5));b=g._transform.point((4.5,2.5))
    assert not g.segment_free(a,b)
    assert g.segment_cells(a,b)>={(i,2) for i in range(5)}


@pytest.mark.parametrize("policy",["blocked","penalized"])
@pytest.mark.parametrize("radius",[.01,.05,.1,.15,.2,.31,.6])
def test_optimized_inflation_matches_independent_square_distance_oracle(policy,radius):
    rng=random.Random(1502)
    data=[rng.choice([0,0,0,0,0,0,100,-1]) for _ in range(11*9)]
    g=GridMap(11,9,.05,data,unknown_policy=policy)
    actual=g.inflated(radius)
    for r in range(g.height):
        for c in range(g.width):
            expected=(min(c,r,g.width-c-1,g.height-r-1)*g.resolution>=radius-1e-12)
            for oy in range(g.height):
                for ox in range(g.width):
                    if not g.is_free((ox,oy)):
                        distance=math.hypot(max(abs(c-ox)-1,0),max(abs(r-oy)-1,0))*g.resolution
                        if distance<radius-1e-12:expected=False
            assert actual.is_free((c,r))==expected

