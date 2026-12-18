import math

from coursework_v15.core.geometry import SE2
from coursework_v15.core.grid import GridMap
from coursework_v15.core.obstacle_shadow import add_shadow, infer_shadow, path_clear_of_map


def test_new_return_casts_shadow_away_from_sensor_without_blocking_approach():
    old = GridMap(120,120,.05,[0]*14400,-3,-3)
    route = ((0.,0.),(2.,0.))
    rays = infer_shadow(old,route,SE2(),[1.,1.,1.],-.05,.05,.3,3.5,.47,.65,.48)
    assert len(rays) == 3
    updated = add_shadow(old,rays,.05)
    assert updated.is_free(updated.world_to_cell((.6,0.)))
    assert not updated.is_free(updated.world_to_cell((1.5,0.)))
    assert old.is_free(old.world_to_cell((1.5,0.)))


def test_known_or_irrelevant_returns_do_not_create_a_shadow():
    raw = GridMap(120,120,.05,[0]*14400,-3,-3)
    occupied = add_shadow(raw,[((.99,-.1),(1.01,.1))],.12)
    route = ((0.,0.),(2.,0.))
    parameters = (SE2(),[1.,math.inf,1.],-.05,.05,.3,3.5,.47,.65,.48)
    assert not infer_shadow(raw,route,*parameters)
    assert not infer_shadow(occupied,route,SE2(),[1.,1.,1.],-.05,.05,.3,3.5,.47,.65,.48)
    assert not infer_shadow(raw,((0.,1.),(2.,1.)),SE2(),[1.,1.,1.],-.05,.05,.3,3.5,.47,.65,.48)


def test_fresh_check_ignores_remote_changes_and_detects_occupancy_on_rotated_route():
    origin = SE2(2,3,.6)
    route = [origin.point(a) for a in ((.15,1.0),(2.5,1.0))]
    cells = [0]*900
    cells[24*30+15] = 100
    assert path_clear_of_map(cells,30,30,.1,origin,route,.5,65,False)
    cells[10*30+15] = 100
    assert not path_clear_of_map(cells,30,30,.1,origin,route,.5,65,False)



def test_map_fallback_extrudes_only_newly_occupied_cells_near_the_plan():
    from coursework_v15.core.obstacle_shadow import map_shadow
    previous = GridMap(80,80,.05,[0]*6400,-1,-1)
    changed = list(previous.data)
    for cell in [(40,19),(40,20),(40,65)]:
        changed[cell[1]*80+cell[0]] = 100
    observed = GridMap(80,80,.05,changed,-1,-1)
    route = ((0.,0.),(2.,0.))
    rays = map_shadow(previous,observed,route,(0.,0.),.5,.65)
    assert len(rays)==2
    assert all(end[0] > start[0]+.6 for start,end in rays)
    assert not map_shadow(observed,observed,route,(0.,0.),.5,.65)
    assert not map_shadow(previous,observed,route[:1],(0.,0.),.5,.65)


def test_map_fallback_does_not_infer_solidity_from_unknown_cells():
    from coursework_v15.core.obstacle_shadow import map_shadow
    previous = GridMap(80,80,.05,[-1]*6400,-1,-1,unknown_policy="penalized")
    updated = list(previous.data)
    for row in (19,20):
        updated[row*80+40] = 100
    current = GridMap(80,80,.05,updated,-1,-1)
    assert map_shadow(previous,current,((0.,0.),(2.,0.)),(0.,0.),.5,.65)==()



def test_shadow_stops_at_known_wall_and_leaves_far_corridor_unchanged():
    from coursework_v15.core.obstacle_shadow import clip_at_known_wall
    old = GridMap(120,120,.05,[0]*14400,-3,-3)
    wall = add_shadow(old,[((1.35,-.2),(1.35,.2))],0.0)
    start,end = clip_at_known_wall(wall,(1.,0.),(1.,0.),.65)
    assert start == (1.,0.)
    assert 1.29 <= end[0] <= 1.35
    assert not wall.is_free(wall.world_to_cell((1.36,0.)))
    assert wall.is_free(wall.world_to_cell((1.5,0.)))


def test_lidar_associates_connected_returns_not_an_adjacent_depth_edge():
    grid = GridMap(120,120,.05,[0]*14400,-3,-3)
    rays = infer_shadow(grid,((0.,0.),(2.,0.)),SE2(), [1.,1.,1.,1.4,1.4],
                        .28,.12,.3,3.5,.52,.65,.48)
    assert len(rays)==3
    assert all(math.hypot(*hit)<1.01 for hit,_ in rays)
