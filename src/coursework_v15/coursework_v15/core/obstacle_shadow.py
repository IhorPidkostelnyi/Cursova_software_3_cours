from dataclasses import replace
import math

from .geometry import point_error, segment_distance


def infer_shadow(grid, path, sensor, ranges, angle_min, increment, range_min,
                 horizon, proximity, depth, association):
    if len(path) < 2:
        return ()
    hits = {}
    origins = (sensor.x, sensor.y)
    for index, distance in enumerate(ranges):
        if not math.isfinite(distance) or not range_min <= distance <= horizon:
            continue
        angle = sensor.yaw + angle_min + index * increment
        ray = (math.cos(angle), math.sin(angle))
        hit = (origins[0] + distance * ray[0], origins[1] + distance * ray[1])
        hits[index] = (hit, ray)
    segments = tuple(zip(path, path[1:]))
    seeds = set()
    for index, (hit, _) in hits.items():
        if grid.is_free(grid.world_to_cell(hit)) and any(
            segment_distance(hit, start, end) <= proximity for start, end in segments
        ):
            seeds.add(index)
    if not seeds:
        return ()
    seeds = {i for i in seeds if any(
        j in hits and point_error(hits[i][0], hits[j][0]) <= association
        for j in (i - 1, i + 1)
    )}
    if not seeds:
        return ()
    seed_points = [hits[i][0] for i in seeds]
    selected = set(seeds)
    frontier = list(seeds)
    continuity = min(.13, association)
    while frontier:
        index = frontier.pop()
        for offset in (-2, -1, 1, 2):
            neighbour = (index + offset) % len(ranges)
            if neighbour in selected or neighbour not in hits:
                continue
            hit = hits[neighbour][0]
            if point_error(hit, hits[index][0]) <= continuity and any(
                point_error(hit, seed) <= association for seed in seed_points
            ):
                selected.add(neighbour)
                frontier.append(neighbour)
    return tuple(clip_at_known_wall(grid, *hits[i], depth) for i in sorted(selected))


def clip_at_known_wall(grid, hit, ray, depth):
    step = grid.resolution * .5
    distance = 0.
    while distance < depth:
        candidate = min(depth, distance+step)
        point = (hit[0]+candidate*ray[0], hit[1]+candidate*ray[1])
        if grid.value(grid.world_to_cell(point)) >= grid.occupied_threshold:
            break
        distance = candidate
    return hit, (hit[0]+distance*ray[0], hit[1]+distance*ray[1])


def add_shadow(grid, rays, padding):
    if not rays:
        return grid
    data = list(grid.data)
    pad = math.ceil(padding / grid.resolution)
    for start, end in rays:
        for col, row in grid.segment_cells(start, end):
            for r in range(max(0, row - pad), min(grid.height, row + pad + 1)):
                left = max(0, col - pad)
                right = min(grid.width, col + pad + 1)
                if left < right:
                    data[r * grid.width + left:r * grid.width + right] = [100] * (right - left)
    return replace(grid, data=data)


def path_clear_of_map(data, width, height, resolution, map_origin, path, radius,
                      occupied_threshold, unknown_is_blocked):
    inverse = map_origin.inverse()
    local = [inverse.point(p) for p in path]
    reach = radius + resolution * math.sqrt(0.5)
    for a, b in zip(local, local[1:] or local):
        left = max(0, math.floor((min(a[0], b[0]) - reach) / resolution))
        right = min(width - 1, math.floor((max(a[0], b[0]) + reach) / resolution))
        bottom = max(0, math.floor((min(a[1], b[1]) - reach) / resolution))
        top = min(height - 1, math.floor((max(a[1], b[1]) + reach) / resolution))
        for row in range(bottom, top + 1):
            for col in range(left, right + 1):
                value = data[row * width + col]
                if value >= occupied_threshold or (unknown_is_blocked and value == -1):
                    centre = ((col + 0.5) * resolution, (row + 0.5) * resolution)
                    if segment_distance(centre, a, b) < reach - 1e-9:
                        return False
    return True

def map_shadow(previous, current, path, sensor, proximity, depth):
    if len(path) < 2:
        return ()
    segments = tuple(zip(path,path[1:]))
    width = math.ceil(proximity/current.resolution)
    candidate_cells = set()
    for start,end in segments:
        for col,row in current.segment_cells(start,end):
            for r in range(max(0,row-width),min(current.height,row+width+1)):
                left = max(0,col-width)
                right = min(current.width,col+width+1)
                for c in range(left,right):
                    if current.value((c,r)) >= current.occupied_threshold:
                        candidate_cells.add((c,r))
    hits = []
    for cell in candidate_cells:
        point = current.cell_to_world(cell)
        if not 0 <= previous.value(previous.world_to_cell(point)) < previous.occupied_threshold:
            continue
        if not any(segment_distance(point,a,b) <= proximity for a,b in segments):
            continue
        distance = point_error(point,sensor)
        if distance > .3:
            ray = ((point[0]-sensor[0])/distance, (point[1]-sensor[1])/distance)
            hits.append(clip_at_known_wall(previous,point,ray,depth))
    return tuple(hits) if len(hits)>=2 else ()
