import math
from .core.grid import GridMap


def extend_unknown(grid, points, margin_m):
    if not math.isfinite(margin_m) or margin_m < 0:
        raise ValueError('invalid_padding_margin')
    margin = math.ceil(margin_m / grid.resolution)
    cells = [grid.world_to_cell(p) for p in points]
    min_c = min([0] + [c-margin for c, _ in cells])
    min_r = min([0] + [r-margin for _, r in cells])
    max_c = max([grid.width-1] + [c+margin for c, _ in cells])
    max_r = max([grid.height-1] + [r+margin for _, r in cells])
    width, height = max_c-min_c+1, max_r-min_r+1
    if width * height > 4_000_000:
        raise ValueError('padded_map_too_large')
    data = [-1] * (width*height)
    for row in range(grid.height):
        offset = (row-min_r)*width-min_c
        data[offset:offset+grid.width] = grid.data[row*grid.width:(row+1)*grid.width]
    origin = grid._transform.point((min_c*grid.resolution, min_r*grid.resolution))
    return GridMap(width, height, grid.resolution, data, *origin, grid.origin_yaw,
                   grid.occupied_threshold, grid.unknown_policy, grid.unknown_cost)
