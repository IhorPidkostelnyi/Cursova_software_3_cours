from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET
from .core.geometry import SE2, targets_from_offsets


def _pose(element):
    if element is None or not element.text:
        return SE2(), 0.0
    values = [float(v) for v in element.text.split()]
    if len(values) != 6:
        raise ValueError('unsupported_sdf_pose')
    x,y,z,roll,pitch,yaw = values
    if element.get('degrees') == 'true':
        roll,pitch,yaw = (math.radians(v) for v in (roll,pitch,yaw))
    if abs(roll)+abs(pitch)>1e-10:
        raise ValueError('nonplanar_static_box')
    return SE2(x,y,yaw),z


@dataclass(frozen=True)
class StaticBox:
    name: str
    transform: SE2
    size_x: float
    size_y: float
    min_z: float
    max_z: float

    def clearance(self, point):
        x,y = self.transform.inverse().point(point)
        return math.hypot(max(abs(x)-self.size_x/2,0),max(abs(y)-self.size_y/2,0))


def read_boxes(path):
    root = ET.parse(path).getroot()
    boxes = []
    for model in root.findall('.//world/model'):
        if model.findtext('static','0').strip() not in ('1','true'):
            continue
        model_tf,model_z = _pose(model.find('pose'))
        for link in model.findall('link'):
            link_tf,link_z = _pose(link.find('pose'))
            for collision in link.findall('collision'):
                size = collision.findtext('geometry/box/size')
                if size is None:
                    continue
                sx,sy,sz = (float(v) for v in size.split())
                collision_tf,collision_z = _pose(collision.find('pose'))
                z = model_z+link_z+collision_z
                boxes.append(StaticBox('/'.join((model.get('name',''),link.get('name',''),collision.get('name',''))),
                    model_tf.compose(link_tf).compose(collision_tf),sx,sy,z-sz/2,z+sz/2))
    if not boxes:
        raise ValueError('no_static_box_geometry')
    return tuple(boxes)


def obstacles_at_height(boxes, altitude):
    active = [box for box in boxes if box.min_z <= altitude <= box.max_z]
    if not active:
        raise ValueError('no_obstacles_at_flight_height')
    return active


def point_clearance(boxes, point, altitude):
    active = obstacles_at_height(boxes, altitude)
    return min((box.clearance(point), box.name) for box in active)


def validate_route(boxes, start, offsets, altitude, clearance, reserve):
    points = (tuple(start),)+targets_from_offsets(start,offsets)
    required = clearance+reserve
    active = obstacles_at_height(boxes, altitude)
    corners = [box.transform.point((x, y)) for box in active
               for x in (-box.size_x / 2, box.size_x / 2)
               for y in (-box.size_y / 2, box.size_y / 2)]
    xs, ys = zip(*corners)
    left, right = min(xs), max(xs)
    bottom, top = min(ys), max(ys)
    rows = []
    for index, point in enumerate(points):
        x, y = point
        inside = left <= x <= right and bottom <= y <= top
        distance, wall = min((box.clearance(point), box.name) for box in active)
        rows.append({'label': 'start' if index == 0 else f'P{index}', 'point_world_m': point,
                     'clearance_m': distance, 'nearest_collision': wall, 'required_clearance_m': required,
                     'inside_maze_bounds': inside, 'safe': inside and distance + 1e-9 >= required})
    return {'source':'static_SDF_preflight_not_flight_evidence','valid':all(r['safe'] for r in rows),
            'start_world_m':start,'offsets_m':offsets,'height_world_m':altitude,
            'formula':'target=(start_x-delta_x,start_y-delta_y)',
            'coordinate_corrections':[],'points':rows}
