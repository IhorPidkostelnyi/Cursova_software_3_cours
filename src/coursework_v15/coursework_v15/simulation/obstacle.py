import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
from ament_index_python.packages import get_package_share_directory
import time
import uuid

from coursework_v15.configuration import load_config
from coursework_v15.core.geometry import SE2, segment_distance, targets_from_offsets, point_error
from coursework_v15.core.grid import GridMap
from coursework_v15.core.planning import AStarPlanner, smooth_path
from coursework_v15.map_processing import extend_unknown
from coursework_v15.world_geometry import read_boxes, StaticBox

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry, OccupancyGrid, Path as PathMessage
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException


def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class Observation(Node):
    def __init__(self,occupied_threshold):
        super().__init__('coursework_obstacle_scenario')
        self.set_parameters([Parameter('use_sim_time',value=True)])
        self.odom=self.path=self.map=self.scan=None;self.state=''
        self.occupied_threshold=occupied_threshold
        self.last_odometry_received=-math.inf
        self.create_subscription(Odometry,'/odometry',self.on_odometry,qos_profile_sensor_data)
        for name,kind,attribute in (('/scan',LaserScan,'scan'),('/coursework/state',String,'state')):
            self.create_subscription(kind,name,lambda m,a=attribute:setattr(self,a,m.data if a=='state' else m),qos_profile_sensor_data)
        for name,kind,attribute in (('/map',OccupancyGrid,'map'),('/coursework/path',PathMessage,'path')):
            self.create_subscription(kind,name,lambda m,a=attribute:setattr(self,a,m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf=Buffer();self.listener=TransformListener(self.tf,self)

    def on_odometry(self,message):
        self.odom=message
        self.last_odometry_received=time.monotonic()

    def transform(self):
        t=self.tf.lookup_transform('map','odom',Time()).transform
        return SE2(t.translation.x,t.translation.y,yaw(t.rotation))

    def path_world(self):
        if self.path is None:return []
        convert=self.transform().inverse() if self.path.header.frame_id=='map' else SE2()
        return [convert.point((p.pose.position.x,p.pose.position.y)) for p in self.path.poses]

    def position(self):
        p=self.odom.pose.pose.position
        return (p.x,p.y)

    def map_count(self,point,size):
        if self.map is None:return None
        m=self.map;origin=m.info.origin
        grid=GridMap(m.info.width,m.info.height,m.info.resolution,m.data,
                     origin.position.x,origin.position.y,yaw(origin.orientation))
        transform=self.transform()
        corners=[grid.world_to_cell(transform.point((point[0]+dx,point[1]+dy)))
                 for dx in (-size/2,size/2) for dy in (-size/2,size/2)]
        left=max(0,min(c[0] for c in corners)-1);right=min(grid.width-1,max(c[0] for c in corners)+1)
        bottom=max(0,min(c[1] for c in corners)-1);top=min(grid.height-1,max(c[1] for c in corners)+1)
        count=0
        for row in range(bottom,top+1):
            for col in range(left,right+1):
                if grid.value((col,row))>=self.occupied_threshold:count+=1
        return count

    def sector_min(self,point):
        if self.scan is None or self.odom is None:return None
        heading=yaw(self.odom.pose.pose.orientation)
        p=self.position();angle=math.atan2(point[1]-p[1],point[0]-p[0])-heading
        values=[]
        for i,d in enumerate(self.scan.ranges):
            a=self.scan.angle_min+i*self.scan.angle_increment
            difference=math.atan2(math.sin(a-angle),math.cos(a-angle))
            if abs(difference)<.2 and math.isfinite(d) and self.scan.range_min<=d<=self.scan.range_max:
                values.append(d)
        return min(values) if values else None


def reference_grid(boxes,clearance):
    resolution=.1;width=height=220;origin=-11.
    data=[]
    for row in range(height):
        y=origin+(row+.5)*resolution
        for col in range(width):
            x=origin+(col+.5)*resolution
            data.append(100 if any(box.clearance((x,y)) < resolution*math.sqrt(2)/2 for box in boxes) else 0)
    return GridMap(width,height,resolution,data,origin,origin).inflated(clearance)


def main():
    parser=argparse.ArgumentParser(description='Place an obstacle in Gazebo world coordinates.')
    parser.add_argument('--config',type=Path)
    parser.add_argument('--world', type=Path)
    parser.add_argument('--x',type=float,required=True);parser.add_argument('--y',type=float,required=True)
    parser.add_argument('--size',type=float,default=.6)
    parser.add_argument('--start-x',type=float,default=8.7);parser.add_argument('--start-y',type=float,default=3.)
    parser.add_argument('--dynamic',action='store_true');parser.add_argument('--trigger-distance',type=float,default=2.)
    parser.add_argument('--existing',nargs=2,type=float,action='append',default=[])
    parser.add_argument('--output',type=Path);parser.add_argument('--timeout',type=float,default=180.)
    args=parser.parse_args();point=(args.x,args.y);radius=args.size/math.sqrt(2)
    if args.output is None:
        args.output = Path('results') / f'obstacle_{uuid.uuid4().hex[:12]}.json'
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result=dict(kind='GAZEBO_OBSTACLE',world_point_m=point,size_m=args.size,dynamic=args.dynamic,spawned=False,
                path_obstruction_verified=False,scan_detection_verified=False,map_detection_verified=False)
    node=None
    def save():
        draft = args.output.with_suffix(args.output.suffix + '.tmp')
        draft.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding='utf-8')
        draft.replace(args.output)
    try:
        if args.size<=0 or not all(math.isfinite(v) for v in (*point,args.size)):
            raise ValueError('Invalid obstacle dimensions/coordinates')
        share = Path(get_package_share_directory('coursework_v15'))
        config = load_config(args.config or share / 'config/variant15.yaml')
        clearance=config['map']['clearance_m']+config['map']['control_reserve_m']
        boxes=list(read_boxes(args.world or share / 'assets/maze.sdf'))
        if min(b.clearance(point) for b in boxes)<=radius:
            raise ValueError('Obstacle overlaps a wall or lacks a conservative geometric separation')
        targets=targets_from_offsets((args.start_x,args.start_y),config['offsets_m'])
        if min(point_error(point,p) for p in targets)<=radius+.5:
            raise ValueError('Obstacle overlaps a target safety region')
        for p in args.existing:boxes.append(StaticBox('existing',SE2(*p),args.size,args.size,0,3))
        if any(box.name=='existing' and box.clearance(point)<=radius for box in boxes):
            raise ValueError('New obstacle overlaps an existing scenario obstacle')
        avoidance_grid=reference_grid(boxes+[StaticBox('new',SE2(*point),args.size,args.size,0,3)],clearance)
        rclpy.init(args=[]);node=Observation(config['map']['occupied_threshold']);deadline=time.monotonic()+args.timeout
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if node.odom is None or node.map is None or node.scan is None:continue
            try:node.transform()
            except TransformException:continue
            if point_error(point,node.position())<=radius+clearance:
                raise ValueError('Obstacle would overlap the drone safety region')
            if not args.dynamic:break
            if node.state not in ('FOLLOWING','following'):continue
            path=node.path_world()
            if len(path)<2:continue
            path_distance=min(segment_distance(point,a,b) for a,b in zip(path,path[1:]))
            intersects=path_distance<=args.size/2
            if not intersects:continue
            distance=point_error(point,node.position())
            if distance>args.trigger_distance:continue
            result.update(path_obstruction_verified=True,path_before_world_m=path,
                          obstacle_to_path_distance_m=path_distance,
                          state_at_insertion=node.state,drone_distance_at_insertion_m=distance)
            break
        else:raise TimeoutError('No eligible live path/trigger condition observed; obstacle not inserted')
        current=node.position()
        if not args.dynamic:
            m=node.map;origin=m.info.origin;tf=node.transform()
            grid=GridMap(m.info.width,m.info.height,m.info.resolution,m.data,
                origin.position.x,origin.position.y,yaw(origin.orientation),config['map']['occupied_threshold'],
                config['map']['unknown_policy'],config['map']['unknown_cost'])
            grid=extend_unknown(grid,[tf.point(current),*[tf.point(t) for t in targets]],config['map']['unknown_padding_m']).inflated(clearance)
            initial=AStarPlanner().plan(grid,tf.point(current),tf.point(targets[0]))
            reference=[tf.inverse().point(p) for p in smooth_path(grid,initial.points)] if initial.success else []
            path_distance=min((segment_distance(point,a,b) for a,b in zip(reference,reference[1:])),default=math.inf)
            intersects=initial.success and path_distance<=args.size/2
            result.update(reference_path_world_m=reference,path_obstruction_verified=intersects,obstacle_to_path_distance_m=path_distance if math.isfinite(path_distance) else None,
                          obstruction_evidence='Live LiDAR SLAM map, mission-equivalent A* and smoothing before insertion')
            if not intersects:raise ValueError('Static obstacle is not on the expected first-leg swept path')
        goal=node.path_world()[-1] if args.dynamic else targets[0]
        alternative=AStarPlanner().plan(avoidance_grid,current,goal)
        if not alternative.success and alternative.reason in ('start_blocked','goal_blocked'):
            base_grid = reference_grid(boxes+[StaticBox('new',SE2(*point),args.size,args.size,0,3)],
                                       config['map']['clearance_m'])
            alternative = AStarPlanner().plan(base_grid,current,goal)
        result.update(alternative_path_preflight=alternative.success,alternative_reason=alternative.reason,
            alternative_reference_points_world_m=alternative.points)
        if not alternative.success:raise ValueError('Obstacle blocks the available path; not a normal avoidance scenario')
        previous_odom=node.last_odometry_received
        fresh_deadline=time.monotonic()+.5
        while node.last_odometry_received<=previous_odom and time.monotonic()<fresh_deadline:
            rclpy.spin_once(node,timeout_sec=.02)
        if time.monotonic()-node.last_odometry_received>.2:
            raise ValueError('No fresh drone position immediately before obstacle creation')
        distance_now=point_error(point,node.position())
        if distance_now<=radius+clearance:
            raise ValueError('Drone approached the obstacle safety region before creation; no obstacle inserted')
        if args.dynamic:
            refreshed_path=node.path_world()
            distance_to_path=min((segment_distance(point,a,b) for a,b in zip(refreshed_path,refreshed_path[1:])),default=math.inf)
            if node.state!='FOLLOWING' or distance_to_path>args.size/2:
                raise ValueError('Live path/state changed before creation; obstacle no longer verified on the active path')
            result.update(path_before_world_m=refreshed_path,obstacle_to_path_distance_m=distance_to_path)
        result['drone_distance_before_creation_request_m']=distance_now
        result['odometry_age_before_creation_request_s']=time.monotonic()-node.last_odometry_received
        before_count=node.map_count(point,args.size);before_scan=node.sector_min(point)
        result.update(map_occupied_samples_before=before_count,scan_sector_min_before_m=before_scan)
        name='coursework_obstacle_'+uuid.uuid4().hex[:8]
        sdf=f'''<sdf version="1.9"><model name="{name}"><static>true</static>
        <pose>{args.x} {args.y} 1.5 0 0 0</pose><link name="box"><collision name="collision">
        <geometry><box><size>{args.size} {args.size} 3</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{args.size} {args.size} 3</size></box></geometry>
        <material><ambient>0.9 0.15 0.05 1</ambient><diffuse>0.9 0.15 0.05 1</diffuse></material>
        </visual></link></model></sdf>'''
        sdf_path=args.output.with_suffix('.sdf');sdf_path.write_text(sdf)
        command=['gz','service','-s','/world/maze/create','--reqtype','gz.msgs.EntityFactory',
                 '--reptype','gz.msgs.Boolean','--timeout','5000','--req',f'sdf_filename: "{sdf_path.resolve()}" allow_renaming: false']
        result.update(spawn_requested_monotonic_s=time.monotonic(),
                      spawn_requested_sim_s=node.get_clock().now().nanoseconds/1e9)
        spawn=subprocess.run(command,text=True,capture_output=True,timeout=10)
        result.update(spawn_ack_monotonic_s=time.monotonic(),
                      spawn_ack_sim_s=node.get_clock().now().nanoseconds/1e9)
        result.update(spawn_command=command,spawn_stdout=spawn.stdout,spawn_stderr=spawn.stderr,
                      spawned=spawn.returncode==0 and 'true' in spawn.stdout,entity_name=name)
        if not result['spawned']:raise RuntimeError('Gazebo did not acknowledge obstacle creation')
        save()
        deadline=time.monotonic()+(45 if args.dynamic else 20)
        result['states_after_insertion']=[]
        old_path=result.get('path_before_world_m',[])
        insertion_position=node.position()
        replanning_seen=False
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if not result['states_after_insertion'] or result['states_after_insertion'][-1]!=node.state:
                result['states_after_insertion'].append(node.state)
            replanning_seen=replanning_seen or node.state in ('REPLANNING','PLANNING')
            if node.odom is not None:
                velocity=node.odom.twist.twist.linear
                if replanning_seen and math.hypot(velocity.x,velocity.y)<.1:
                    result['stop_observed']=True
            count=node.map_count(point,args.size);scan=node.sector_min(point)
            result['map_occupied_samples_after']=count;result['scan_sector_min_after_m']=scan
            if count is not None and before_count is not None and count>before_count:
                result['map_detection_verified']=True
            expected=point_error(point,node.position())+radius
            if scan is not None and scan<=expected and (before_scan is None or scan<before_scan-.1):
                result['scan_detection_verified']=True
            if args.dynamic:
                live_path=node.path_world()
                if live_path and live_path!=old_path:
                    result['path_after_world_m']=live_path
                    result['new_path_minimum_center_distance_m']=min(segment_distance(point,a,b) for a,b in zip(live_path,live_path[1:]))
                    result['new_path_avoids_physical_obstacle']=result['new_path_minimum_center_distance_m']>args.size/2
                if replanning_seen and node.state=='FOLLOWING' and point_error(insertion_position,node.position())>.2:
                    result['motion_resumed']=True
            verified=result['map_detection_verified'] and result['scan_detection_verified']
            if verified and (not args.dynamic or (result.get('stop_observed') and result.get('motion_resumed') and result.get('new_path_avoids_physical_obstacle'))):break
        save();print(json.dumps(result,ensure_ascii=False))
        print(f'Obstacle log: {args.output}')
        verified=result['map_detection_verified'] and result['scan_detection_verified']
        if args.dynamic:verified=verified and result.get('stop_observed') and result.get('motion_resumed') and result.get('new_path_avoids_physical_obstacle')
        return 0 if verified else 1
    except KeyboardInterrupt:
        result['failure'] = 'interrupted'
        save()
        return 130
    except Exception as error:
        result['failure']=str(error);save();print(str(error),file=sys.stderr);return 1
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':raise SystemExit(main())
