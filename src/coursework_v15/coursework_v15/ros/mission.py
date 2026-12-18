import math
import signal
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as PathMessage
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from tf2_ros import Buffer, TransformListener, TransformException

from ..configuration import load_config
from ..map_processing import extend_unknown
from ..core.geometry import SE2, point_error, targets_from_offsets
from ..core.grid import GridMap
from ..core.obstacle_shadow import add_shadow, infer_shadow, map_shadow, path_clear_of_map
from ..core.planning import AStarPlanner
from ..core.recovery import plan_with_recovery
from ..core.following import PathFollower
from ..core.mission import MissionMachine, State
from ..core.safety import FreshnessMonitor, valid_scan_min, lidar_stop_required
from ..core.metrics import RunLogger


def yaw(quaternion):
    q = quaternion
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class MissionNode(Node):
    def __init__(self):
        super().__init__('coursework_mission')
        self.set_parameters([Parameter('use_sim_time',value=True)])
        from ament_index_python.packages import get_package_share_directory
        self.declare_parameter('config_file', str(Path(get_package_share_directory('coursework_v15'))/'config/variant15.yaml'))
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('code_root', '')
        self.declare_parameter('speed', 0.0)
        self.declare_parameter('scenario', 'T2')
        self.config = c = load_config(self.get_parameter('config_file').value,
                                     self.get_parameter('speed').value,
                                     self.get_parameter('scenario').value)
        self.motion, self.safety, self.frames = c['motion'], c['safety'], c['frames']
        limits = c['timeouts_s']
        self.machine = MissionMachine(len(c['offsets_m']), {
            'readiness': limits['ready'], 'prearm': limits['prearm'], 'service': limits['service'],
            'takeoff': limits['takeoff'], 'hover': self.motion['hover_s'],
            'planning': limits['replan'], 'leg': limits['leg'], 'mission': limits['mission'],
            'landing': limits['landing'], 'stopping': self.motion['goal_dwell_s']+10.0,
        }, now=time.monotonic())
        self.freshness = FreshnessMonitor({key: limits[key] for key in ('status','odometry','scan','map','tf')})
        self.logger = RunLogger(self.get_parameter('output_dir').value, c,
                               self.get_parameter('code_root').value or Path(__file__).parents[3],
                               c['experiment']['scenario'])
        self.planner = AStarPlanner(c['planner']['neighbors'], c['planner']['heuristic'], c['planner']['heuristic_weight'])
        self.follower = PathFollower(self.motion['max_speed_mps'], self.motion['goal_tolerance_m'],
            self.motion['waypoint_tolerance_m'], self.motion['braking_accel_mps2'],
            self.motion['accel_limit_mps2'], self.motion['cross_track_limit_m'],
            self.motion['lookahead_s'], self.motion['turn_speed_mps'])
        self.status = self.odometry = self.scan = self.raw_map = self.grid = None
        self.start = self.targets = None
        self.position = None
        self.horizontal_speed = 0.0
        self.previous_odom = None
        self.minimum_scan = None
        self.ready_since = self.altitude_since = self.stop_since = None
        self.last_tick = time.monotonic()
        self.next_ready_log = 0.0
        self.last_tf_error = ''
        self.next_plan_at = self.next_prearm_at = 0.0
        self.pending_service = None
        self.map_revision = self.applied_revision = 0
        self.map_signature = None
        self.shadow_rays_odom = []
        self.shadow_scan = None
        self.accepted_occupancy = None
        self.interrupted_route = ()
        self.interrupted_occupancy = None
        self.shadow_used_for_stop = False
        self.plan_requested = False
        self.plan_requested_at = None
        self.path_transform = None
        self.recovery_entry_index = 0
        self.replanning = False
        self.worker = None
        self.plan_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='map_planner')
        self.finalized = False
        self.land_accepted = False
        self.land_accepted_at = None
        self.landing_confirmed = False
        self.arm_accepted = False
        self.last_command = (0.0,0.0,0.0)
        self.tf = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.tf, self)
        topics = c['topics']
        self.create_subscription(Status, topics['status'], self.on_status, qos_profile_sensor_data)
        self.create_subscription(Odometry, topics['odometry'], self.on_odometry, qos_profile_sensor_data)
        self.create_subscription(LaserScan, topics['scan'], self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, topics['map'], self.on_map,
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.velocity_pub = self.create_publisher(TwistStamped, topics['cmd_vel'], 10)
        self.path_pub = self.create_publisher(PathMessage, topics['path'],
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.state_pub = self.create_publisher(String, topics['state'], 10)
        services = c['services']
        self.service_clients = {'prearm': self.create_client(Trigger, services['prearm']),
                        'mode': self.create_client(ModeSwitch, services['mode']),
                        'arm': self.create_client(ArmMotors, services['arm']),
                        'takeoff': self.create_client(Takeoff, services['takeoff'])}
        self.timer = self.create_timer(1.0/self.motion['rate_hz'], self.tick,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.logger.event('adapter_started', time.monotonic(), state=self.machine.state.value)
        self.get_logger().info('Run directory: ' + str(self.logger.directory))

    def on_status(self, message):
        self.status = message
        self.freshness.update('status',time.monotonic())
        if message.armed:
            self.machine.armed = True
        if message.flying:
            self.machine.airborne = True

    def on_odometry(self, message):
        if not self.stamp_valid(message.header.stamp, 'odometry'):
            return
        if message.header.frame_id != self.frames['odom']:
            self.event('data_lost', 'unexpected_odometry_frame:' + message.header.frame_id)
            return
        p = message.pose.pose.position
        q = message.pose.pose.orientation
        norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,norm)) or abs(norm-1.0)>0.01:
            self.event('data_lost','invalid_odometry')
            return
        now = time.monotonic()
        simulation_stamp = message.header.stamp.sec+message.header.stamp.nanosec/1e9
        if self.previous_odom is not None:
            previous, stamp = self.previous_odom
            if simulation_stamp <= stamp:
                return
            self.horizontal_speed = math.hypot(p.x-previous[0],p.y-previous[1])/(simulation_stamp-stamp)
        self.previous_odom = ((p.x,p.y),simulation_stamp)
        self.odometry = message
        self.freshness.update('odometry',now)

    def on_scan(self, message):
        if not self.stamp_valid(message.header.stamp, 'scan'):
            return
        self.scan = message
        try:
            self.minimum_scan = valid_scan_min(message.ranges,message.range_min,message.range_max)
        except ValueError:
            self.event('data_lost','invalid_lidar_range_bounds')
            return
        if self.minimum_scan is not None:
            self.freshness.update('scan',time.monotonic())
        elif not any(math.isinf(r) and r>0 for r in message.ranges) and self.machine.state not in (State.WAIT_READY,State.LANDING):
            self.event('data_lost','all_lidar_returns_invalid')

    def stamp_valid(self, stamp, key):
        if stamp.sec < 0:
            return False
        age = (self.get_clock().now()-Time.from_msg(stamp)).nanoseconds/1e9
        return -self.safety['stamp_future_tolerance_s'] <= age <= self.config['timeouts_s'][key]

    def on_map(self, message):
        if not self.stamp_valid(message.header.stamp, 'map'):
            return
        if message.header.frame_id != self.frames['map']:
            self.event('data_lost','unexpected_map_frame:' + message.header.frame_id)
            return
        try:
            info = message.info
            q = info.origin.orientation
            norm = q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
            if (info.width<=0 or info.height<=0 or info.resolution<=0 or
                not all(math.isfinite(v) for v in (info.resolution,info.origin.position.x,info.origin.position.y,norm)) or
                abs(norm-1.0)>0.01):
                raise ValueError('invalid_map_geometry')
            if len(message.data)!=message.info.width*message.info.height or any(v < -1 or v > 100 for v in message.data):
                raise ValueError('invalid_occupancy_data')
            signature = (message.info.width,message.info.height,message.info.resolution,
                         message.info.origin.position.x,message.info.origin.position.y,
                         yaw(message.info.origin.orientation),bytes((v+1 for v in message.data)))
        except (ValueError,OverflowError) as exc:
            self.event('data_lost','invalid_occupancy_grid:'+str(exc))
            return
        self.freshness.update('map',time.monotonic())
        self.raw_map = message
        if signature != self.map_signature:
            self.map_signature = signature
            self.map_revision += 1

    def map_from_odom(self):
        transform = self.tf.lookup_transform(self.frames['map'],self.frames['odom'],Time())
        stamp = Time.from_msg(transform.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds/1e9
        if not -self.safety['tf_future_tolerance_s'] <= age <= self.config['timeouts_s']['tf']:
            raise ValueError('stale_map_odom_tf')
        body = self.tf.lookup_transform(self.frames['odom'],self.frames['base'],Time())
        body_age = (self.get_clock().now()-Time.from_msg(body.header.stamp)).nanoseconds/1e9
        if not -self.safety['tf_future_tolerance_s'] <= body_age <= self.config['timeouts_s']['tf']:
            raise ValueError('stale_odom_base_tf')
        if self.scan is not None:
            self.tf.lookup_transform(self.frames['base'],self.scan.header.frame_id,Time())
        self.freshness.update('tf',time.monotonic())
        t = transform.transform
        return SE2(t.translation.x,t.translation.y,yaw(t.rotation))

    def event(self, event, reason=''):
        self.apply(self.machine.handle(event,time.monotonic(),reason))

    def apply(self, transition):
        if transition.actions:
            self.logger.event('transition',time.monotonic(),state=transition.state.value,
                              actions=list(transition.actions),reason=transition.reason)
            self.get_logger().info(transition.state.value + (' ' + transition.reason if transition.reason else ''))
        for action in transition.actions:
            if action == 'zero':
                self.follower.stop()
                self.publish_velocity()
            elif action in ('prearm','guided','arm','takeoff','land'):
                self.request(action)
            elif action == 'plan':
                self.plan_requested = True
                self.plan_requested_at = time.monotonic()
            elif action == 'invalidate_path':
                self.interrupted_route = self.follower.remaining_path(self.position)
                self.interrupted_occupancy = self.accepted_occupancy
                self.shadow_used_for_stop = transition.reason == 'lidar_obstacle_on_active_path'
                self.next_plan_at = time.monotonic()+self.config['map']['replan_observation_s']
                self.follower.path = ()
                self.publish_path(())
                self.replanning = True
            elif action == 'record_checkpoint':
                p = self.odometry.pose.pose.position
                index = self.machine.goal_index
                self.logger.checkpoint(index,self.targets[index],(p.x,p.y),time.monotonic())
                self.stop_since = time.monotonic()
            elif action.startswith('finalize_'):
                self.finish(action == 'finalize_success')

    def request(self, action):
        expected = self.machine.state
        if action == 'prearm':
            client, request = self.service_clients['prearm'], Trigger.Request()
        elif action in ('guided','land'):
            client, request = self.service_clients['mode'], ModeSwitch.Request()
            request.mode = self.safety['guided_mode' if action=='guided' else 'land_mode']
        elif action == 'arm':
            client, request = self.service_clients['arm'], ArmMotors.Request()
            request.arm = True
            self.machine.armed = True
        else:
            client, request = self.service_clients['takeoff'], Takeoff.Request()
            request.alt = float(self.motion['takeoff_height_m'])
        if not client.service_is_ready():
            self.event('service_failed',action+'_service_unavailable')
            return
        if action == 'takeoff':
            self.logger.start_flight(time.monotonic(),self.get_clock().now().nanoseconds/1e9)
        future = client.call_async(request)
        if self.pending_service is not None:
            self.pending_service[0].cancel()
        self.pending_service = (future,action,expected,time.monotonic())

    def process_service(self, now):
        if self.pending_service is None:
            if self.machine.state == State.PREARM and now >= self.next_prearm_at:
                self.request('prearm')
            elif self.machine.state == State.ARM and self.arm_accepted and self.status and self.status.armed:
                self.event('service_ok')
            return
        future,action,expected,began = self.pending_service
        if self.machine.state != expected:
            future.cancel()
            self.pending_service = None
            return
        if now-began > self.config['timeouts_s']['service']:
            future.cancel()
            self.pending_service = None
            self.event('service_failed',action+'_response_timeout')
            return
        if not future.done():
            return
        self.pending_service = None
        try:
            response = future.result()
            ok = (response.success if action=='prearm' else
                  response.result if action=='arm' else
                  response.status and response.curr_mode == self.safety['guided_mode' if action=='guided' else 'land_mode']
                  if action in ('guided','land') else response.status)
        except Exception as exc:
            self.event('service_failed',action+':'+str(exc))
            return
        self.logger.event('service_response',now,action=action,accepted=bool(ok),response=str(response))
        if not ok:
            if action == 'prearm':
                self.next_prearm_at = now+self.safety['prearm_retry_s']
                return
            self.event('service_failed',action+'_rejected')
        elif action == 'land':
            self.land_accepted = True
            self.land_accepted_at = now
        elif action == 'arm':
            self.arm_accepted = True
            if self.status and self.status.armed:
                self.event('service_ok')
        elif action != 'takeoff':
            self.event('service_ok')

    def publish_velocity(self, vx=0.0, vy=0.0, vz=0.0):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frames['command']
        message.twist.linear.x, message.twist.linear.y, message.twist.linear.z = float(vx),float(vy),float(vz)
        self.velocity_pub.publish(message)
        self.last_command = (vx,vy,vz)

    def publish_path(self, points):
        message = PathMessage()
        message.header.frame_id = self.frames['map']
        message.header.stamp = self.get_clock().now().to_msg()
        for x,y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x,pose.pose.position.y = float(x),float(y)
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self.path_pub.publish(message)

    def occupancy_grid(self, message):
        info = message.info
        cfg = self.config['map']
        return GridMap(info.width,info.height,info.resolution,message.data,
            info.origin.position.x,info.origin.position.y,yaw(info.origin.orientation),
            cfg['occupied_threshold'],cfg['unknown_policy'],cfg['unknown_cost'])

    def observe_obstacle(self, transform, replanning=False):
        route = self.interrupted_route if replanning else self.follower.remaining_path(self.position)
        previous = self.interrupted_occupancy if replanning else self.accepted_occupancy
        if not route or previous is None or (replanning and self.shadow_used_for_stop):
            return
        cfg = self.config['map']
        pose = self.odometry.pose.pose
        source = SE2(pose.position.x,pose.position.y,yaw(pose.orientation))
        sensor = transform.compose(source)
        rays = ()
        if self.scan is not None and self.scan is not self.shadow_scan:
            scan_time = Time.from_msg(self.scan.header.stamp)
            try:
                tf = self.tf.lookup_transform(self.frames['odom'],self.scan.header.frame_id,scan_time).transform
                sensor = transform.compose(SE2(tf.translation.x,tf.translation.y,yaw(tf.rotation)))
                time_matched = True
            except TransformException:
                odom_time = Time.from_msg(self.odometry.header.stamp)
                time_matched = abs((odom_time-scan_time).nanoseconds) <= 90_000_000
            if time_matched:
                self.shadow_scan = self.scan
                rays = infer_shadow(previous, route, sensor, self.scan.ranges, self.scan.angle_min,
                    self.scan.angle_increment, self.scan.range_min, cfg['shadow_scan_horizon_m'],
                    cfg['shadow_detection_m'], cfg['shadow_depth_m'], cfg['shadow_association_m'])
        evidence = 'lidar_shadow_observed'
        if not rays and replanning:
            rays = map_shadow(previous, self.occupancy_grid(self.raw_map), route, self.position,
                              cfg['shadow_detection_m'], cfg['shadow_depth_m'])
            evidence = 'map_shadow_observed'
        if not rays:
            return
        inverse = transform.inverse()
        self.shadow_rays_odom.extend((inverse.point(a), inverse.point(b)) for a,b in rays)
        self.map_revision += 1
        self.logger.event(evidence, time.monotonic(),
                          observed_rays=len(rays), map_revision=self.map_revision,
                          ray_segments_odom=[[inverse.point(a),inverse.point(b)] for a,b in rays])
        if replanning:
            self.shadow_used_for_stop = True
        else:
            self.event('path_blocked','lidar_obstacle_on_active_path')

    def raw_path_clear(self, path, radius):
        info = self.raw_map.info
        cfg = self.config['map']
        origin = SE2(info.origin.position.x,info.origin.position.y,yaw(info.origin.orientation))
        return path_clear_of_map(self.raw_map.data, info.width, info.height, info.resolution,
                                 origin, path, radius, cfg['occupied_threshold'],
                                 cfg['unknown_policy']=='blocked')

    def submit_map_work(self, transform, kind):
        source = self.raw_map
        p = self.odometry.pose.pose.position
        start = transform.point((p.x,p.y))
        targets = tuple(transform.point(t) for t in self.targets)
        old_path = self.follower.remaining_path(start)
        reserved_suffix = self.follower.path[max(self.follower.index,self.recovery_entry_index):]
        goal_index, revision = self.machine.goal_index,self.map_revision
        cfg = self.config['map']
        rays = tuple((transform.point(a),transform.point(b)) for a,b in self.shadow_rays_odom)
        def compute():
            began = time.perf_counter()
            observed = self.occupancy_grid(source)
            grid = observed
            if cfg['unknown_policy']=='penalized':
                grid = extend_unknown(grid,(start,)+targets,cfg['unknown_padding_m'])
            grid = add_shadow(grid, rays, cfg['shadow_padding_m'])
            safety_grid = grid.inflated(cfg['clearance_m'])
            reserved_grid = grid.inflated(cfg['clearance_m']+cfg['control_reserve_m'])
            if kind == 'validate':
                valid = safety_grid.path_free(old_path) and reserved_grid.path_free(reserved_suffix)
                return safety_grid,observed,valid,None,(time.perf_counter()-began)*1000
            recovery = plan_with_recovery(self.planner,reserved_grid,safety_grid,start,targets[goal_index],
                max_connector_m=cfg['recovery_max_connector_m'],smoothing=self.config['planner']['smoothing'],
                max_search_cells=cfg['recovery_max_search_cells'],max_candidates=cfg['recovery_max_candidates'])
            return safety_grid,observed,None,recovery,(time.perf_counter()-began)*1000
        self.worker = (self.plan_executor.submit(compute),kind,goal_index,revision,transform)

    def process_map_work(self, now, transform):
        if self.worker is not None:
            future,kind,goal_index,revision,planned_transform = self.worker
            if not future.done():
                return
            self.worker = None
            try:
                grid,observed,valid,recovery,total_ms = future.result()
            except Exception as exc:
                self.event('abort','map_processing:'+str(exc))
                return
            if goal_index != self.machine.goal_index or self.machine.terminal:
                return
            if self.transform_drifted(planned_transform,transform):
                self.logger.event('discarded_plan_transform_drift',now,map_revision=revision)
                if self.machine.state == State.FOLLOWING:
                    self.event('path_blocked','map_transform_changed')
                self.plan_requested = True
                return
            self.grid = grid
            self.applied_revision = revision
            if kind == 'validate':
                if not valid and self.machine.state == State.FOLLOWING:
                    self.event('path_blocked','map_path_collision')
                elif valid and self.machine.state == State.FOLLOWING:
                    self.accepted_occupancy = observed
            elif self.machine.state in (State.PLANNING,State.REPLANNING):
                plan,points = recovery.plan,recovery.points
                if plan.success and revision != self.map_revision and not self.raw_path_clear(
                    points,self.config['map']['clearance_m']
                ):
                    self.logger.event('discarded_plan_new_occupancy',now,map_revision=revision)
                    self.next_plan_at = now
                    return
                if plan.success:
                    self.accepted_occupancy = observed
                    self.interrupted_route = ()
                    self.interrupted_occupancy = None
                    self.path_transform = planned_transform
                    self.recovery_entry_index = recovery.entry_index
                    critical = (self.recovery_entry_index,) if recovery.recovered and self.recovery_entry_index<len(points)-1 else ()
                    self.follower.set_path(points,critical_indices=critical,
                        critical_tolerance=min(self.config['map']['recovery_entry_tolerance_m'],grid.resolution/4))
                    self.publish_path(points)
                    published_at = time.monotonic()
                    published_ms = (published_at-self.plan_requested_at)*1000 if self.plan_requested_at else total_ms
                    self.logger.record_plan(plan,points,replan=self.replanning,goal_index=goal_index,
                                            planning_ms=published_ms,published_at=published_at,
                                            map_from_odom=planned_transform)
                    self.logger.event('plan_pipeline',now,planning_to_publish_ms=published_ms,computation_ms=total_ms,map_revision=revision,
                                      clearance_recovery=recovery.metadata)
                    self.plan_requested = False
                    self.replanning = False
                    self.event('plan_ok')
                else:
                    self.logger.event('plan_failed',now,reason=plan.reason,expanded_cells=plan.expanded,
                                      computation_ms=total_ms,map_revision=revision)
                    self.event('plan_failed',plan.reason)
                    self.next_plan_at = now+1.0
        if self.worker is None and self.raw_map is not None and self.targets is not None:
            if self.plan_requested and now >= self.next_plan_at and self.machine.state in (State.PLANNING,State.REPLANNING):
                self.submit_map_work(transform,'plan')
            elif self.machine.state == State.FOLLOWING and self.map_revision != self.applied_revision:
                self.submit_map_work(transform,'validate')

    def directional_scan_min(self, map_velocity, transform):
        if self.scan is None or math.hypot(*map_velocity)<1e-6:
            return None
        p = self.odometry.pose.pose
        heading = yaw(p.orientation)+transform.yaw
        command_angle = math.atan2(map_velocity[1],map_velocity[0])-heading
        width = self.config['map']['clearance_m']
        relevant = []
        forward_observed = forward_total = 0
        for i,r in enumerate(self.scan.ranges):
            angle = self.scan.angle_min+i*self.scan.angle_increment-command_angle
            difference = math.atan2(math.sin(angle),math.cos(angle))
            if abs(difference)<=self.safety['forward_observation_half_angle_rad']:
                forward_total += 1
                if (math.isfinite(r) and self.scan.range_min<r<=self.scan.range_max) or (math.isinf(r) and r>0):
                    forward_observed += 1
            if math.isfinite(r) and self.scan.range_min < r <= self.scan.range_max:
                relative = self.scan.angle_min+i*self.scan.angle_increment-command_angle
                along,side = r*math.cos(relative),r*math.sin(relative)
                if along > 0 and abs(side)<width:
                    relevant.append(along)
        if not forward_total or forward_observed/forward_total < self.safety['minimum_forward_observed_fraction']:
            return None
        return min(relevant) if relevant else self.scan.range_max

    def transform_drifted(self, previous, current):
        if previous is None:
            return False
        return (math.hypot(previous.x-current.x,previous.y-current.y)>self.config['map']['transform_drift_m'] or
            abs(math.atan2(math.sin(previous.yaw-current.yaw),math.cos(previous.yaw-current.yaw)))>
            self.config['map']['transform_drift_rad'])

    def tick(self):
        if self.machine.terminal:
            return
        try:
            self.control_tick()
        except Exception as exc:
            self.get_logger().error('Control exception: '+repr(exc))
            self.event('abort','control_exception:'+repr(exc))

    def control_tick(self):
        now = time.monotonic()
        dt,self.last_tick = now-self.last_tick,now
        self.process_service(now)
        if self.machine.terminal:
            return
        try:
            transform = self.map_from_odom()
        except (TransformException,ValueError) as exc:
            transform = None
            self.last_tf_error = str(exc)
        now = time.monotonic()
        missing = self.freshness.check(now)
        state = self.machine.state
        self.state_pub.publish(String(data=state.value))
        if state == State.WAIT_READY:
            ready = (not missing and transform is not None and all(c.service_is_ready() for c in self.service_clients.values())
                     and self.velocity_pub.get_subscription_count()>0)
            if now>=self.next_ready_log:
                self.logger.event('readiness',now,missing=list(missing),tf_available=transform is not None,
                    services={key:client.service_is_ready() for key,client in self.service_clients.items()},
                    velocity_subscribers=self.velocity_pub.get_subscription_count())
                self.next_ready_log = now+self.safety['ready_stable_s']
            if ready:
                self.ready_since = self.ready_since or now
                if now-self.ready_since >= self.safety['ready_stable_s']:
                    if self.status.armed or self.status.flying:
                        self.event('abort','fresh_ground_simulation_required')
                        return
                    p = self.odometry.pose.pose.position
                    self.start = (p.x,p.y,p.z)
                    self.targets = targets_from_offsets((p.x,p.y),self.config['offsets_m'])
                    self.logger.event('route_anchored',now,start=self.start,targets_odom=self.targets,
                                      odometry_frame=self.odometry.header.frame_id)
                    self.event('ready')
            else:
                self.ready_since = None
        elif state == State.LANDING:
            if self.status and self.land_accepted:
                status_stamp = self.freshness.stamps.get('status',0)
                odom_age = now-self.freshness.stamps.get('odometry',0)
                odom_fresh = self.odometry is not None and odom_age<=self.config['timeouts_s']['odometry']
                altitude_ground = (odom_fresh and (self.start is None or
                    self.odometry.pose.pose.position.z-self.start[2]<self.safety['altitude_ground_tolerance_m']))
                ap_ground = (not self.status.armed and not self.status.flying and
                    now-status_stamp<self.config['timeouts_s']['status'] and status_stamp>=self.land_accepted_at)
                if ap_ground and (altitude_ground or not odom_fresh):
                    if not odom_fresh:
                        self.logger.event('landing_confirmed_via_AP_status',now,
                            odometry_age_s=odom_age,armed=False,flying=False,
                            confirmation='fresh ArduPilot land detector and disarm after accepted LAND; odometry unavailable')
                    self.landing_confirmed = True
                    self.event('landed')
        elif missing or transform is None:
            self.event('data_lost','stale_or_missing:'+','.join(missing)+
                       (';tf:'+self.last_tf_error if transform is None else ''))
        elif state in (State.TAKEOFF,State.HOVER,State.PLANNING,State.REPLANNING,State.FOLLOWING,State.STOPPING):
            if self.status is not None and not self.status.armed:
                self.event('unexpected_disarm')
                return
            p = self.odometry.pose.pose.position
            altitude = p.z-self.start[2]
            self.position = transform.point((p.x,p.y))
            if state == State.FOLLOWING and not self.transform_drifted(self.path_transform,transform):
                self.observe_obstacle(transform)
            elif state == State.REPLANNING and self.worker is None:
                self.observe_obstacle(transform,replanning=True)
            self.process_map_work(now,transform)
            state = self.machine.state
            if self.machine.terminal or state == State.LANDING:
                return
            if state == State.FOLLOWING and self.transform_drifted(self.path_transform,transform):
                self.event('path_blocked','map_transform_changed')
                return
            if self.minimum_scan is not None and self.minimum_scan < self.config['map']['clearance_m'] and self.status.flying:
                self.logger.event('clearance_breach',time.monotonic(),minimum_lidar_m=self.minimum_scan,
                                  required_clearance_m=self.config['map']['clearance_m'])
                self.logger.telemetry(now,self.machine.state.value,(p.x,p.y),p.z,*self.last_command[:2],
                                      self.minimum_scan,airborne=True)
                reason = 'critical_lidar_range' if self.minimum_scan < self.safety['critical_range_m'] else 'base_clearance_breach'
                self.event('critical_obstacle',reason)
                return
            if state == State.TAKEOFF:
                if abs(altitude-self.motion['takeoff_height_m'])<=self.motion['altitude_tolerance_m'] and self.status.flying:
                    self.altitude_since = self.altitude_since or now
                    if now-self.altitude_since >= self.safety['ready_stable_s']:
                        self.event('airborne')
                else:
                    self.altitude_since = None
            elif state == State.FOLLOWING and self.machine.state == State.FOLLOWING:
                if self.map_revision != self.applied_revision and not self.raw_path_clear(
                    self.follower.remaining_path(self.position),self.config['map']['clearance_m']
                ):
                    self.event('path_blocked','new_occupancy_on_active_path')
                elif abs(altitude-self.motion['takeoff_height_m'])>self.motion['altitude_tolerance_m']:
                    self.publish_velocity(0,0,self.altitude_command(altitude))
                else:
                    follow = self.follower.command(self.position,dt,self.grid)
                    if follow.blocked:
                        self.event('path_blocked',follow.reason)
                    elif follow.reached:
                        self.publish_velocity()
                        if point_error((p.x,p.y),self.targets[self.machine.goal_index])>self.motion['goal_tolerance_m']:
                            self.event('path_blocked','goal_transform_drift')
                            return
                        if self.horizontal_speed <= self.motion['stopped_speed_mps']:
                            self.stop_since = self.stop_since or now
                            if now-self.stop_since >= self.motion['goal_dwell_s']:
                                self.event('goal_reached')
                        else:
                            self.stop_since = None
                    else:
                        self.stop_since = None
                        projected = self.directional_scan_min((follow.vx,follow.vy),transform)
                        if lidar_stop_required(projected,max(self.horizontal_speed,math.hypot(follow.vx,follow.vy)),
                            self.config['map']['clearance_m'],dt,self.motion['braking_accel_mps2']):
                            self.event('path_blocked','lidar_swept_path_stop')
                        else:
                            vx,vy = transform.inverse().vector((follow.vx,follow.vy))
                            self.publish_velocity(vx,vy,self.altitude_command(altitude))
            elif state == State.STOPPING:
                self.publish_velocity()
                target = self.targets[self.machine.goal_index]
                if point_error((p.x,p.y),target)>self.motion['goal_tolerance_m']:
                    self.event('abort','checkpoint_drift_after_stop')
                elif now-self.stop_since>=self.motion['goal_dwell_s'] and self.horizontal_speed<=self.motion['stopped_speed_mps']:
                    self.stop_since = None
                    self.event('stopped')
            elif state in (State.HOVER,State.PLANNING,State.REPLANNING):
                self.publish_velocity(0,0,self.altitude_command(altitude))
        self.apply(self.machine.tick(time.monotonic()))
        if self.odometry is not None and not self.machine.terminal:
            p = self.odometry.pose.pose.position
            self.logger.telemetry(now,self.machine.state.value,(p.x,p.y),p.z,*self.last_command[:2],
                                  self.minimum_scan,airborne=bool(self.status and self.status.flying))

    def altitude_command(self, altitude):
        cap = self.motion['max_vertical_speed_mps']
        return max(-cap,min(cap,self.motion['altitude_kp']*(self.motion['takeoff_height_m']-altitude)))

    def finish(self, success):
        if not self.finalized:
            self.logger.finalize(time.monotonic(),'success' if success else 'failure',
                reason=self.machine.failure_reason,
                landed=self.landing_confirmed,
                sim_time=self.get_clock().now().nanoseconds/1e9)
            self.finalized = True
            self.timer.cancel()

    def close(self):
        if not self.finalized:
            self.logger.finalize(time.monotonic(),'interrupted',reason=self.machine.failure_reason or 'process_interrupted',landed=False)
            self.finalized = True
        self.plan_executor.shutdown(wait=False,cancel_futures=True)


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(_signum, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    node = MissionNode()
    try:
        while rclpy.ok() and not node.machine.terminal:
            rclpy.spin_once(node,timeout_sec=0.1)
    except KeyboardInterrupt:
        node.event('abort','operator_interrupt')
        deadline = time.monotonic()+node.config['timeouts_s']['landing']
        while rclpy.ok() and not node.machine.terminal and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.1)
    finally:
        node.close()
        success = node.machine.state == State.COMPLETE
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
