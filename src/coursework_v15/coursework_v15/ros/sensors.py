import copy
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster


def _rpy(q):
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('Invalid odometry quaternion')
    x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(max(-1., min(1., 2*(w*y-z*x)))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


class SensorFrames(Node):
    def __init__(self):
        super().__init__('coursework_sensors')
        defaults = dict(odometry_topic='/odometry', raw_scan_topic='/scan',
                        filtered_scan_topic='/scan_filtered', sensor_height_m=0.35,
                        self_filter_radius_m=0.35, maximum_tilt_rad=0.14,
                        odometry_timeout_s=0.5, maximum_ray_height_error_m=0.45)
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        self.last_odometry = None
        self.last_received = -math.inf
        self.orientation = None
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        static = TransformStamped()
        static.header.stamp = self.get_clock().now().to_msg()
        static.header.frame_id = 'base_footprint'
        static.child_frame_id = 'laser_planar'
        static.transform.rotation.w = 1.
        self.static_tf.sendTransform(static)
        self.publisher = self.create_publisher(LaserScan, self.cfg['filtered_scan_topic'], qos_profile_sensor_data)
        self.diagnostics = self.create_publisher(String, '/coursework/sensor_quality', 10)
        self.create_subscription(Odometry, self.cfg['odometry_topic'], self.odometry, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.cfg['raw_scan_topic'], self.scan, qos_profile_sensor_data)

    def odometry(self, message):
        p, q = message.pose.pose.position, message.pose.pose.orientation
        try:
            if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
                raise ValueError('Invalid odometry position')
            roll, pitch, yaw = _rpy(q)
        except ValueError as error:
            self.get_logger().error(str(error))
            return
        self.last_odometry, self.orientation = message, (roll, pitch, yaw)
        self.last_received = time.monotonic()
        footprint = TransformStamped()
        footprint.header = copy.deepcopy(message.header)
        footprint.header.frame_id = message.header.frame_id or 'odom'
        footprint.child_frame_id = 'base_footprint'
        footprint.transform.translation.x, footprint.transform.translation.y = p.x, p.y
        footprint.transform.rotation.z, footprint.transform.rotation.w = math.sin(yaw/2), math.cos(yaw/2)
        body = TransformStamped()
        body.header.stamp = message.header.stamp
        body.header.frame_id, body.child_frame_id = 'base_footprint', 'base_link'
        body.transform.translation.z = p.z
        sy, cy = math.sin(yaw/2), math.cos(yaw/2)
        body.transform.rotation.x = cy*q.x + sy*q.y
        body.transform.rotation.y = cy*q.y - sy*q.x
        body.transform.rotation.z = cy*q.z - sy*q.w
        body.transform.rotation.w = cy*q.w + sy*q.z
        self.dynamic_tf.sendTransform([footprint, body])

    def scan(self, raw):
        if self.orientation is None or time.monotonic()-self.last_received > self.cfg['odometry_timeout_s']:
            return
        roll, pitch, _ = self.orientation
        stamp = raw.header.stamp.sec + raw.header.stamp.nanosec * 1e-9
        odom_stamp = self.last_odometry.header.stamp.sec + self.last_odometry.header.stamp.nanosec * 1e-9
        if abs(stamp - odom_stamp) > self.cfg['odometry_timeout_s']:
            return
        out = copy.deepcopy(raw)
        out.header.frame_id = 'laser_planar'
        out.range_min = max(raw.range_min, self.cfg['self_filter_radius_m'])
        out.ranges = [math.nan] * len(raw.ranges)
        cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
        rejected, valid = 0, 0
        tilted = max(abs(roll), abs(pitch)) > self.cfg['maximum_tilt_rad']
        if not tilted:
            for i, distance in enumerate(raw.ranges):
                if math.isinf(distance) and distance > 0:
                    if math.isnan(out.ranges[i]):
                        out.ranges[i] = math.inf
                    continue
                if not math.isfinite(distance) or not out.range_min <= distance <= raw.range_max:
                    rejected += 1
                    continue
                angle = raw.angle_min + i * raw.angle_increment
                x, y, z = distance*math.cos(angle), distance*math.sin(angle), self.cfg['sensor_height_m']
                rx, ry = cp*x + sp*(sr*y + cr*z), cr*y - sr*z
                rz = -sp*x + cp*(sr*y + cr*z)
                if abs(rz - self.cfg['sensor_height_m']) > self.cfg['maximum_ray_height_error_m']:
                    rejected += 1
                    continue
                angle2 = math.atan2(ry, rx)
                index = round((angle2-raw.angle_min)/raw.angle_increment)
                if 0 <= index < len(out.ranges):
                    distance2 = math.hypot(rx, ry)
                    previous = out.ranges[index]
                    out.ranges[index] = min(previous, distance2) if math.isfinite(previous) else distance2
                    valid += 1
        else:
            rejected = len(raw.ranges)
        self.publisher.publish(out)
        diagnostic = String()
        diagnostic.data = json.dumps(dict(tilt_rejected=tilted, roll_rad=roll,
            pitch_rad=pitch, accepted_beams=valid, rejected_beams=rejected))
        self.diagnostics.publish(diagnostic)


def main(args=None):
    rclpy.init(args=args)
    node = SensorFrames()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
