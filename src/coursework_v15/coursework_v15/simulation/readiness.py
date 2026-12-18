import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan
from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException


class Readiness(Node):
    def __init__(self):
        super().__init__('coursework_readiness')
        self.set_parameters([Parameter('use_sim_time',value=True)])
        self.messages={};self.received={}
        for name,kind in (('/odometry',Odometry),('/scan',LaserScan),('/scan_filtered',LaserScan),('/ap/v1/status',Status)):
            self.create_subscription(kind,name,lambda message,n=name:self.receive(n,message),qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',lambda message:self.receive('/map',message),
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.service_clients=[self.create_client(kind,name) for name,kind in
            (('/ap/v1/prearm_check',Trigger),('/ap/v1/mode_switch',ModeSwitch),
             ('/ap/v1/arm_motors',ArmMotors),('/ap/v1/experimental/takeoff',Takeoff))]
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)

    def receive(self,name,message):
        self.messages[name]=message;self.received[name]=time.monotonic()

    def inspect(self):
        now=time.monotonic();failures=[];transforms={}
        for name in ('/odometry','/scan','/scan_filtered','/map','/ap/v1/status'):
            if name not in self.messages or now-self.received.get(name,-math.inf)>3.:
                failures.append('missing_or_stale:'+name)
        for client in self.service_clients:
            if not client.service_is_ready(): failures.append('missing_service:'+client.srv_name)
        for parent,child in (('map','odom'),('odom','base_footprint'),('base_footprint','base_link'),('base_footprint','laser_planar')):
            try:
                t=self.buffer.lookup_transform(parent,child,Time())
                stamp=t.header.stamp.sec+t.header.stamp.nanosec*1e-9
                transforms[parent+'<-'+child]=dict(stamp_s=stamp,
                    translation=[t.transform.translation.x,t.transform.translation.y,t.transform.translation.z],
                    quaternion=[t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w])
            except TransformException:
                failures.append('missing_tf:'+parent+'<-'+child)
        if '/scan_filtered' in self.messages:
            scan=self.messages['/scan_filtered']
            usable=sum(1 for v in scan.ranges if (math.isfinite(v) and scan.range_min<=v<=scan.range_max) or (math.isinf(v) and v>0))
            if usable < len(scan.ranges)*.5: failures.append('insufficient_valid_lidar')
        return failures,transforms


def main():
    parser=argparse.ArgumentParser(description='Check the ROS topics, services and transforms.')
    parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--timeout',type=float,default=90.)
    args=parser.parse_args()
    rclpy.init(args=[]);node=Readiness();start=time.monotonic();stable=None
    success=False
    while time.monotonic()-start < args.timeout:
        rclpy.spin_once(node,timeout_sec=.1)
        failures,transforms=node.inspect()
        if failures: stable=None
        elif stable is None: stable=time.monotonic()
        elif time.monotonic()-stable>=2.:
            success=True;break
    failures,transforms=node.inspect()
    result=dict(kind='ROS_GAZEBO_READINESS',verified=success,elapsed_s=time.monotonic()-start,
        failures=failures,tf=transforms,topics=node.get_topic_names_and_types(),
        services=node.get_service_names_and_types())
    odom=node.messages.get('/odometry')
    if odom:
        p=odom.pose.pose.position
        result['odometry']=dict(frame=odom.header.frame_id,child=odom.child_frame_id,position_m=[p.x,p.y,p.z])
    for name in ('/scan','/scan_filtered'):
        scan=node.messages.get(name)
        if scan:
            finite=[v for v in scan.ranges if math.isfinite(v) and scan.range_min<=v<=scan.range_max]
            result[name]=dict(frame=scan.header.frame_id,samples=len(scan.ranges),range_min_m=scan.range_min,
                range_max_m=scan.range_max,min_valid_m=min(finite) if finite else None,finite_beams=len(finite))
    grid=node.messages.get('/map')
    if grid:
        result['map']=dict(frame=grid.header.frame_id,width=grid.info.width,height=grid.info.height,
                          resolution_m=grid.info.resolution,known_cells=sum(v>=0 for v in grid.data))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2,ensure_ascii=False),encoding='utf-8')
    print(json.dumps(dict(verified=success,failures=failures,output=str(args.output))))
    node.destroy_node();rclpy.shutdown()
    return 0 if success else 1


if __name__=='__main__':raise SystemExit(main())
