"""Isolated LD06 geometry test. No hardware or velocity topics."""
import math
import time
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

rclpy.init()
n = rclpy.create_node('rf2o_test')
tf = StaticTransformBroadcaster(n)
m = TransformStamped()
m.header.frame_id = 'base_footprint'
m.child_frame_id = 'base_lidar_link'
m.header.stamp = n.get_clock().now().to_msg()
m.transform.translation.x = 0.04027464
m.transform.translation.z = 0.12
m.transform.rotation.z = math.sin(1.5708 / 2)
m.transform.rotation.w = math.cos(1.5708 / 2)
tf.sendTransform(m)
pub = n.create_publisher(LaserScan, '/scan', 5)
poses = []
stamps = []

def result(o):
    stamps.append(o.header.stamp.sec*10**9 + o.header.stamp.nanosec)
    p, q = o.pose.pose.position, o.pose.pose.orientation
    poses.append([p.x, p.y, 2*math.atan2(q.z,q.w),o.twist.twist.linear.x,o.twist.twist.linear.y,o.twist.twist.angular.z])

n.create_subscription(Odometry, '/odom/laser', result, 10)
def spin(dt):
    end = time.monotonic()+dt
    while time.monotonic()<end:
        rclpy.spin_once(n,timeout_sec=.005)
spin(1.2)
start = n.get_clock().now().nanoseconds
for i in range(55):
    k = 503+i%4
    x = min(.4, max(0,i-4)*.02)
    theta = min(.4, max(0,i-28)*.02)
    a = np.linspace(0,2*np.pi,k) + theta + 1.5708
    c,s = np.cos(a),np.sin(a)
    ox,oy = x+.04027464*math.cos(theta),.04027464*math.sin(theta)
    ranges = np.minimum((np.where(c>0,3.,-2.)-ox)/c,(np.where(s>0,1.6,-2.1)-oy)/s)
    scan = LaserScan()
    scan.header.frame_id = m.child_frame_id
    scan.header.stamp = rclpy.time.Time(nanoseconds=start+i*100000000).to_msg()
    scan.angle_min,scan.angle_max = 0., 2*math.pi
    scan.angle_increment = 2*math.pi/(k-1)
    scan.range_min,scan.range_max = .02,25.
    # Same scene in alternate old (increasing angle) and new (time-ordered)
    # LD06 messages. RF2O must never reflect the motion or restamp it.
    if i % 2:
        scan.angle_min, scan.angle_max = scan.angle_max, scan.angle_min
        scan.angle_increment = -scan.angle_increment
        ranges = ranges[::-1]
    scan.scan_time = 0.1
    scan.time_increment = .1/(k-1)
    scan.ranges = ranges.tolist()
    pub.publish(scan)
    spin(.055)
spin(.3)
d = np.array(poses)
print('poses',len(d))
print('forward [x y yaw vx vy wz]',d[18])
print('final [x y yaw vx vy wz]',d[-1])
assert (np.diff(stamps) > 0).all()
assert all((t-start) % 100000000 == 0 and start < t < start+5500000000 for t in stamps)
assert len(d)>=50 and np.isfinite(d).all()
assert np.max(np.abs(d[-1,:3]-[.4,0,.4]))<.055
assert .14<d[18,3]<.26 and abs(d[18,4])<.035
n.destroy_node()
rclpy.shutdown()
