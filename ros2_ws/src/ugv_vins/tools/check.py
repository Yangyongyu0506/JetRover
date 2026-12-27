import time
import rclpy
import numpy as np
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
node=rclpy.create_node('vins_check')
samples={}
def observe(topic, cls):
    samples[topic]=[]
    def cb(msg):
        stamp=msg.header.stamp
        row=[stamp.sec+stamp.nanosec*1e-9]
        if cls==Odometry:
            p=msg.pose.pose.position
            q=msg.pose.pose.orientation
            row.extend([p.x,p.y,p.z,q.x,q.y,q.z,q.w])
            if not samples[topic]:print(topic,msg.header.frame_id,msg.child_frame_id)
        samples[topic].append(row)
    node.create_subscription(cls,topic,cb,qos_profile_sensor_data)
for name,cls in [('/oak/imu/data',Imu),('/oak/left/image_rect',Image),('/oak/right/image_rect',Image),('/vins/odometry',Odometry),('/vins/imu_propagate',Odometry)]:observe(name,cls)
end=time.monotonic()+10
while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
node.destroy_node()
rclpy.shutdown()
for topic,data in samples.items():
    d=np.array(data)
    assert len(d)>3, topic
    dt=np.diff(d[:,0])
    print(topic,len(d),'Hz',round(1/dt.mean(),2),'max gap ms',round(1000*max(dt),2))
    assert dt.min()>0 and np.isfinite(d).all()
    if d.shape[1]>1:
        print('displacement mm',np.round(np.linalg.norm(d[-1,1:4]-d[0,1:4])*1e3,2),'max quaternion norm error',np.max(abs(np.linalg.norm(d[:,4:],axis=1)-1)))
