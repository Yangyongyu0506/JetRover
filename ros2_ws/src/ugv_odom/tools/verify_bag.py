import sqlite3
from pathlib import Path
import sys
import numpy as np
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
from rclpy.serialization import deserialize_message

path = Path(sys.argv[1]).resolve()
db = sqlite3.connect(next(path.glob('*.db3')).as_uri()+'?mode=ro',uri=True)

def samples(topic, cls):
    rows = db.execute('select data from messages where topic_id=(select id from topics where name=?) order by timestamp', (topic,))
    for row in rows:
        yield deserialize_message(row[0],cls)

def stamp(msg):
    s=msg.header.stamp
    return s.sec*10**9+s.nanosec

scan_stamps = {stamp(m) for m in samples('/scan',LaserScan)}
print('Scans',len(scan_stamps))
for topic in ['/odom/raw','/odom/laser','/vins/odometry','/vins/imu_propagate']:
    data = list(samples(topic,Odometry))
    assert len(data)>1, topic
    t = np.array([stamp(m) for m in data])
    assert np.all(np.diff(t)>0), topic
    if topic=='/odom/laser':
        assert set(t).issubset(scan_stamps)
    def pose(m):
        p,q=m.pose.pose.position,m.pose.pose.orientation
        v,w=m.twist.twist.linear,m.twist.twist.angular
        return [p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,w.z]
    x = np.array([pose(m) for m in data])
    assert np.isfinite(x).all() and np.allclose(np.linalg.norm(x[:,3:7],axis=1),1,atol=.001)
    if topic.startswith('/vins/'):
        speed = np.linalg.norm([[m.twist.twist.linear.x, m.twist.twist.linear.y,
                                 m.twist.twist.linear.z] for m in data], axis=1)
        bad = np.flatnonzero(~np.isfinite(speed) | (speed > 2.0))
        if bad.size:
            i = bad[0]
            sys.exit(f'{topic} invalid speed {speed[i]:.2f} m/s at sample {i} '
                     f'({len(bad)}/{len(data)} outside rover limits)')
    print(topic,data[0].header.frame_id,data[0].child_frame_id,len(t),'Hz',round(1e9/np.mean(np.diff(t)),2),'max_gap_ms',round(np.max(np.diff(t))/1e6,2),'end-start_mm',np.round((x[-1,:3]-x[0,:3])*1000,2),'v_max',np.max(abs(x[:,7:]),axis=0).round(4))
for topic in ['/tf','/tf_static']:
    edges={(v.header.frame_id,v.child_frame_id) for m in samples(topic,TFMessage) for v in m.transforms}
    print(topic,sorted(edges))
    if topic=='/tf':
        assert ('odom','base_footprint') in edges and not any(p=='laser_odom' for p,c in edges)
    else:
        assert ('base_link','base_lidar_link') in edges and ('base_link','3d_camera_link') in edges
