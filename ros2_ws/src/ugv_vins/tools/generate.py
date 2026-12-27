import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
cal=Path(__file__).resolve().parents[2] / 'ugv_oak/config/1944301041C9067E00'
dst=Path('generated')
dst.mkdir(exist_ok=True)
stereo=json.loads((cal/'rectified.json').read_text())
base=json.loads((cal/'oak_ld06.json').read_text())
imu=json.loads(Path('imu_fit.json').read_text())
def T(R,t):
    m=np.eye(4)
    m[:3,:3]=R
    m[:3,3]=t
    return m
def transform(name):
    a=stereo[name]
    return T(a['R'],a['T_m'])
def matrix(i,m):
    return f"""body_T_cam{i}: !!opencv-matrix
   rows: 4
   cols: 4
   dt: d
   data: [{', '.join('%.12f'%x for x in m.flatten())}]
"""
rgb_left=transform('rect_left_to_rgb')
left_right=np.linalg.inv(transform('rect_left_to_right'))
base_rgb=T(Rotation.from_euler('xyz',base['rpy_rad']).as_matrix(),base['base_link_to_oak_xyz_m'])@T([[0,0,1],[-1,0,0],[0,-1,0]],[0,0,0])
imu_left=T(imu['R_imu_left'],[0,0,0])
imu_left[:3,3]=imu_left[:3,:3] @ rgb_left[:3,:3].T @ rgb_left[:3,3]
if Path('lever.json').exists():
    imu_left[:3,3]=json.loads(Path('lever.json').read_text())['t_imu_left']
for side in ('left','right'):
    (dst/(side+'.yaml')).write_text(f"""%YAML:1.0
---
model_type: PINHOLE
camera_name: oak_{side}_rect
image_width: 640
image_height: 400
distortion_parameters:
   k1: 0.0
   k2: 0.0
   p1: 0.0
   p2: 0.0
projection_parameters:
   fx: 452.76190185546875
   fy: 452.7458190917969
   cx: 321.294921875
   cy: 200.24478149414062
""")
for mode,M in [('vio',imu_left),('stereo',base_rgb@rgb_left)]:
    vio=mode=='vio'
    (dst/(mode+'.yaml')).write_text(f"""%YAML:1.0
imu: {int(vio)}
num_of_cam: 2
imu_topic: "/oak/imu/data"
image0_topic: "/oak/left/image_rect"
image1_topic: "/oak/right/image_rect"
output_path: "@OUTPUT@"
cam0_calib: "left.yaml"
cam1_calib: "right.yaml"
image_width: 640
image_height: 400
use_gpu: 0
use_gpu_acc_flow: 0
use_gpu_ceres: 0
estimate_extrinsic: 0
{matrix(0,M)}{matrix(1,M@left_right)}
multiple_thread: 1
max_cnt: {160 if vio else 120}
min_dist: {14 if vio else 20}
freq: 12
F_threshold: 1.0
show_track: 0
flow_back: 1
max_solver_time: 0.04
max_num_iterations: 8
keyframe_parallax: 10.0
acc_n: 0.10
gyr_n: 0.006
acc_w: 0.001
gyr_w: 0.0001
g_norm: 9.81
estimate_td: 0
td: {imu['td'] if vio else 0.:.9f}
load_previous_pose_graph: 0
save_image: 0
""")
    print(mode,M)
