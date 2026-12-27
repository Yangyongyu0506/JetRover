import sqlite3, cv2, numpy as np, json, pathlib
from scipy.spatial.transform import Rotation as Rot
from scipy.integrate import cumulative_trapezoid
from scipy.optimize import minimize_scalar
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, Image
cv2.setNumThreads(2)
db=sqlite3.connect('file:imu_motion/imu_motion_0.db3?mode=ro',uri=True)
def read(topic,cls):
    tid=db.execute("select id from topics where name=?",('/oak/'+topic,)).fetchone()[0]
    for (data,) in db.execute('select data from messages where topic_id=? order by timestamp',(tid,)):
        m=deserialize_message(data,cls)
        yield m.header.stamp.sec+1e-9*m.header.stamp.nanosec,m
def xyz(v):return [v.x,v.y,v.z]
a=np.array([[t,*xyz(m.angular_velocity),*xyz(m.linear_acceleration)] for t,m in read('imu/data',Imu)])
t0=a[0,0]
t=a[:,0]-t0
bias=np.median(a[:,1:4],axis=0)
w=a[:,1:4]-bias
mag=np.linalg.norm(w,axis=1)
active=t[mag>.15]
print(t0,t[-1],bias,active.min(),active.max(),len(active),np.percentile(mag,[50,90,99,100]), 'acc', np.median(a[:,4:],axis=0),'dt',np.percentile(np.diff(t),[0,50,100]))
print('motion by second', np.round([mag[t.astype(int)==k].max() for k in range(int(t[-1]))],1))

bias=a[t<20,1:4].mean(0)
w=a[:,1:4]-bias
K=np.array([[452.761901855,0,321.294921875],[0,452.745819092,200.244781494],[0,0,1.]])
cal=json.load(open(pathlib.Path(__file__).resolve().parents[2] / 'ugv_oak/config/1944301041C9067E00/rectified.json'))['rect_left_to_right']
P=K@np.eye(3,4)
Q=K@np.column_stack([cal['R'],cal['T_m']])
def img(m):return np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width]
def flow(x,y,p):
    q,s,e=cv2.calcOpticalFlowPyrLK(x,y,p,None,winSize=(21,21),maxLevel=3)
    return q.reshape(-1,2),s.ravel().astype(bool)&(e.ravel()<26)
def motion(l,r,n):
    p=cv2.goodFeaturesToTrack(l,300,.01,10)
    if p is None or len(p)<20:return
    b,g=flow(l,r,p)
    c,h=flow(l,n,p)
    p=p.reshape(-1,2)
    good=g&h&(abs(p[:,1]-b[:,1])<1.3)&(p[:,0]-b[:,0]>3)
    if sum(good)<20:return
    x=cv2.triangulatePoints(P,Q,p[good].T,b[good].T)
    x=(x[:3]/x[3:]).T.copy()
    ok,rv,tv,ind=cv2.solvePnPRansac(x,c[good],K,None,iterationsCount=80,reprojectionError=1.4,confidence=.995)
    if ok and len(ind)>=18:
        rv,tv=cv2.solvePnPRefineLM(x[ind[:,0]],c[good][ind[:,0]],K,None,rv,tv)
        return [*(-rv.ravel()),*tv.ravel(),len(ind)]
out=[]
if not pathlib.Path('motion.npy').exists():
    prev=None
    for (tl,l),(tr,r) in zip(read('left/image_rect',Image),read('right/image_rect',Image)):
        tl-=t0
        if tl<23: continue
        if tl>62:break
        if abs(tr-t0-tl)>.002:continue
        if prev:
            m=motion(prev[1],prev[2],img(l))
            if m:out.append([prev[0],tl,*m])
        prev=(tl,img(l),img(r))
    np.save('motion.npy',out)
b=np.load('motion.npy')
print('pairs',b.shape,'median points',np.median(b[:,-1]))
integral=cumulative_trapezoid(w,t,axis=0,initial=0)
def I(times):return np.array([np.interp(times,t,v) for v in integral.T]).T
dt=b[:,1:2]-b[:,:1]
v=b[:,2:5]/dt
sel=(np.linalg.norm(v,axis=1)>.12)&(dt[:,0]<.05)
def estimate(mask):
    def f(d,details=False):
        u=(I(b[:,1]+d)-I(b[:,0]+d))/dt
        valid=mask.copy()
        for limit in [.15,.08,.05]:
            R,_=Rot.align_vectors(u[valid],v[valid])
            e=np.linalg.norm(u-R.apply(v),axis=1)
            valid=mask&(e<limit)
        if details:return R,e,valid
        return np.mean(np.minimum(e[mask],.055)**2)
    td=minimize_scalar(f,bounds=(-.06,.06),method='bounded').x
    R,e,valid=f(td,True)
    print('samples',sum(valid),sum(mask),'excitation',np.linalg.svd(v[valid],compute_uv=False),'td',td,'residual rad/s',np.percentile(e[mask],[50,90,95]),'R',R.as_matrix())
    return dict(R_imu_left=R.as_matrix().tolist(),td=td,valid=int(sum(valid)),median_rad_s=float(np.median(e[mask])),gyro_bias=bias.tolist())
result=estimate(sel)
for i in range(2):estimate(sel&(np.arange(len(sel))%2==i))
json.dump(result,open('imu_fit.json','w'),indent=2)
