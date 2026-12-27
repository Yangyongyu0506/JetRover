from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import sys
for path in sys.argv[1:]:
    a=np.loadtxt(path,delimiter=',',usecols=range(11))
    assert np.isfinite(a).all() and np.all(np.diff(a[:,0])>0)
    x=a[:,1:4]
    dt=np.diff(a[:,0])
    q=Rotation.from_quat(a[:,[5,6,7,4]])
    print(path,len(x),'duration',round(np.ptp(a[:,0]),3),'rate',round(1/dt.mean(),3),'gap ms',round(1000*dt.max(),2),'jumps > 100ms',sum(dt>.1))
    print('end - start',np.round(x[-1]-x[0],4),'max step m',round(np.linalg.norm(np.diff(x,axis=0),axis=1).max(),4),'rotation max deg',round(np.rad2deg((q[0].inv()*q).magnitude()).max(),3))
    print('final 10s displacement mm',round(1e3*np.linalg.norm(x[-1]-x[np.searchsorted(a[:,0],a[-1,0]-10)]),2))
