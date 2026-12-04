"""Prepare paired RGB-D at 15 Hz using recorded calibration and depth registration."""
import bisect
import json
import sqlite3
import struct
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_msgs.msg import TFMessage

bag, out = map(Path, sys.argv[1:3])
db = sqlite3.connect('file:' + str(bag) + '?mode=ro', uri=True)
topics = {n: i for i, n in db.execute('select id,name from topics')}
def messages(topic, kind):
    for (b,) in db.execute('select data from messages where topic_id=? order by timestamp', (topics[topic],)):
        yield deserialize_message(b, kind)
def first(topic, kind): return next(messages(topic, kind))
def stamp(m): return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
def mat(t):
    q = t.rotation
    a = np.eye(4)
    a[:3,:3] = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    a[:3,3] = [t.translation.x,t.translation.y,t.translation.z]
    return a
tf = first('/tf_static', TFMessage)
transforms = {m.child_frame_id: (m.header.frame_id,mat(m.transform)) for m in tf.transforms}
def to_link(frame):
    a=np.eye(4)
    while frame != 'camera_link':
        frame, b = transforms[frame]
        a=b@a
    return a
kd=first('/camera/camera/depth/camera_info',CameraInfo)
kc=first('/camera/camera/color/camera_info',CameraInfo)
assert not any(kd.d) and not any(kc.d), 'This adapter requires rectified/pinhole images'
Tlc=to_link(kc.header.frame_id)
Tcd=np.linalg.inv(Tlc)@to_link(kd.header.frame_id)
Kc=np.array(kc.k).reshape(3,3); Kd=np.array(kd.k).reshape(3,3)
def rows(topic):
    result=[]
    for i,b in db.execute('select id,substr(data,1,12) from messages where topic_id=? order by timestamp',(topics[topic],)):
        sec,ns=struct.unpack_from('<II',b,4); result.append((sec+ns*1e-9,i))
    return result
colors=rows('/camera/camera/color/image_raw'); depths=rows('/camera/camera/depth/image_rect_raw')
ct=[t for t,_ in colors]
def image(i):
    return deserialize_message(db.execute('select data from messages where id=?',(i,)).fetchone()[0],Image)
pairs=[]; delta=[]
with (out/'frames.bin').open('wb') as f:
    for n,(t,idx) in enumerate(depths):
        j=bisect.bisect_left(ct,t)
        j=min(range(max(0,j-1),min(len(ct),j+1)),key=lambda k:abs(ct[k]-t))
        dt=abs(ct[j]-t)
        if dt>.025: continue
        d=image(idx); c=image(colors[j][1]); assert d.encoding=='16UC1' and c.encoding=='rgb8'
        z=np.frombuffer(d.data,dtype='<u2').reshape(d.height,d.width).copy()
        z[(z<220)|(z>4800)]=0
        aligned=cv2.rgbd.registerDepth(Kd,Kc,None,Tcd,z,(kc.width,kc.height),depthDilation=True)
        # Both are assigned depth acquisition time after nearest-neighbor pairing.
        f.write(struct.pack('<d',t)); f.write(aligned.tobytes()); f.write(bytes(c.data))
        pairs.append(t); delta.append(dt)
        if len(pairs)%100==0: print('prepared',len(pairs),flush=True)
imu=[]
for m in messages('/camera/imu/validated',Imu):
    a=m.angular_velocity
    # Rotate full angular velocity using the recorded optical->link transform.
    r=to_link(m.header.frame_id)[:3,:3]
    w=r@np.array([a.x,a.y,a.z])
    cov=r@np.array(m.angular_velocity_covariance).reshape(3,3)@r.T
    imu.append([stamp(m),*w,cov[2,2]])
np.savetxt(out/'gyro.csv',imu,delimiter=',',header='stamp,wx,wy,wz,var_wz',comments='')
cal={'width':kc.width,'height':kc.height,'K':list(kc.k),'T_link_color':Tlc.tolist(),
     'frames':len(pairs),'rgb_depth_max_delta_s':max(delta),'rgb_depth_mean_delta_s':float(np.mean(delta)),
     'frame_stride':1,'depth_registration':'OpenCV rgbd.registerDepth, depthDilation=True',
     'depth_min_m':.22,'depth_max_m':4.8,'body_frame':'camera_link',
     'gyro_bias_correction_in_preparation':False,'ground_truth_available':False}
(out/'calibration.json').write_text(json.dumps(cal,indent=2))
np.savetxt(out/'camera.txt',np.r_[Kc[0,0],Kc[1,1],Kc[0,2],Kc[1,2],Tlc[:3,:].ravel()][None,:])
print(json.dumps(cal),flush=True)
