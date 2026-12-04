"""Cache a cross-view reconstruction for a completed graph without changing it."""
import hashlib
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from quality import estimate_floor, write_ply
from refine_cloud import camera_poses, fuse, reject_free_space

def cache_key(root,directory):
    return {'version':1,'poses_sha256':hashlib.sha256((directory/'ban_do_poses.txt').read_bytes()).hexdigest(),
            'calibration_sha256':hashlib.sha256((root/'calibration.json').read_bytes()).hexdigest()}

def main():
    cv2.setNumThreads(2);root=Path(sys.argv[1]);directory=root/sys.argv[2]
    cal=json.loads((root/'calibration.json').read_text());K=np.array(cal['K']).reshape(3,3);T=np.array(cal['T_link_color']);h,w=cal['height'],cal['width']
    frames=np.memmap(root/'frames.bin',dtype=[('stamp','<f8'),('depth','<u2',(h,w)),('rgb','u1',(h,w,3))],mode='r')
    rows=np.atleast_2d(np.loadtxt(directory/'ban_do_poses.txt'));rows=rows[rows[:,-1]>0];rows=rows[np.argsort(rows[:,0])]
    indices=np.searchsorted(frames['stamp'],rows[:,0]-1e-5)
    assert np.allclose(frames['stamp'][indices],rows[:,0],atol=1e-5,rtol=0)
    ps=camera_poses(rows,T);print('Cross-view fusion',len(rows),'keyframes',flush=True)
    refined=fuse(frames,indices,K,ps);before=len(refined);print('Free-space verification',before,'points',flush=True)
    keep=reject_free_space(refined[:,:3].astype('f4'),frames,indices,ps,K);refined=refined[keep]
    floor=estimate_floor(frames,K,T)
    if floor['confident']:refined=refined[refined[:,2]>=floor['level_m']-.08]
    write_ply(directory/'ban_do_3d_multiview.ply',refined[:,:3],refined[:,3:].round())
    (directory/'multiview.json').write_text(json.dumps({'cache_key':cache_key(root,directory),'points_before_visibility_check':before,'points':len(refined),'floor_estimate':floor},indent=2))
    print('Completed',len(refined),'points',flush=True)

if __name__=='__main__':main()
