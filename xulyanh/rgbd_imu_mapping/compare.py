"""Reproducible offline comparison; run inside the ROS image after sourcing ROS."""
import argparse
import concurrent.futures
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import numpy as np

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('--build',type=Path,default=Path('/tmp/rgbd-build'))
    p.add_argument('--resume',action='store_true',help='Reuse successfully completed stages; preserve partial databases')
    args=p.parse_args();out=args.output.resolve();src=Path(__file__).resolve().parent
    os.environ['OPENBLAS_NUM_THREADS']='1';os.environ['OMP_NUM_THREADS']='2'
    os.environ['ROS_DOMAIN_ID']='87'
    def run(cmd,log):
        print('START',log,flush=True)
        with (out/log).open('w') as f:subprocess.run(list(map(str,cmd)),stdout=f,stderr=subprocess.STDOUT,check=True)
        print('DONE',log,flush=True)
    assert (out/'calibration.json').exists(),'Preparation has not finished'
    run(['cmake','-S',src,'-B',args.build,'-DCMAKE_BUILD_TYPE=Release'],'cmake.log')
    run(['cmake','--build',args.build,'-j2'],'build.log')
    g=np.loadtxt(out/'gyro.csv',delimiter=',',skiprows=1)
    first=g[g[:,0]<g[0,0]+3]
    assert json.loads((out/'gravity.json').read_text())['imu_stable']
    bias=float(np.median(first[:,3]));w=g[:,3]-bias
    integ=np.r_[0,np.cumsum(np.diff(g[:,0])*(w[1:]+w[:-1])*.5)]
    np.savetxt(out/'gyro_integral.csv',np.c_[g[:,0],integ],delimiter=',',header='stamp,yaw_integral',comments='')
    (out/'gyro_prior.json').write_text(json.dumps({'bias_rad_s':bias,'integration':'trapezoid, recorded timestamps; no prior over gaps >=0.5s','role':'relative yaw guess inside visual registration; not tightly coupled inertial optimization'},indent=2))
    exe=args.build/'offline'
    def finished_vo(mode):
        log=out/(mode+'.log');trajectory=out/(mode+'.csv')
        return args.resume and trajectory.exists() and log.exists() and ('completed '+mode+' '+str(json.loads((out/'calibration.json').read_text())['frames'])) in log.read_text()
    with concurrent.futures.ThreadPoolExecutor(2) as pool:
        jobs=[pool.submit(run,[exe,mode,out],mode+'.log') for mode in ['vo','vo_gyro'] if not finished_vo(mode)]
        for job in jobs:job.result()
    if not (args.resume and (out/'ekf_summary.json').exists()):
        run([sys.executable,src/'fuse.py',out],'fusion_gyro.log')
    if not (args.resume and (out/'ekf_accel_summary.json').exists()):
        run([sys.executable,src/'fuse.py',out,'--accel'],'fusion_accel.log')
    variants={'vo_only':'vo','ekf_gyro':'ekf','ekf_accel':'ekf_accel','gyro_in_vo':'vo_gyro'}
    arrays={name:np.genfromtxt(out/(csv+'.csv'),delimiter=',',names=True) for name,csv in variants.items()}
    expected=json.loads((out/'calibration.json').read_text())['frames']
    reference=arrays['vo_only']['stamp']
    for name,a in arrays.items():
        assert len(a)==expected and np.allclose(a['stamp'],reference,rtol=0,atol=1e-6),name+' timestamp/frame mismatch'
        assert all(np.isfinite(a[f]).all() for f in ['x','y','yaw','vx','vy','wz']),name+' non-finite trajectory'
    common=np.logical_and.reduce([a['valid']==1 for a in arrays.values()])
    for name,a in arrays.items():
        a['valid']=common.astype(int)
        np.savetxt(out/(name+'_map.csv'),np.column_stack([a[f] for f in a.dtype.names]),delimiter=',',header=','.join(a.dtype.names),comments='',fmt='%.16g')
    (out/'comparison_protocol.json').write_text(json.dumps({'variants':dict(variants),'common_valid_frames':int(common.sum()),'total_frames':len(common),'map_frame_rule':'id % 3 == 1, common valid mask','controlled_map_profile':'default','extra_profiles':['tuned visual loops on gyro-in-VO, spatial search, 3 path neighbors','visual+depth ICP, temporal search, 5 path neighbors','same spatial visual-loop tuning on gyro EKF'],'planar_motion':True,'ground_truth':False},indent=2))
    variants['gyro_in_vo_tuned']='vo_gyro'
    variants['gyro_in_vo_depth_refined']='vo_gyro'
    variants['ekf_gyro_tuned']='ekf'
    for name in variants:
        d=out/name;d.mkdir(exist_ok=True)
        base_variant='ekf_gyro' if name=='ekf_gyro_tuned' else ('gyro_in_vo' if name not in arrays else name)
        trajectory=out/(base_variant+'_map.csv')
        complete=args.resume and (d/'mapping.log').exists() and 'completed map ' in (d/'mapping.log').read_text()
        if not complete:
            if (d/'rtabmap.db').exists():
                if not args.resume:raise FileExistsError(d/'rtabmap.db')
                from datetime import datetime
                archive=d/('interrupted_'+datetime.now().strftime('%Y%m%dT%H%M%S'));archive.mkdir()
                for file in d.glob('rtabmap.db*'):shutil.move(str(file),archive/file.name)
            profile='depth_refined' if name.endswith('_depth_refined') else ('tuned' if name.endswith('_tuned') else 'default')
            run([exe,'map',out,trajectory,d/'rtabmap.db',profile],name+'/mapping.log')
        exported=args.resume and all((d/f).exists() and (d/f).stat().st_size>0 for f in ['ban_do_cloud.ply','ban_do_poses.txt','ban_do.pgm','ban_do.yaml'])
        if not exported:
            run(['rtabmap-export','--cloud','--poses','--map','--opt','2','--voxel','.025','--decimation','4','--min_range','.25','--max_range','4','--output','ban_do','--output_dir',d,d/'rtabmap.db'],name+'/export.log')
    shutil.copytree(src,out/'source',dirs_exist_ok=True,ignore=shutil.ignore_patterns('__pycache__'))
    run([sys.executable,src/'quality.py',out],'quality.log')
    (out/'COMPLETE').write_text('All reconstruction and quality checks finished. See bao_cao.html\n')
    print('COMPLETE',out,flush=True)

if __name__=='__main__':main()
