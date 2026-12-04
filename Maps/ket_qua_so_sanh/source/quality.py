"""Compare held-out depth reprojections, audit loop links, and export local viewers."""
import base64
import csv
import html
import json
import math
from pathlib import Path
import shutil
import sqlite3
import sys
import cv2
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation, Slerp
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
from PIL import Image
from refine_cloud import camera_poses, fuse, reject_free_space, transform, check_pairs

LABELS={'vo_only':'VO RGB-D','ekf_gyro':'VO + EKF + gyro','ekf_accel':'VO + EKF + gyro + gia tốc','gyro_in_vo':'Gyro dự đoán ngay trong VO','gyro_in_vo_tuned':'Gyro trong VO + loop tinh chỉnh','gyro_in_vo_depth_refined':'Gyro trong VO + loop ảnh/depth + ICP','ekf_gyro_tuned':'EKF + gyro + loop tinh chỉnh'}

def read_ply(path,with_normals=False):
    types={'float':'<f4','double':'<f8','uchar':'u1','uint8':'u1','int':'<i4','uint':'<u4'}
    with path.open('rb') as f:
        fields=[];vertex=False
        while True:
            line=f.readline().decode().strip()
            if line.startswith('element vertex'):n=int(line.split()[-1]);vertex=True
            elif line.startswith('element '):vertex=False
            elif vertex and line.startswith('property '):
                _,t,name=line.split();fields.append((name,types[t]))
            elif line=='end_header':break
        d=np.fromfile(f,dtype=fields,count=n)
    result=(np.c_[d['x'],d['y'],d['z']],np.c_[d['red'],d['green'],d['blue']])
    if with_normals:return (*result,np.c_[d['nx'],d['ny'],d['nz']])
    return result

def write_ply(path,xyz,rgb):
    a=np.empty(len(xyz),dtype=[('xyz','<f4',(3,)),('rgb','u1',(3,))]);a['xyz']=xyz;a['rgb']=np.clip(rgb,0,255)
    with path.open('wb') as f:
        f.write(('ply\nformat binary_little_endian 1.0\nelement vertex '+str(len(a))+'\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode());a.tofile(f)

def viewer(path,xyz,rgb,title):
    idx=np.arange(0,len(xyz),max(1,math.ceil(len(xyz)/450000)))
    data=np.c_[xyz[idx],rgb[idx]/255].astype('<f4')
    content='''<!doctype html><meta charset="utf-8"><title>__TITLE__</title>
<style>body{margin:0;background:#101725;color:#eef;font:15px system-ui}header{position:absolute;padding:15px;background:#101725cc;border-radius:8px}button,a{margin-right:10px;color:#ace}button{background:#24354f;padding:7px;border:1px solid #456;border-radius:4px}canvas{width:100vw;height:100vh;display:block}small{display:block;margin:8px 0}</style>
<canvas id="c"></canvas><header><b>__TITLE__</b><small>Kéo: xoay · Con lăn: phóng to · Shift + kéo: dịch · Đơn vị: mét</small><button id="reset">Phối cảnh</button><button id="top">Nhìn từ trên</button><a href="ban_do_3d.ply">Tải PLY đầy đủ</a><a href="../bao_cao.html">Báo cáo</a><small id="status"></small></header>
<script>
const bytes=Uint8Array.from(atob('__DATA__'),c=>c.charCodeAt(0));const pts=new Float32Array(bytes.buffer);
const canvas=document.getElementById('c'),gl=canvas.getContext('webgl');if(!gl)throw Error('Trình duyệt cần WebGL');
function shader(type,src){let s=gl.createShader(type);gl.shaderSource(s,src);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
let program=gl.createProgram();gl.attachShader(program,shader(gl.VERTEX_SHADER,'attribute vec3 p;attribute vec3 color;uniform vec3 eye,right,up,forward;uniform vec2 scale;varying vec3 col;void main(){vec3 d=p-eye;float z=dot(d,forward);gl_Position=vec4(dot(d,right)*scale.x,dot(d,up)*scale.y,1.0002*z-.020002,z);gl_PointSize=2.0;col=color;}'));gl.attachShader(program,shader(gl.FRAGMENT_SHADER,'precision mediump float;varying vec3 col;void main(){gl_FragColor=vec4(col,1.);}'));gl.linkProgram(program);gl.useProgram(program);
let buf=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,buf);gl.bufferData(gl.ARRAY_BUFFER,pts,gl.STATIC_DRAW);for(let [n,o] of [['p',0],['color',12]]){let a=gl.getAttribLocation(program,n);gl.enableVertexAttribArray(a);gl.vertexAttribPointer(a,3,gl.FLOAT,false,24,o)}
let lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];for(let i=0;i<pts.length;i+=6)for(let k=0;k<3;k++){lo[k]=Math.min(lo[k],pts[i+k]);hi[k]=Math.max(hi[k],pts[i+k])}let center=lo.map((v,k)=>(v+hi[k])/2),original=center.slice(),span=Math.hypot(...hi.map((v,k)=>v-lo[k])),radius=span*1.1,az=-1,el=.65;
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];const norm=a=>{let n=Math.hypot(...a);return a.map(v=>v/n)};let right=[1,0,0],up=[0,0,1];
function draw(){canvas.width=innerWidth*devicePixelRatio;canvas.height=innerHeight*devicePixelRatio;gl.viewport(0,0,canvas.width,canvas.height);let dir=[Math.cos(el)*Math.cos(az),Math.cos(el)*Math.sin(az),Math.sin(el)],eye=center.map((v,k)=>v+radius*dir[k]),f=dir.map(v=>-v);right=norm(cross(f,[0,0,1]));up=cross(right,f);for(let [n,a] of [['eye',eye],['right',right],['up',up],['forward',f]])gl.uniform3fv(gl.getUniformLocation(program,n),a);gl.uniform2f(gl.getUniformLocation(program,'scale'),1.8*canvas.height/canvas.width,1.8);gl.clearColor(.055,.08,.12,1);gl.enable(gl.DEPTH_TEST);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.drawArrays(gl.POINTS,0,pts.length/6)}
let dragging=false,lx=0,ly=0;canvas.onpointerdown=e=>{dragging=true;lx=e.clientX;ly=e.clientY;canvas.setPointerCapture(e.pointerId)};canvas.onpointerup=()=>dragging=false;canvas.onpointermove=e=>{if(!dragging)return;let dx=e.clientX-lx,dy=e.clientY-ly;lx=e.clientX;ly=e.clientY;if(e.shiftKey)center=center.map((v,k)=>v+radius*.0015*(-dx*right[k]+dy*up[k]));else{az-=dx*.006;el=Math.max(-1.55,Math.min(1.55,el+dy*.006))}draw()};canvas.onwheel=e=>{e.preventDefault();radius=Math.max(.1,Math.min(span*20,radius*Math.exp(e.deltaY*.001)));draw()};document.getElementById('reset').onclick=()=>{center=original.slice();radius=span*1.1;az=-1;el=.65;draw()};document.getElementById('top').onclick=()=>{el=1.55;draw()};window.onresize=draw;document.getElementById('status').textContent=(pts.length/6).toLocaleString()+' điểm hiển thị / __COUNT__ điểm trong PLY';draw();
</script>'''
    path.write_text(content.replace('__TITLE__',html.escape(title)).replace('__DATA__',base64.b64encode(data.tobytes()).decode()).replace('__COUNT__',str(len(xyz))))

def pose_interpolator(rows):
    times=rows[:,0];rot=Rotation.from_quat(rows[:,4:8]);slerp=Slerp(times,rot)
    def at(t):
        k=np.searchsorted(times,t);k=np.clip(k,1,len(times)-1)
        if t<times[0] or t>times[-1] or times[k]-times[k-1]>1.5:return None
        m=np.eye(4);m[:3,:3]=slerp([t]).as_matrix()[0]
        m[:3,3]=[np.interp(t,times,rows[:,j]) for j in range(1,4)];return m
    return at

def estimate_floor(frames,K,T):
    """Estimate a repeatedly observed horizontal plane; never assume a mount height."""
    h,w=frames.dtype['depth'].shape;y,x=np.mgrid[0:h:8,0:w:8];batches=[]
    for i in range(0,len(frames),60):
        z=frames[i]['depth'][::8,::8]*.001
        a=np.stack(((x-K[0,2])*z/K[0,0],(y-K[1,2])*z/K[1,1],z),-1)@T[:3,:3].T+T[:3,3]
        normal=np.cross(a[1:-1,2:]-a[1:-1,:-2],a[2:,1:-1]-a[:-2,1:-1]);mag=np.linalg.norm(normal,axis=2);height=a[1:-1,1:-1,2]
        ok=(z[1:-1,1:-1]>.25)&(z[1:-1,1:-1]<4)&(mag>1e-6)&(abs(normal[:,:,2])>.985*mag)&(height<-.03)&(height>-.6)
        batches.append(height[ok])
    v=np.concatenate(batches)
    if len(v)<1000:return {'confident':False,'candidates':len(v)}
    counts,edges=np.histogram(v,np.arange(-.6,-.025,.005));k=counts.argmax();peak=(edges[k]+edges[k+1])*.5;near=abs(v-peak)<.02
    level=float(np.median(v[near]));mad=float(np.median(abs(v[near]-level)));support=int(sum((abs(b-level)<.02).sum()>20 for b in batches))
    return {'confident':bool(near.mean()>.5 and mad<.008 and support>=20),'level_m':level,'mad_m':mad,
      'candidate_points':len(v),'dominant_fraction':float(near.mean()),'supporting_sampled_frames':support,
      'rejection_margin_m':.08,'assumption':'Flat floor and approximately fixed camera tilt, checked across the recording; height estimated from depth normals, not supplied.'}

def render_depth(xyz,pose,K,h,w,normals=None):
    p=(xyz-pose[:3,3])@pose[:3,:3];z=p[:,2]
    ok=(z>.25)&(z<4.);p=p[ok];z=z[ok]
    u=np.rint((K[0,0]*p[:,0]/z+K[0,2])/4).astype(int)
    v=np.rint((K[1,1]*p[:,1]/z+K[1,2])/4).astype(int)
    hh,ww=h//4,w//4;inside=(u>=0)&(u<ww)&(v>=0)&(v<hh)
    depth=np.full(hh*ww,np.inf,dtype='f4')
    if normals is None:
        np.minimum.at(depth,v[inside]*ww+u[inside],z[inside]);return depth.reshape(hh,ww)
    n=normals[ok]@pose[:3,:3]
    use=(u>=-1)&(u<ww+1)&(v>=-1)&(v<hh+1)
    p,z,u,v,n=p[use],z[use],u[use],v[use],n[use]
    reliable=np.isfinite(n).all(1)&(np.linalg.norm(n,axis=1)>.5)
    fallback=(~reliable)&(u>=0)&(u<ww)&(v>=0)&(v<hh)
    np.minimum.at(depth,v[fallback]*ww+u[fallback],z[fallback])
    p,z,u,v,n=p[reliable],z[reliable],u[reliable],v[reliable],n[reliable]
    numerator=np.sum(n*p,axis=1)
    # Intersect neighboring pixel rays with a small oriented surface patch.
    # Copying minimum z across pixels would bias grazing floor depths badly.
    for dy in [-1,0,1]:
        for dx in [-1,0,1]:
            uu,vv=u+dx,v+dy;rx=(uu*4-K[0,2])/K[0,0];ry=(vv*4-K[1,2])/K[1,1]
            denominator=n[:,0]*rx+n[:,1]*ry+n[:,2]
            zz=np.divide(numerator,denominator,out=np.full_like(numerator,np.inf),where=abs(denominator)>1e-5)
            distance=(zz*rx-p[:,0])**2+(zz*ry-p[:,1])**2+(zz-p[:,2])**2
            good=(uu>=0)&(uu<ww)&(vv>=0)&(vv<hh)&(zz>.25)&(zz<4)&(distance<(.045+.001*z*z)**2)
            np.minimum.at(depth,vv[good]*ww+uu[good],zz[good])
    return depth.reshape(hh,ww)

def reprojection(xyz,at,frames,ids,K,T,floor=None,normals=None):
    metrics=[]
    for i in ids:
        pose=at(float(frames[i]['stamp']))
        if pose is None:continue
        predicted=render_depth(xyz,pose@T,K,*frames.dtype['depth'].shape,normals)
        actual=frames[i]['depth'][::4,::4]*.001
        valid=(actual>.25)&(actual<4);floor_bad=np.zeros_like(valid)
        if floor is not None:
            y,x=np.mgrid[0:actual.shape[0],0:actual.shape[1]];body_z=actual*((x*4-K[0,2])/K[0,0]*T[2,0]+(y*4-K[1,2])/K[1,1]*T[2,1]+T[2,2])+T[2,3]
            floor_bad=valid&(body_z<floor-.08)
        floor_rejected=float(floor_bad.sum()/max(1,valid.sum()));valid&=~floor_bad;covered=valid&np.isfinite(predicted)
        if valid.sum()<100:continue
        error=np.abs(actual[covered]-predicted[covered]);penalty=np.full(valid.sum(),.15)
        penalty[np.isfinite(predicted[valid])]=np.minimum(error,.15)
        metrics.append({'frame':int(i),'stamp':float(frames[i]['stamp']),'t_s':float(frames[i]['stamp']-frames[0]['stamp']),
          'coverage':float(covered.sum()/valid.sum()),'missing_depth':float(1-valid.mean()),
          'below_floor_depth_rejected_ratio':floor_rejected,
          'median_m':float(np.median(error)) if len(error) else .15,
          'p90_m':float(np.percentile(error,90)) if len(error) else .15,
          'capped_rmse_m':float(np.sqrt(np.mean(penalty**2))),
          'mismatch_ratio':float(np.mean(error>.10)) if len(error) else 1.})
    return metrics

def aggregate(metrics):
    if not metrics:raise ValueError('No usable held-out evaluation frames')
    return {k:float(np.mean([m[k] for m in metrics])) for k in ['coverage','missing_depth','below_floor_depth_rejected_ratio','median_m','p90_m','capped_rmse_m','mismatch_ratio']}|{'frames':len(metrics)}

def loop_audit(path,frames,K,T,poses,floor=None):
    c=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True);active={int(r[-1]):r for r in poses};seen=set();results=[]
    yy,xx=np.mgrid[4:476:8,4:636:8]
    def cloud(node):
        stamp=active[node][0];i=int(np.argmin(abs(frames['stamp']-stamp)));d=frames[i]['depth'];z=d[yy,xx].ravel()*.001
        ok=(z>.25)&(z<4)
        for dx,dy in [(2,0),(-2,0),(0,2),(0,-2)]:ok&=abs(d[yy+dy,xx+dx].ravel()*.001-z)<.05
        a=np.c_[(xx.ravel()-K[0,2])*z/K[0,0],(yy.ravel()-K[1,2])*z/K[1,1],z][ok]
        a=transform(a,T)
        return a[a[:,2]>=floor-.08] if floor is not None else a
    for a,b,kind,blob in c.execute('select from_id,to_id,type,transform from Link where type in (1,2,3)'):
        key=(min(a,b),max(a,b),kind)
        if key in seen or a not in active or b not in active:continue
        seen.add(key);m=np.eye(4);m[:3]=np.frombuffer(blob,dtype='<f4').reshape(3,4)
        aa,bb=cloud(a),cloud(b)
        if min(len(aa),len(bb))<100:continue
        ab=transform(bb,m);dist1=cKDTree(aa).query(ab)[0];dist2=cKDTree(ab).query(aa)[0]
        d=np.r_[dist1,dist2];overlap=float(np.mean(d<.10));rmse=float(np.sqrt(np.mean(np.minimum(d,.15)**2)))
        pa,pb=camera_poses(np.array([active[a],active[b]]),np.eye(4));error=np.linalg.inv(m)@np.linalg.inv(pa)@pb
        residual=float(np.linalg.norm(error[:3,3]));angle=float(np.degrees(Rotation.from_matrix(error[:3,:3]).magnitude()))
        results.append({'from':a,'to':b,'type':kind,'from_s':float(active[a][0]-frames[0]['stamp']),
          'to_s':float(active[b][0]-frames[0]['stamp']),'depth_overlap_10cm':overlap,'depth_capped_rmse_m':rmse,
          'optimized_residual_m':residual,'optimized_residual_deg':angle,
          'suspect':bool(overlap<.25 or rmse>.105 or residual>.15 or angle>5)})
    c.close();return results

def previews(d,xyz,rgb,title):
    s=np.arange(0,len(xyz),max(1,len(xyz)//90000));p=xyz[s];c=rgb[s]/255
    fig=plt.figure(figsize=(12,8));ax=fig.add_subplot(111,projection='3d');ax.scatter(*p.T,c=c,s=.5)
    ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title=title);ax.set_box_aspect(np.maximum(np.ptp(xyz,axis=0),.1));ax.view_init(38,-65)
    for axis in [ax.xaxis,ax.yaxis,ax.zaxis]:axis.set_major_locator(MaxNLocator(4))
    fig.tight_layout();fig.savefig(d/'ban_do_3d.png',dpi=150);plt.close(fig)
    pgm=d/'ban_do.pgm'
    if pgm.exists():Image.open(pgm).save(d/'ban_do_2d.png')

def main():
    cv2.setNumThreads(2);out=Path(sys.argv[1]);cal=json.loads((out/'calibration.json').read_text())
    K=np.array(cal['K']).reshape(3,3);T=np.array(cal['T_link_color']);h,w=cal['height'],cal['width']
    frames=np.memmap(out/'frames.bin',dtype=[('stamp','<f8'),('depth','<u2',(h,w)),('rgb','u1',(h,w,3))],mode='r')
    floor_report=estimate_floor(frames,K,T);floor=floor_report['level_m'] if floor_report['confident'] else None
    (out/'floor_estimate.json').write_text(json.dumps(floor_report,indent=2))
    protocol=json.loads((out/'comparison_protocol.json').read_text());names=[n for n in LABELS if (out/n/'ban_do_poses.txt').exists()]
    valid=np.genfromtxt(out/'vo_only_map.csv',delimiter=',',names=True)['valid']==1
    # Mapping uses zero-based i % 3 == 0. Evaluate a disjoint set of RGB-D frames.
    all_ids=np.array([i for i in range(1,len(frames)-1,45) if valid[i]],dtype=int)
    curves={};clouds={};cloud_normals={};pose_rows={};interpolators={}
    for name in names:
        d=out/name
        rows=np.atleast_2d(np.loadtxt(d/'ban_do_poses.txt'));rows=rows[rows[:,-1]>0];rows=rows[np.argsort(rows[:,0])]
        pose_rows[name]=rows;at=pose_interpolator(rows);interpolators[name]=at
    usable=np.array([i for i in all_ids if all(at(float(frames[i]['stamp'])) is not None for at in interpolators.values())],dtype=int)
    tune_ids=usable[::2];test_ids=usable[1::2]
    report={'protocol':protocol,'selection_frames':tune_ids.tolist(),'held_out_test_frames':test_ids.tolist(),
      'excluded_evaluation_frames_due_to_pose_gaps':sorted(set(all_ids.tolist())-set(usable.tolist())),'floor_estimate':floor_report,'variants':{}}
    for name in names:
        print('QUALITY',name,flush=True);d=out/name;rows=pose_rows[name];at=interpolators[name]
        xyz,rgb,normals=read_ply(d/'ban_do_cloud.ply',True);clouds[name]=(xyz,rgb)
        before_floor=len(xyz)
        if floor is not None:
            keep=xyz[:,2]>=floor-.08;xyz,rgb,normals=xyz[keep],rgb[keep],normals[keep];clouds[name]=(xyz,rgb)
        cloud_normals[name]=normals
        tune=reprojection(xyz,at,frames,tune_ids,K,T,floor,normals);test=reprojection(xyz,at,frames,test_ids,K,T,floor,normals)
        curves[name]=test;loops=loop_audit(d/'rtabmap.db',frames,K,T,rows,floor)
        (d/'loop_audit.json').write_text(json.dumps(loops,indent=2))
        with (d/'depth_quality.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=list(test[0]));writer.writeheader();writer.writerows(test)
        suspect=[l for l in loops if l['suspect']]
        report['variants'][name]={'label':LABELS[name],'points':len(xyz),'keyframes':len(rows),
           'selection_depth':aggregate(tune),'test_depth':aggregate(test),'loop_links':len(loops),
           'suspect_loops':len(suspect),'extent_m':np.ptp(xyz,axis=0).tolist(),'points_removed_below_floor':before_floor-len(xyz),
           'problem_segments':[m for m in test if m['capped_rmse_m']>.085 or m['coverage']<.65 or m['missing_depth']>.6]}
        (out/'quality_partial.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
        write_ply(d/'ban_do_3d.ply',xyz,rgb);viewer(d/'xem_3d.html',xyz,rgb,LABELS[name]);previews(d,xyz,rgb,LABELS[name])
    # Choose using only the selection subset; the other subset is reported unchanged.
    chosen=min(names,key=lambda n:report['variants'][n]['selection_depth']['capped_rmse_m'])
    print('VISUAL REVISIT CONSISTENCY',flush=True)
    inspect_ids=np.array([i for i in range(1,len(frames)-1,9) if valid[i] and all(at(float(frames[i]['stamp'])) is not None for at in interpolators.values())],dtype=int)
    inspect_poses={n:np.array([at(float(frames[i]['stamp']))@T for i in inspect_ids]) for n,at in interpolators.items()}
    visual=check_pairs(frames,inspect_ids,K,inspect_poses)
    report['shared_visual_consistency']=visual
    (out/'visual_consistency.json').write_text(json.dumps(visual,indent=2))
    report['chosen']=chosen;print('SELECTED',chosen,flush=True)
    final=out/'ban_do_tot_nhat';final.mkdir(exist_ok=True)
    rows=pose_rows[chosen];indices=np.searchsorted(frames['stamp'],rows[:,0]-1e-5)
    assert np.allclose(frames['stamp'][indices],rows[:,0],atol=1e-5,rtol=0)
    ps=camera_poses(rows,T)
    from refine_candidate import cache_key
    cache_dir=out/chosen;cache=cache_dir/'multiview.json'
    if cache.exists() and json.loads(cache.read_text())['cache_key']==cache_key(out,cache_dir):
        rx,rc=read_ply(cache_dir/'ban_do_3d_multiview.ply');refined=np.c_[rx,rc]
    else:
        refined=fuse(frames,indices,K,ps)
        keep=reject_free_space(refined[:,:3].astype('f4'),frames,indices,ps,K)
        refined=refined[keep]
    if floor is not None:refined=refined[refined[:,2]>=floor-.08]
    xyz=refined[:,:3];rgb=refined[:,3:].round().clip(0,255).astype('u1')
    nearest=cKDTree(clouds[chosen][0]).query(xyz)[1];normals=cloud_normals[chosen][nearest]
    refined_tune=aggregate(reprojection(xyz,interpolators[chosen],frames,tune_ids,K,T,floor,normals))
    refined_test=aggregate(reprojection(xyz,interpolators[chosen],frames,test_ids,K,T,floor,normals))
    report['refined']={'points':len(xyz),'selection_depth':refined_tune,'test_depth':refined_test,
      'method':'Cross-view depth support >=2, conflict rejection, 2.5cm voxel averaging, free-space rejection'}
    # Avoid making the final map cleaner by discarding useful measured surfaces.
    use_refined=refined_tune['capped_rmse_m']<=report['variants'][chosen]['selection_depth']['capped_rmse_m']
    report['refined_selected']=use_refined
    if not use_refined:
        write_ply(final/'ban_do_3d_loc_da_goc.ply',xyz,rgb)
        xyz,rgb=clouds[chosen];normals=cloud_normals[chosen]
    report['final_test_depth']=refined_test if use_refined else report['variants'][chosen]['test_depth']
    final_selection=refined_tune if use_refined else report['variants'][chosen]['selection_depth']
    if floor is not None:
        floor_points=(abs(xyz[:,2]-floor)<.025)&(abs(normals[:,2])>.985)
        flattened=xyz.copy();flat_normals=normals.copy();flattened[floor_points,2]=floor;flat_normals[floor_points]=[0,0,1]
        flat_selection=aggregate(reprojection(flattened,interpolators[chosen],frames,tune_ids,K,T,floor,flat_normals))
        apply=flat_selection['capped_rmse_m']<final_selection['capped_rmse_m']
        report['floor_projection']={'applied':bool(apply),'points':int(floor_points.sum()),'selection_depth':flat_selection,
          'rule':'Only already observed near-horizontal points within 2.5cm of the well-supported floor plane; no new points added.'}
        if apply:
            xyz=flattened;normals=flat_normals;final_selection=flat_selection
            report['final_test_depth']=aggregate(reprojection(xyz,interpolators[chosen],frames,test_ids,K,T,floor,normals))
    report['final_points']=len(xyz);report['final_selection_depth']=final_selection
    write_ply(final/'ban_do_3d.ply',xyz,rgb);viewer(final/'xem_3d.html',xyz,rgb,'Bản đồ 3D được chọn qua kiểm tra depth')
    for file in ['ban_do.pgm','ban_do.yaml','ban_do_2d.png','ban_do_poses.txt','loop_audit.json','depth_quality.csv']:
        if (out/chosen/file).exists():shutil.copy2(out/chosen/file,final/file)
    previews(final,xyz,rgb,'Selected reconstruction: '+chosen)
    (final/'nguon.json').write_text(json.dumps({'variant':chosen,'refined':use_refined,'floor_projection':report.get('floor_projection',{}).get('applied',False),'database':'../'+chosen+'/rtabmap.db','externally_measured_camera_height_m':None,'estimated_floor_level_m':floor,'below_floor_rejection_margin_m':.08 if floor is not None else None},indent=2))
    fig,axs=plt.subplots(2,1,figsize=(14,10))
    for name in names:
        a=curves[name];axs[0].plot([m['t_s'] for m in a],[m['capped_rmse_m']*100 for m in a],label=name)
        axs[1].plot([m['t_s'] for m in a],[m['coverage']*100 for m in a],label=name)
    axs[0].set(ylabel='Depth capped RMSE (cm)',title='Held-out camera depth vs rendered map (15 cm cap; missing predictions penalized)');axs[1].set(xlabel='Time (s)',ylabel='Rendered coverage (%)')
    for ax in axs:ax.legend();ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(out/'so_sanh_depth.png',dpi=160);plt.close(fig)
    fig,axs=plt.subplots(1,2,figsize=(14,7))
    for name,csvname in protocol['variants'].items():
        a=np.genfromtxt(out/(csvname+'.csv'),delimiter=',',names=True);v=a['valid']==1
        axs[0].plot(a['x'][v],a['y'][v],label=name)
        axs[1].plot(a['stamp'][v]-a['stamp'][0],np.degrees(np.unwrap(a['yaw'][v])),label=name)
        dt=np.diff(a['stamp']);ds=np.hypot(np.diff(a['x']),np.diff(a['y']));both=v[:-1]&v[1:]
        report['variants'][name]['odometry']={'valid':int(v.sum()),'lost':int((~v).sum()),'max_step_m':float(np.max(ds[both])),
          'path_length_m':float(ds[both].sum()),'gaps_over_0_5s':int((dt>.5).sum()),'low_inlier_frames':int(((a['inliers']<35)&v).sum()),
          'resets':int(a['reset'].sum()),'reset_times_s':(a['stamp'][a['reset']==1]-a['stamp'][0]).tolist(),
          'timestamp_gaps':[{'start_s':float(a['stamp'][i]-a['stamp'][0]),'duration_s':float(dt[i])} for i in np.flatnonzero(dt>.5)]}
    axs[0].set(xlabel='X (m)',ylabel='Y (m)',title='Odometry before loop optimization');axs[0].axis('equal');axs[1].set(xlabel='Time (s)',ylabel='Unwrapped yaw (degrees)')
    for ax in axs:ax.legend();ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(out/'so_sanh_quy_dao.png',dpi=150);plt.close(fig)
    fig,axs=plt.subplots(2,math.ceil(len(names)/2),figsize=(17,11),squeeze=False)
    low=np.min([xyz.min(0) for xyz,_ in clouds.values()],axis=0)
    high=np.max([xyz.max(0) for xyz,_ in clouds.values()],axis=0)
    for ax,name in zip(axs.flat,names):
        xyz,rgb=clouds[name];idx=np.arange(0,len(xyz),max(1,len(xyz)//65000))
        ax.scatter(xyz[idx,0],xyz[idx,1],c=rgb[idx]/255,s=.25)
        ax.set(title=LABELS[name],xlabel='X (m)',ylabel='Y (m)',xlim=(low[0]-.1,high[0]+.1),ylim=(low[1]-.1,high[1]+.1));ax.set_aspect('equal');ax.grid(alpha=.2)
    for ax in list(axs.flat)[len(names):]:ax.axis('off')
    fig.suptitle('Top view of reconstructed colored 3D points; shared coordinate bounds')
    fig.tight_layout();fig.savefig(out/'so_sanh_ban_do.png',dpi=160);plt.close(fig)
    report['limitations']=['No ground truth: internal consistency, not absolute position accuracy.',
      'Planar camera motion assumed; fixed initial gravity alignment. Camera height is not externally measured; a dominant horizontal floor is estimated from depth normals.',
      'When floor confidence passes, points and validation depths more than 8cm below it are rejected consistently; raw RTAB-Map clouds are preserved.',
      'Gyro in VO is a motion guess, not a tightly coupled visual-inertial estimator.',
      'Held-out RGB-D frames are temporally correlated with mapping frames; depth metrics are not independent ground truth.',
      'Loop audit flags need review: low overlap can reflect partial visibility, not necessarily a false closure.',
      'Unobserved surfaces cannot be reconstructed; multiview filtering can reduce coverage.',
      'Tuned profile is an extra ablation, not part of the equal-parameter sensor comparison.']
    (out/'evaluation.json').write_text(json.dumps(report,indent=2,ensure_ascii=False))
    rows_html=''
    issues_html=''
    floor_text=(f'Mặt sàn ước lượng ở z={floor:.3f}m so với camera đã căn trọng lực; MAD {floor_report["mad_m"]*1000:.1f}mm, được hỗ trợ ở {floor_report["supporting_sampled_frames"]} khung mẫu. Bỏ điểm và depth kiểm tra thấp hơn mặt sàn trên 8cm, áp dụng chung mọi cấu hình.' if floor is not None else 'Không đủ bằng chứng cho một mặt sàn chung; không áp dụng lọc theo cao độ sàn.')
    for n,v in report['variants'].items():
        s=v['test_depth'];vv=visual.get(n,{}).get('revisit_p90_cm');vr=f'{vv:.2f}' if vv is not None else 'thiếu cặp kiểm tra'
        rows_html+=f'<tr><td><a href="{n}/xem_3d.html">{v["label"]}</a> · <a href="{n}/ban_do_2d.png">2D</a></td><td>{s["capped_rmse_m"]*100:.2f}</td><td>{s["coverage"]*100:.1f}%</td><td>{vr}</td><td>{v["keyframes"]}</td><td>{v["loop_links"]}</td><td>{v["suspect_loops"]}</td></tr>'
        worst=sorted(curves[n],key=lambda m:m['capped_rmse_m'],reverse=True)[:8]
        issues_html+=f'<h3>{v["label"]}</h3><p>Các thời điểm cần xem trước (giây từ đầu bản ghi): '+', '.join(f'{m["t_s"]:.1f}s: RMSE {m["capped_rmse_m"]*100:.1f}cm, phủ {m["coverage"]*100:.0f}%' for m in worst)+'.</p>'
        odo=v.get('odometry')
        if odo:issues_html+='<p>Mất bám '+str(odo['lost'])+' khung; reset tại: '+(', '.join(f'{t:.1f}s' for t in odo['reset_times_s']) or 'không có')+'.</p>'
        loops=json.loads((out/n/'loop_audit.json').read_text());bad=[l for l in loops if l['suspect']]
        issues_html+=f'<p><a href="{n}/depth_quality.csv">Depth theo thời gian</a> · <a href="{n}/loop_audit.json">Toàn bộ loop</a></p>'
        if bad:
            issues_html+='<p>Loop cần xem: '+ '; '.join(f'{l["from"]} → {l["to"]} ({l["from_s"]:.1f}s → {l["to_s"]:.1f}s), phủ {l["depth_overlap_10cm"]*100:.0f}%, RMSE {l["depth_capped_rmse_m"]*100:.1f}cm' for l in sorted(bad,key=lambda l:l['depth_capped_rmse_m'],reverse=True)[:10])+'.</p>'
        else:issues_html+='<p>Không có loop vượt ngưỡng cảnh báo đã chọn; điều này không chứng minh mọi loop đều đúng.</p>'
    s=report['final_test_depth'];rows_html+=f'<tr><td><a href="ban_do_tot_nhat/xem_3d.html"><b>Bản cuối sau chọn bộ lọc</b></a></td><td>{s["capped_rmse_m"]*100:.2f}</td><td>{s["coverage"]*100:.1f}%</td><td>cùng graph nguồn</td><td colspan="3">{report["final_points"]:,} điểm</td></tr>'
    body=f'''<!doctype html><meta charset="utf-8"><title>So sánh bản đồ RGB-D và IMU</title>
<style>body{{font:16px system-ui;max-width:1150px;margin:35px auto;padding:0 20px;line-height:1.6;background:#101725;color:#e4ecf8}}a{{color:#91caff}}table{{border-collapse:collapse;width:100%}}td,th{{border:1px solid #42516a;padding:9px;text-align:left}}img{{width:100%;background:white}}code{{color:#b4d5ff}}</style>
<h1>Bản đồ RGB-D và IMU</h1><p>Đã xử lý {len(frames):,} cặp RGB-D; {cal['imu_samples']:,} mẫu IMU. Đồng bộ màu–depth: tối đa {cal['rgb_depth_max_delta_s']*1000:.2f} ms.</p>
<p><a href="ban_do_tot_nhat/xem_3d.html">Mở bản đồ 3D được chọn</a> · <a href="ban_do_tot_nhat/ban_do_3d.ply">PLY đầy đủ</a> · <a href="ban_do_tot_nhat/ban_do_2d.png">Bản đồ occupancy 2D</a> · <a href="evaluation.json">Số liệu JSON</a></p>
<p>Cấu hình được chọn: <b>{LABELS[chosen]}</b>. Chọn bằng một nửa số khung kiểm tra; bảng dưới báo cáo trên nửa còn lại ({len(test_ids)} khung), không tham gia chọn cấu hình. Lọc đa góc {'được giữ' if use_refined else 'không thay bản gốc vì làm giảm chỉ số tái chiếu trên tập chọn'}.</p>
<p>Đối chứng dùng {protocol['common_valid_frames']:,} khung VO hợp lệ chung trước lấy keyframe. Đã loại {len(all_ids)-len(usable)} khung kiểm tra vì ít nhất một graph thiếu pose lân cận đủ gần; xem danh sách trong JSON. Tất cả cấu hình được chấm trên đúng cùng các timestamp còn lại.</p>
<p>{floor_text} <a href="floor_estimate.json">Chi tiết ước lượng sàn</a>. Point cloud thô được giữ dưới tên ban_do_cloud.ply. Occupancy 2D vẫn là kết quả RTAB-Map, chưa áp dụng bộ lọc point cloud này.</p>
<p>Với bản cuối, kiểm tra thêm chiếu các điểm đã quan sát, gần ngang và cách mặt sàn dưới 2,5cm về mặt sàn ước lượng; chỉ giữ nếu giảm lỗi trên tập chọn, không bổ sung điểm mới. Kết quả áp dụng: {'có' if report.get('floor_projection',{}).get('applied') else 'không'}.</p>
<table><tr><th>Cấu hình</th><th>Depth RMSE chặn 15cm (cm) ↓</th><th>Phủ depth ↑</th><th>P90 tái quan sát (cm) ↓</th><th>Keyframe</th><th>Loop</th><th>Loop cần xem</th></tr>{rows_html}</table>
<p>Bốn cấu hình đầu dùng chung khung hợp lệ và tham số graph. Lượt tinh chỉnh visual loop dùng ngưỡng nhận diện 0.15, ≥35 inlier, phân bố inlier ≥0.015, 500 vòng RANSAC, giới hạn lỗi graph 2.5σ và 50 vòng tối ưu. Lượt ảnh/depth thêm Visual+ICP và tinh chỉnh cạnh lân cận: voxel ICP 4cm, correspondence tối đa 12cm, tỷ lệ khớp tối thiểu 20%, giới hạn correction 25cm và 0,2rad. Không ép nối đầu–cuối.</p>
<h2>Kiểm tra chất lượng</h2><p>Depth từ map được chiếu vào ảnh camera giữ lại ngoài tập ghép, có z-buffer. Điểm không dự đoán được chịu phạt 15cm. Đánh giá gồm độ phủ, sai lệch trung vị/P90, tỷ lệ lệch trên 10cm và đoạn thiếu depth. Các CSV depth_quality.csv ghi thời điểm cụ thể; loop_audit.json ghi từng ràng buộc, độ khớp depth và phần dư graph. Cờ nghi vấn cần xem lại, không tự kết luận loop sai.</p><p>Kiểm tra tái quan sát dùng các cặp ứng viên từ tất cả quỹ đạo, đối sánh SIFT và RANSAC rigid 3D trong hai camera trước khi đo sai lệch trên map. Mọi cấu hình dùng chung cặp và inlier. P90 trong bảng là phân vị 90 của sai lệch trung vị từng cặp tái quan sát, giúp phát hiện bản đồ bị tách hoặc chồng vách dù độ khớp depth cục bộ tốt. Chỉ số này là chẩn đoán bổ sung, không dùng chọn cấu hình.</p>
<img src="so_sanh_depth.png"><img src="so_sanh_quy_dao.png"><img src="so_sanh_ban_do.png"><p>Hình so sánh trên là hình chiếu point cloud màu dùng cùng giới hạn trục. Bản đồ occupancy thực nằm trong từng thư mục dưới tên ban_do.pgm và ban_do.yaml.</p><img src="ban_do_tot_nhat/ban_do_3d.png">
<h2>Đoạn cần kiểm tra và loop nghi vấn</h2>{issues_html}
<h2>Giới hạn và quét bổ sung</h2><p>Không có ground truth: các số đo là tính nhất quán nội tại, không phải sai số vị trí tuyệt đối. Giả định camera chuyển động trên mặt phẳng; không nhập chiều cao lắp camera, chỉ ước lượng mặt sàn từ các quan sát phù hợp. Gyro trong VO làm dự đoán quay trước đăng ký ảnh; đây chưa phải VIO tối ưu chặt. Gia tốc được trừ trọng lực/bias ban đầu rồi đưa vào EKF theo trục thân; thay đổi nghiêng camera có thể làm cấu hình này kém đi.</p>
<p>Quét bổ sung: cố định camera, đi chậm, hạn chế rung và quay gấp; quan sát thêm vùng có hoa văn. Quét đồ vật ở nhiều độ cao và nhiều góc, quay lại vùng đã thấy với trường nhìn chồng lấp. Bề mặt bóng và vùng chưa quan sát sẽ còn thiếu; phần mềm không thể xác nhận hình dạng của chúng từ bản ghi này.</p>'''
    (out/'bao_cao.html').write_text(body)
    print(json.dumps({'chosen':chosen,'refined_selected':use_refined,'final_points':report['final_points'],
      'final_test_depth':report['final_test_depth'],
      'variants':{n:{k:v[k] for k in ['keyframes','loop_links','suspect_loops','test_depth']} for n,v in report['variants'].items()}},ensure_ascii=False),flush=True)

if __name__=='__main__':main()
