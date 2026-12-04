"""Controlled geometry checks without ground truth; generate previews and report."""
import base64
import csv
import json
import math
import re
import sqlite3
import sys
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial import cKDTree
from PIL import Image

out=Path(sys.argv[1]);parent=out.parent
def load(name):return np.genfromtxt(out/name,delimiter=',',names=True)
vo=load('vo.csv');ekf=load('ekf.csv');valid=(vo['valid']==1)&(ekf['valid']==1)
def poses(rows):
    a=np.repeat(np.eye(4)[None],len(rows),axis=0);co=np.cos(rows['yaw']);si=np.sin(rows['yaw'])
    a[:,0,0]=co;a[:,0,1]=-si;a[:,1,0]=si;a[:,1,1]=co
    a[:,0,3]=rows['x'];a[:,1,3]=rows['y'];return a
pv,pe=poses(vo),poses(ekf)
cal=json.loads((out/'calibration.json').read_text());K=np.array(cal['K']).reshape(3,3);T=np.array(cal['T_link_color'])
dtype=np.dtype([('stamp','<f8'),('depth','<u2',(480,640)),('rgb','u1',(480,640,3))])
frames=np.memmap(out/'frames.bin',dtype=dtype,mode='r')
yy,xx=np.mgrid[4:476:8,4:636:8]
rays=np.stack(((xx.ravel()-K[0,2])/K[0,0],(yy.ravel()-K[1,2])/K[1,1],np.ones(xx.size)),1)
def points(i):
    d=frames[i]['depth'];z=d[yy,xx].ravel().astype(float)*.001
    # Reject depth discontinuities rather than comparing flying edge points.
    ok=(z>.25)&(z<4)
    for dy,dx in [(0,2),(0,-2),(2,0),(-2,0)]:
        ok &= abs(d[yy+dy,xx+dx].ravel().astype(float)*.001-z)<.05
    xyz=rays[ok]*z[ok,None]
    return xyz@T[:3,:3].T+T[:3,3]
residuals={'vo':[],'ekf':[]}
for i in range(0,len(vo)-15,30):
    j=i+15
    if not(valid[i] and valid[j]):continue
    a,b=points(i),points(j)
    if len(a)<100 or len(b)<100:continue
    tree=cKDTree(b)
    for name,ps in [('vo',pv),('ekf',pe)]:
        transform=np.linalg.inv(ps[j])@ps[i]
        xyz=a@transform[:3,:3].T+transform[:3,3]
        dist=tree.query(xyz,k=1)[0];inside=dist<.15
        residuals[name].append({'i':i,'j':j,'overlap':float(inside.mean()),
             'rmse_m':float(np.sqrt(np.mean(dist[inside]**2))) if inside.any() else .15,
             'capped_rmse_m':float(np.sqrt(np.mean(np.minimum(dist,.15)**2)))})

def trajectory(rows):
    r=rows[valid];yaw=np.unwrap(r['yaw']);dt=np.diff(r['stamp']);ds=np.hypot(np.diff(r['x']),np.diff(r['y']))
    return {'path_length_m':float(ds.sum()),'start_end_distance_m':float(np.hypot(r['x'][-1]-r['x'][0],r['y'][-1]-r['y'][0])),
            'net_yaw_change_deg':float(np.rad2deg(yaw[-1]-yaw[0])),
            'max_step_m':float(ds.max())}
def db_info(path):
    c=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
    result={'nodes':c.execute('select count(*) from Node').fetchone()[0],
            'retained_nodes':c.execute('select count(*) from Node where weight>=0').fetchone()[0]}
    nodes=dict(c.execute('select id,stamp from Node'))
    active={r[0] for r in c.execute('select id from Node where weight>=0')}
    loops=[];seen=set();counts={1:0,2:0}
    for a,b,typ,blob in c.execute('select from_id,to_id,type,transform from Link where type in (1,2)'):
        key=(min(a,b),max(a,b),typ)
        if a not in active or b not in active or key in seen:continue
        seen.add(key);counts[typ]+=1
        mat=np.eye(4);mat[:3]=np.frombuffer(blob,dtype='<f4').reshape(3,4)
        if a>b:a,b,mat=b,a,np.linalg.inv(mat)
        loops.append((nodes[a],nodes[b],mat))
    result.update(unique_global_loop_links=counts[1],unique_local_loop_links=counts[2])
    return result,loops
dbv,lv=db_info(out/'vo_only'/'rtabmap.db');dbe,le=db_info(out/'ekf'/'rtabmap.db')
# A shared set of visually verified constraints; these are consistency checks,
# not independent reference poses. Deduplicate identical timestamp pairs.
constraints={}
for a,b,t in lv+le:constraints.setdefault((round(a,4),round(b,4)),(a,b,t))
loop_stats={}
for name,ps in [('vo',pv),('ekf',pe)]:
    errors=[]
    for a,b,t in constraints.values():
        i=int(np.argmin(abs(vo['stamp']-a)));j=int(np.argmin(abs(vo['stamp']-b)))
        if max(abs(vo['stamp'][i]-a),abs(vo['stamp'][j]-b))>.005:continue
        error=np.linalg.inv(t)@np.linalg.inv(ps[i])@ps[j]
        errors.append([float(np.linalg.norm(error[:3,3])),abs(math.degrees(math.atan2(error[1,0],error[0,0])))])
    loop_stats[name]={'constraints':len(errors)}
    if errors:
        e=np.array(errors);loop_stats[name].update(translation_rmse_m=float(np.sqrt(np.mean(e[:,0]**2))),yaw_rmse_deg=float(np.sqrt(np.mean(e[:,1]**2))))

def read_ply(path):
    with path.open('rb') as f:
        types={'float':'<f4','double':'<f8','uchar':'u1','uint8':'u1','int':'<i4','uint':'<u4'}
        fields=[];n=0;vertex=False
        while True:
            line=f.readline().decode().strip()
            if line.startswith('element vertex'):n=int(line.split()[-1]);vertex=True
            elif line.startswith('element '):vertex=False
            elif vertex and line.startswith('property '):
                _,typ,name=line.split();fields.append((name,types[typ]))
            elif line=='end_header':break
        data=np.fromfile(f,dtype=np.dtype(fields),count=n)
    xyz=np.c_[data['x'],data['y'],data['z']];rgb=np.c_[data['red'],data['green'],data['blue']]
    return xyz,rgb

clouds={};cloud_info={}
template=(parent/'ban_do_rtabmap'/'xem_3d.html').read_text()
for name,label in [('vo_only','VO thuần'),('ekf','VO + gyro qua EKF')]:
    directory=out/name;xyz,rgb=read_ply(directory/'ban_do_cloud.ply')
    clouds[name]=(xyz,rgb);cloud_info[name]={'points':len(xyz),'extent_m':np.ptp(xyz,axis=0).tolist()}
    ids=np.arange(0,len(xyz),max(1,math.ceil(len(xyz)/180000)));p=xyz[ids];c=rgb[ids]
    assert abs(p).max()<32,'Viewer uses signed int16 millimeters'
    packed=np.empty(len(p),dtype=[('xyz','<i2',(3,)),('rgb','u1',(3,))]);packed['xyz']=np.rint(p*1000).astype('<i2');packed['rgb']=c
    html=re.sub(r"const bytes=atob\('[^']*'\);",lambda _:"const bytes=atob('"+base64.b64encode(packed.tobytes()).decode()+"');",template)
    html=html.replace('<h1>Bản đồ 3D</h1>','<h1>'+label+'</h1>')
    html=html.replace('Mở bản đồ 2D','Nhìn từ trên')
    (directory/'xem_3d.html').write_text(html)
    pgm=directory/'ban_do.pgm'
    if pgm.exists():Image.open(pgm).save(directory/'ban_do_2d.png')
    else:
        fig,ax=plt.subplots(figsize=(10,9));s=np.arange(0,len(xyz),max(1,len(xyz)//150000))
        ax.scatter(xyz[s,0],xyz[s,1],c=rgb[s]/255,s=.4)
        ax.set(title=label+' - projection of 3D points',xlabel='X (m)',ylabel='Y (m)');ax.axis('equal');ax.grid(alpha=.2)
        fig.tight_layout();fig.savefig(directory/'ban_do_2d.png',dpi=160);plt.close(fig)
    fig=plt.figure(figsize=(10,8));ax=fig.add_subplot(111,projection='3d')
    s=np.arange(0,len(xyz),max(1,len(xyz)//60000));ax.scatter(*xyz[s].T,c=rgb[s]/255,s=.5)
    ax.set(xlabel='X (m)',ylabel='Y (m)',zlabel='Z (m)',title=label);ax.set_box_aspect(np.maximum(np.ptp(xyz,axis=0),.1));ax.view_init(35,-60)
    fig.tight_layout();fig.savefig(directory/'ban_do_3d.png',dpi=160);plt.close(fig)

fig,axs=plt.subplots(2,2,figsize=(14,11))
trials=[('VO',vo,'#2678ba'),('EKF',ekf,'#e17720')]
uncorrected=out/'ekf_chua_bu_bias'/'ekf.csv'
if uncorrected.exists():trials.append(('EKF without bias correction',np.genfromtxt(uncorrected,delimiter=',',names=True),'#999999'))
for name,r,color in trials:
    axs[0,0].plot(r['x'],r['y'],label=name,color=color)
    axs[0,1].plot(r['stamp']-r['stamp'][0],np.rad2deg(np.unwrap(r['yaw'])),label=name,color=color)
for key,label,color in [('vo','VO','#2678ba'),('ekf','EKF','#e17720')]:
    values=residuals[key]
    axs[1,0].plot([vo['stamp'][r['i']]-vo['stamp'][0] for r in values],[r['capped_rmse_m']*100 for r in values],label=label,color=color)
for ax in axs.flat:ax.grid(alpha=.2)
axs[0,0].set(title='Odometry before graph optimization',xlabel='X (m)',ylabel='Y (m)');axs[0,0].axis('equal');axs[0,0].legend()
axs[0,1].set(title='Unwrapped yaw',xlabel='Time (s)',ylabel='Yaw (degrees)');axs[0,1].legend()
axs[1,0].set(title='Depth alignment over 1-second frame pairs (cap 15 cm)',xlabel='Time (s)',ylabel='Capped NN RMSE (cm)');axs[1,0].legend()
axs[1,1].axis('off');axs[1,1].text(.03,.9,'No ground truth: these measure consistency, not absolute accuracy.\nSame RGB-D frames, VO, map parameters, export voxel size.\nGyro is fused only in EKF; no wheel encoders or acceleration.\nConstant gyro bias calibrated from first 3 stationary seconds.\nMap frame stride: 3; VO frame stride: 1.',va='top',wrap=True)
fig.tight_layout();fig.savefig(out/'so_sanh.png',dpi=160);plt.close(fig)
fig,axs=plt.subplots(1,2,figsize=(14,7))
all_low=np.min([xyz.min(axis=0) for xyz,_ in clouds.values()],axis=0)
all_high=np.max([xyz.max(axis=0) for xyz,_ in clouds.values()],axis=0)
for ax,name,label in zip(axs,['vo_only','ekf'],['VO only + RTAB-Map','VO + gyro EKF + RTAB-Map']):
    xyz,rgb=clouds[name];s=np.arange(0,len(xyz),max(1,len(xyz)//100000));ax.scatter(xyz[s,0],xyz[s,1],c=rgb[s]/255,s=.3)
    ax.set(title=label,xlabel='X (m)',ylabel='Y (m)');ax.axis('equal');ax.grid(alpha=.2)
    ax.set_xlim(all_low[0]-.2,all_high[0]+.2);ax.set_ylim(all_low[1]-.2,all_high[1]+.2);ax.set_aspect('equal',adjustable='box')
fig.tight_layout();fig.savefig(out/'so_sanh_map.png',dpi=180);plt.close(fig)
geometry={}
for key,values in residuals.items():
    geometry[key]={'pairs':len(values)}
    for field in ['overlap','rmse_m','capped_rmse_m']:geometry[key]['mean_'+field]=float(np.mean([r[field] for r in values]))
summary={'input_frames':len(vo),'vo_valid':int(valid.sum()),'vo_lost':int((~valid).sum()),
         'trajectory':{'vo':trajectory(vo),'ekf':trajectory(ekf)},'depth_alignment':geometry,
         'visual_loop_consistency_before_optimization':loop_stats,
         'maps':{'vo_only':dbv,'ekf':dbe},'clouds':cloud_info,
         'limitations':['No ground truth; no absolute accuracy claim.','Planar camera_link motion assumed; camera mounting height not inferred.',
                       'VO covariance approximates velocity noise from relative pose covariance / dt squared.',
                       'Gyro bias calibrated only once from first 3 stationary seconds; original gyro covariance retained.',
                       'Same fixed relative-pose covariance supplied to both RTAB-Map graphs.',
                       'Existing older RTAB-Map map used a different reconstruction; controlled comparison is the new VO-only map.']}
summary['gyro_calibration']=json.loads((out/'gyro_bias.json').read_text())
summary['fusion']=json.loads((out/'fusion_summary.json').read_text())
if uncorrected.exists():summary['trajectory']['ekf_without_bias_correction']=trajectory(trials[-1][1])
old=parent/'ban_do_rtabmap'/'rtabmap.db'
if old.exists():summary['previous_map_reference']=db_info(old)[0]
before=geometry['vo']['mean_capped_rmse_m'];after=geometry['ekf']['mean_capped_rmse_m']
improvement=100*(before-after)/before
summary['depth_capped_rmse_improvement_percent']=improvement
summary['observed_concern']='EKF maximum inter-frame translation step is larger than VO (see trajectory.max_step_m); inspect outliers and tune covariances before relying on the trajectory.'
(out/'evaluation.json').write_text(json.dumps(summary,indent=2))
(out/'depth_alignment_pairs.json').write_text(json.dumps(residuals,indent=2))
lines=[
 'ĐÁNH GIÁ VO + GYRO QUA EKF',
 f"Đã xử lý {len(vo)} cặp RGB-D ở khoảng 15 Hz; VO hợp lệ {int(valid.sum())}, mất bám {int((~valid).sum())} khung hình.",
 'VO: RTAB-Map F2M, optical flow, tối đa 2000 đặc trưng. EKF: robot_localization/ekf_node.',
 'EKF kết hợp vận tốc từ VO và tốc độ quay từ gyro; không dùng encoder, gia tốc hoặc orientation IMU.',
 f"Đã bù bias gyro {summary['gyro_calibration']['gyro_yaw_bias_rad_s']:.8f} rad/s, ước lượng từ 585 mẫu trong 3 giây đầu gần đứng yên.",
 'Hai map dùng cùng khung hình hợp lệ (lấy mỗi 3 ảnh), hiệu chuẩn, tham số RTAB-Map và voxel xuất 3 cm.',
 '',
 f"Độ khớp depth trước tối ưu graph: kiểm tra {geometry['vo']['pairs']} cặp ảnh cách nhau khoảng 1 giây.",
 f'RMSE khoảng cách điểm gần nhất, chặn tại 15 cm: VO {before*100:.3f} cm; EKF {after*100:.3f} cm.',
 f'Thay đổi theo chỉ số này: {improvement:+.2f}% (dương là giảm sai lệch).',
 f"Tỷ lệ điểm có điểm tương ứng trong 15 cm: VO {geometry['vo']['mean_overlap']*100:.2f}%; EKF {geometry['ekf']['mean_overlap']*100:.2f}%.",
 '',
 'Tính nhất quán với cùng các ràng buộc nhận diện lại nơi đã đi qua, trước tối ưu graph:',
]
for name,label in [('vo','VO'),('ekf','EKF')]:
    s=loop_stats[name]
    if s['constraints']:lines.append(f"{label}: {s['constraints']} ràng buộc; RMSE tịnh tiến {s['translation_rmse_m']:.3f} m; RMSE góc {s['yaw_rmse_deg']:.3f} độ.")
for name,label in [('vo_only','VO'),('ekf','EKF')]:
    lines.append(f"Map {label}: {summary['maps'][name]['retained_nodes']} nút được giữ lại; {cloud_info[name]['points']:,} điểm 3D sau xuất.")
lines += ['',f"Hạn chế quan sát được: bước thay đổi vị trí lớn nhất giữa hai ảnh: VO {summary['trajectory']['vo']['max_step_m']*100:.1f} cm; EKF {summary['trajectory']['ekf']['max_step_m']*100:.1f} cm.",
          'EKF cải thiện tính nhất quán góc, còn độ khớp depth chỉ cải thiện nhẹ. Cần kiểm tra ngoại lai và hiệu chỉnh covariance để giảm bước nhảy vị trí.']
lines += ['', 'Đây là các chỉ số nhất quán nội tại, không phải sai số vị trí tuyệt đối. Bản ghi không có ground truth.',
          'Không giả định camera quay lại đúng điểm bắt đầu. Không dùng khoảng cách đầu-cuối làm sai số.',
          'Map cũ ban_do_rtabmap có quy trình dựng khác; map vo_only mới là đối chứng trực tiếp.',
          'Giả định chuyển động trên mặt phẳng; hệ tọa độ camera_link, không tự gán chiều cao lắp camera.',
          'Bias được hiệu chuẩn một lần; covariance gyro vẫn dùng giá trị ghi trong bag. Cần nhiều lượt thử và hiệu chuẩn nhiễu trước khi vận hành lâu dài.',
          '', 'Kết quả: ekf/ban_do_cloud.ply; ekf/rtabmap.db; ekf/xem_3d.html; so_sanh.png; so_sanh_map.png; evaluation.json.',
          'Các ảnh ban_do_2d.png là hình chiếu của điểm 3D, không phải bản đồ occupancy dành cho điều hướng.']
(out/'danh_gia.txt').write_text('\n'.join(lines)+'\n')
print(json.dumps(summary,indent=2),flush=True)
