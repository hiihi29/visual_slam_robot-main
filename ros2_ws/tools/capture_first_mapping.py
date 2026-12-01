import time,json,argparse
from pathlib import Path
import rclpy,numpy as np
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from rtabmap_msgs.msg import MapGraph
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
parser=argparse.ArgumentParser(description='Capture published RTAB-Map cloud and optimized graph');parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();out=args.output;out.mkdir(parents=True,exist_ok=True);rclpy.init();n=rclpy.create_node('mapping_artifact_capture');latest={}
q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
n.create_subscription(PointCloud2,'/rtabmap/cloud_map',lambda m:latest.update(cloud=m),q)
n.create_subscription(MapGraph,'/rtabmap/mapGraph',lambda m:latest.update(graph=m),10)
deadline=time.monotonic()+12
while time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.05)
if 'cloud' in latest:
 m=latest['cloud'];rows=read_points(m,field_names=['x','y','z'],skip_nans=True);p=np.column_stack([rows[k] for k in ('x','y','z')]).astype(np.float32);np.save(out/'cloud_xyz.npy',p)
 fig,ax=plt.subplots(figsize=(8,8));ax.scatter(p[::5,0],p[::5,1],c=p[::5,2],s=.2,cmap='viridis',vmin=0,vmax=2);ax.set(aspect='equal',xlabel='map X (m)',ylabel='map Y (m)',title='RGB-D accumulated cloud: top view');fig.savefig(out/'cloud_top.png',dpi=160);plt.close(fig)
if 'graph' in latest:
 m=latest['graph'];(out/'graph.json').write_text(json.dumps({'ids':list(m.poses_id),'poses':[[p.position.x,p.position.y,p.position.z] for p in m.poses],'links':[{'from':x.from_id,'to':x.to_id,'type':x.type} for x in m.links]},indent=2))
print('Captured',list(latest));n.destroy_node();rclpy.shutdown()
