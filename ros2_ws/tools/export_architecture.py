from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11})
fig,ax=plt.subplots(figsize=(18,35))
fig.patch.set_facecolor('#f4f7fb')
ax.set_xlim(0,18);ax.set_ylim(0,35);ax.axis('off')
palette={'package':('#e9efff','#5269b0'),'node':('#e0f5ee','#24806b'),
         'topic':('#f1e9ff','#8a5cbb'),'gazebo':('#fff0dc','#b07a30'),
         'future':('#eef0f3','#8993a1')}

OFFSET = 5

def text(x,y,s,size=11,weight='normal',color='#243449',ha='center'):
    ax.text(x,y+OFFSET,s,fontsize=size,fontweight=weight,color=color,ha=ha,va='center',linespacing=1.5,zorder=5)

def box(x,y,w,h,title,detail='',kind='node',size=12,dashed=False):
    face,edge=palette[kind]
    patch=FancyBboxPatch((x-w/2,y-h/2+OFFSET),w,h,boxstyle='round,pad=0.06,rounding_size=.12',
        facecolor=face,edgecolor=edge,linewidth=1.6,linestyle='--' if dashed else '-',zorder=3)
    ax.add_patch(patch)
    if detail:
        text(x,y+h*.21,title,size,'bold')
        text(x,y-h*.16,detail,size-1)
    else:text(x,y,title,size,'bold')

def arrow(a,b,label='',at=None,dashed=False,both=False):
    ax.add_patch(FancyArrowPatch((a[0],a[1]+OFFSET),(b[0],b[1]+OFFSET),arrowstyle='<->' if both else '-|>',
        mutation_scale=17,linewidth=1.6,color='#65778b',linestyle='--' if dashed else '-',zorder=2))
    if label:
        x,y=at if at else ((a[0]+b[0])/2,(a[1]+b[1])/2)
        ax.text(x,y+OFFSET,label,ha='center',va='center',fontsize=10,color='#526174',
                bbox={'facecolor':'white','edgecolor':'none','pad':2},zorder=6)

def section(y,h,title):
    ax.add_patch(FancyBboxPatch((.35,y+OFFSET),17.3,h,boxstyle='round,pad=.04,rounding_size=.2',
        facecolor='white',edgecolor='#dae2ed',linewidth=1.3,zorder=0))
    text(.75,y+h-.38,title,15,'bold',ha='left')

text(9,29.65,'VISUAL SLAM ROBOT — KIẾN TRÚC HIỆN TẠI',23,'bold')
text(9,29.14,'ROS 2 Humble  •  Gazebo Fortress  •  Một container: visual_slam_dev',12)
for x,kind,label in [(2.1,'package','Package / cấu hình'),(6.6,'node','Node ROS'),
                     (10.4,'topic','Topic'),(14.5,'gazebo','Gazebo / plugin')]:
    ax.plot(x-1.05,28.65+OFFSET,'s',color=palette[kind][1],markersize=10)
    text(x+.1,28.65,label,10)

section(22.05,6.1,'1. PACKAGE — NƠI ĐẶT MÃ VÀ CẤU HÌNH')
box(9,26.65,6,1.0,'robot_bringup','Launch điều phối các chế độ vận hành','package')
box(4.6,24.8,6.1,1.2,'robot_gazebo','World, cảm biến, plugin, bridge, RViz config','package')
box(13.4,24.8,6.1,1.2,'robot_description','STL, Xacro, collision, cây frame robot','package')
arrow((7.2,26.12),(5.6,25.45),'sim.launch.py',at=(5.65,25.95))
arrow((10.8,26.12),(12.4,25.45),'display.launch.py',at=(12.5,25.95))
arrow((10.25,24.8),(7.75,24.8),'STL / Xacro',at=(9,25.08))
box(9,22.95,15.3,1.12,'Node được gọi từ các package ROS có sẵn',
    'robot_state_publisher  ·  ros_gz_sim  ·  ros_gz_bridge  ·  rviz2  ·  teleop_twist_keyboard','node',11)
arrow((4.6,24.13),(4.6,23.56))
arrow((13.4,24.13),(13.4,23.56))

section(12.55,8.85,'2. RGB-D — TỪ CẢNH MÔ PHỎNG ĐẾN ẢNH ROS')
box(3,19.75,4.4,1.25,'World + robot','Tường, đồ vật, bảng hoa văn','gazebo')
box(9,19.75,4.5,1.25,'rgbd_camera','Sensor tại vị trí D435i','gazebo')
box(15,19.75,4.4,1.65,'Topic Gazebo',
    '/d435i/rgbd/image\n/d435i/rgbd/depth_image\n/d435i/rgbd/camera_info','topic',11)
arrow((5.28,19.75),(6.69,19.75))
arrow((11.31,19.75),(12.74,19.75))
box(15,17.08,4.4,1.25,'/camera_bridge','Gazebo → ROS 2','node')
arrow((15,18.87),(15,17.77))
box(9,17.08,6.5,2.22,'Topic ảnh ROS 2',
    '/camera/color/image_raw\n/camera/color/camera_info\n/camera/aligned_depth_to_color/image_raw\n/camera/aligned_depth_to_color/camera_info','topic',11)
arrow((12.74,17.08),(12.32,17.08))
box(3,17.08,4.4,1.25,'/rviz','Hiển thị RGB + aligned depth','node')
arrow((5.69,17.08),(5.26,17.08))
box(3,14.18,4.4,1.65,'Dữ liệu đầu ra',
    'RGB: rgb8  ·  Depth: 32FC1 (m)\nChung timestamp và optical frame\nZ nhìn trước · X phải · Y xuống','topic',11)
box(9,14.18,5.1,1.45,'Visual odometry / RTAB-Map','CHƯA TRIỂN KHAI','future',12,True)
arrow((9,15.9),(9,14.96),dashed=True)
box(15,14.18,4.4,1.45,'Kiểm tra ảnh thủ công','check_rgbd_camera.py','future',11)
arrow((11.65,15.9),(13.4,14.96),dashed=True)

section(1.0,10.95,'3. CHUYỂN ĐỘNG VÀ TF — GAZEBO ĐỒNG BỘ VỚI RVIZ')
box(2.55,10.3,3.45,1.3,'/teleop_twist_keyboard','Tùy chọn: teleop:=true','node',11)
box(6.65,10.3,3.05,.92,'/cmd_vel',kind='topic',size=12)
box(10.85,10.3,3.85,1.3,'/gazebo_bridge','Lệnh và trạng thái','node',11)
box(15.35,10.3,3.7,1.3,'Gazebo','DiffDrive + JointStatePublisher','gazebo',11)
arrow((4.34,10.3),(5.06,10.3))
arrow((8.24,10.3),(8.87,10.3))
arrow((12.84,10.3),(13.44,10.3),both=True)
box(10.85,7.8,3.85,.94,'/joint_states',kind='topic')
arrow((10.85,9.59),(10.85,8.33),'Góc bánh từ physics',at=(10.85,8.99))
box(5.5,7.8,4.7,1.3,'/robot_state_publisher','URDF + góc khớp → tư thế các link','node',11)
text(5.5,8.8,'URDF từ robot_description',10)
arrow((8.86,7.8),(7.91,7.8))
box(15.35,7.8,3.85,1.3,'/diff_drive_tf_bridge','publish_odom_tf:=true (mặc định)\nodom → base_footprint','node',10)
arrow((15.35,9.59),(15.35,8.51),'/model/…/odom_tf',at=(15.35,8.99))
box(5.5,5.35,6.3,1.65,'TF và mô hình robot',
    '/tf: khớp bánh  ·  /tf_static: lắp cố định\n/robot_description: mô hình URDF','topic',11)
arrow((5.5,7.09),(5.5,6.24))
box(15.35,5.35,3.85,1.3,'/tf','Vị trí và hướng robot trong odom','topic',11)
arrow((15.35,7.09),(15.35,6.06))
box(10,3.0,4.3,1.1,'/rviz','Fixed Frame = odom','node',12)
arrow((7.8,4.47),(8.65,3.61))
arrow((14,4.64),(11.4,3.61))
text(9,1.95,'Cây TF: odom → base_footprint → base_link → camera → optical frames',11)
text(9,1.42,'/clock · /wheel/odometry: luôn bật  |  publish_odom_tf:=false: nhường TF odom cho VO sau này',10)

OFFSET = 0
section(.85,4.55,'4. GROUND TRUTH — TÙY CHỌN, TẮT MẶC ĐỊNH')
text(9,4.35,'Chỉ tạo plugin + bridge bên dưới khi ground_truth:=true',12,'bold')
box(3,2.95,4.4,1.45,'OdometryPublisher','Gazebo: /model/visual_slam_robot/\nground_truth','gazebo',10,True)
box(9,2.95,4.4,1.45,'/ground_truth_bridge','Gazebo → ROS 2','node',11,True)
box(15,2.95,4.4,1.45,'/ground_truth/odometry','frame: world → base_footprint','topic',11,True)
arrow((5.26,2.95),(6.74,2.95),dashed=True)
arrow((11.26,2.95),(12.74,2.95),dashed=True)
text(9,1.55,'CHỈ ĐỂ ĐÁNH GIÁ: không nối vào /tf hoặc đầu vào odometry của SLAM.',11,'bold')
text(9,.4,'Launch vận hành không chạy test. Launch test chạy riêng qua colcon test. Chưa thêm IMU hoặc SLAM.',10)
fig.subplots_adjust(left=.015,right=.985,bottom=.01,top=.995)
output=Path(__file__).resolve().parents[2]/'data/results/architecture';output.mkdir(parents=True,exist_ok=True)
for extension in ('png','svg'):
    fig.savefig(output/f'robot_architecture.{extension}',dpi=160,facecolor=fig.get_facecolor())
print('Saved robot_architecture.png and robot_architecture.svg')
