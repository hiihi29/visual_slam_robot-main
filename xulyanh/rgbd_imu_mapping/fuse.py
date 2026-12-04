"""Replay independent VO velocity + recorded gyro through robot_localization EKF.

Clock is stepped once per RGB-D frame; the EKF integrates every queued gyro
measurement in timestamp order. No orientation or acceleration is fused.
"""
import csv
import json
import math
import signal
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistWithCovarianceStamped
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
import yaml

out=Path(sys.argv[1])
acceleration='--accel' in sys.argv
prefix='ekf_accel' if acceleration else 'ekf'
rows=list(csv.DictReader((out/'vo.csv').open()))
gyro=np.loadtxt(out/'gyro.csv',delimiter=',',skiprows=1)
imu=np.loadtxt(out/'imu.csv',delimiter=',',skiprows=1) if acceleration else None
t0=float(rows[0]['stamp'])
initial=[r for r in rows if float(r['stamp'])<t0+3.]
initial_gyro=gyro[(gyro[:,0]>=t0)&(gyro[:,0]<t0+3.)]
speed=np.array([math.hypot(float(r['vx']),float(r['vy'])) for r in initial])
yawrate=np.array([abs(float(r['wz'])) for r in initial])
xy=np.array([[float(r['x']),float(r['y'])] for r in initial])
stationary=(all(int(r['valid']) for r in initial) and np.quantile(speed,.95)<.05
            and np.quantile(yawrate,.95)<.03 and np.max(np.linalg.norm(xy-xy[0],axis=1))<.03
            and len(initial_gyro)>100 and np.std(initial_gyro[:,3])<.01)
gravity=json.loads((out/'gravity.json').read_text())
stationary=stationary and gravity['imu_stable']
bias_corrected=bool(stationary and '--no-bias-correction' not in sys.argv)
bias=float(np.median(initial_gyro[:,3])) if bias_corrected else 0.
bias_report={'stationarity_confirmed':bool(stationary),'duration_s':3.,
             'vo_speed_p95_m_s':float(np.quantile(speed,.95)),
             'vo_abs_yawrate_p95_rad_s':float(np.quantile(yawrate,.95)),
             'vo_max_displacement_m':float(np.max(np.linalg.norm(xy-xy[0],axis=1))),
             'gyro_samples':len(initial_gyro),'gyro_yaw_std_rad_s':float(np.std(initial_gyro[:,3])),
             'gyro_yaw_bias_rad_s':bias,'bias_corrected':bias_corrected,
             'accelerometer_stationarity':gravity['imu_stable'],
             'assumption':'Camera stationary during first 3 s, checked against VO; no external reference.'}
(out/'gyro_bias.json').write_text(json.dumps(bias_report,indent=2))
print('Gyro calibration:',json.dumps(bias_report),flush=True)
params={'use_sim_time':True,'frequency':100.,'sensor_timeout':.5,
        'two_d_mode':True,'publish_tf':False,'print_diagnostics':True,
        'world_frame':'odom','odom_frame':'odom','base_link_frame':'camera_level',
        'predict_to_current_time':False,'smooth_lagged_data':True,'history_length':1.,
        'twist0':'/experiment/vo_twist','twist0_queue_size':1000,
        'twist0_config':[False]*6+[True,True,False,False,False,True]+[False]*3,
        'imu0':'/experiment/gyro','imu0_queue_size':1000,
        'imu0_config':[False]*11+[True]+[False]*3}
if acceleration:
    assert stationary, 'Acceleration requires verified stationary calibration'
    initial_imu=imu[(imu[:,0]>=t0)&(imu[:,0]<t0+3.)]
    accel_offset=np.median(initial_imu[:,4:7],axis=0)
    accel_var=np.maximum(np.var(initial_imu[:,4:7],axis=0),.15**2)
    params['imu0_config'][12:14]=[True,True]
    params['imu0_remove_gravitational_acceleration']=False
    params['imu0_linear_acceleration_rejection_threshold']=5.
    (out/'accel_calibration.json').write_text(json.dumps({'offset_m_s2':accel_offset.tolist(),
      'variance_m2_s4':accel_var.tolist(),'model':'Fixed gravity alignment, planar motion; subtract initial specific-force median, fuse body ax/ay. Tilt changes violate this model.'},indent=2))
(out/(prefix+'.yaml')).write_text(yaml.safe_dump({'ekf_filter_node':{'ros__parameters':params}}))
log=(out/(prefix+'.log')).open('w')
p=subprocess.Popen(['/opt/ros/humble/lib/robot_localization/ekf_node','--ros-args','--params-file',str(out/(prefix+'.yaml'))],stdout=log,stderr=subprocess.STDOUT)
rclpy.init();node=Node('offline_fusion_driver')
clock=node.create_publisher(Clock,'/clock',1000)
ip=node.create_publisher(Imu,'/experiment/gyro',1000)
vp=node.create_publisher(TwistWithCovarianceStamped,'/experiment/vo_twist',1000)
received=[]
node.create_subscription(Odometry,'/odometry/filtered',lambda m:received.append(m),1000)
def tm(t):
    from builtin_interfaces.msg import Time
    ns=round((t-t0+1000)*1e9)
    return Time(sec=ns//10**9,nanosec=ns%10**9)
def sec(t):return t.sec+t.nanosec*1e-9
def tick(t):clock.publish(Clock(clock=tm(t)))
def spin(duration):
    end=time.monotonic()+duration
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.002)
try:
    deadline=time.monotonic()+20
    while not(ip.get_subscription_count() and vp.get_subscription_count() and clock.get_subscription_count()):
        spin(.05)
        assert time.monotonic()<deadline,'EKF subscriptions unavailable'
    tick(t0-.1);spin(1.)
    gi=0;timing=[];used=0
    fields=list(rows[0]);writer=csv.DictWriter((out/(prefix+'.csv')).open('w'),fieldnames=fields)
    writer.writeheader()
    raw=(out/(prefix+'_updates.csv')).open('w');raw.write('frame_stamp,state_stamp,x,y,yaw,vx,vy,wz\n')
    for k,row in enumerate(rows):
        t=float(row['stamp'])
        while gi<len(gyro) and gyro[gi,0]<=t:
            g=gyro[gi];gi+=1
            if g[0]<t0:continue
            m=Imu();m.header.frame_id='camera_level';m.header.stamp=tm(g[0]);m.orientation_covariance[0]=-1.
            m.angular_velocity.z=float(g[3]-bias);m.angular_velocity_covariance[8]=float(g[4])
            if acceleration:
                a=imu[gi-1,4:7]-accel_offset
                m.linear_acceleration.x=float(a[0]);m.linear_acceleration.y=float(a[1])
                m.linear_acceleration.z=float(a[2])
                for axis in range(3):m.linear_acceleration_covariance[axis*4]=float(accel_var[axis])
            ip.publish(m);used+=1
        if int(row['valid']):
            v=TwistWithCovarianceStamped();v.header.frame_id='camera_level';v.header.stamp=tm(t)
            v.twist.twist.linear.x=float(row['vx']);v.twist.twist.linear.y=float(row['vy']);v.twist.twist.angular.z=float(row['wz'])
            for i,key,floor in [(0,'var_vx',.03**2),(7,'var_vy',.03**2),(35,'var_wz',.04**2)]:
                v.twist.covariance[i]=max(float(row[key]),floor)
            vp.publish(v)
        # Allow reliable DDS queues to arrive before advancing simulated time.
        ip.wait_for_all_acked(Duration(seconds=1))
        vp.wait_for_all_acked(Duration(seconds=1))
        spin(.025);before=len(received);tick(t+.015)
        # During a recording gap neither sensor may supply a frame-time
        # measurement. Keep the invalid row for RGB-D indexing. The mapper
        # skips it, and queued gyro measurements still reach the filter.
        if not int(row['valid']) and (gi == 0 or t-gyro[gi-1,0] >= .015):
            writer.writerow(row)
            spin(.01)
            continue
        deadline=time.monotonic()+3
        retry=time.monotonic()+.15
        target=t-t0+1000
        while True:
            spin(.01)
            candidates=[m for m in received[before:] if abs(sec(m.header.stamp)-target)<.015]
            if candidates:break
            if time.monotonic()>retry:
                tick(t+.035);retry=float('inf')
            assert p.poll() is None,'EKF exited'
            if time.monotonic()>deadline:raise RuntimeError(f'No current EKF state at frame {k}; received={len(received)}; target={target}; stamps={[sec(m.header.stamp) for m in received[-5:]]}')
        m=candidates[-1];dt=target-sec(m.header.stamp);timing.append(dt)
        q=m.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        vx=m.twist.twist.linear.x;vy=m.twist.twist.linear.y;wz=m.twist.twist.angular.z
        x=m.pose.pose.position.x+dt*(math.cos(yaw)*vx-math.sin(yaw)*vy)
        y=m.pose.pose.position.y+dt*(math.sin(yaw)*vx+math.cos(yaw)*vy);yaw+=dt*wz
        result=dict(row);result.update(x=x,y=y,yaw=yaw,vx=vx,vy=vy,wz=wz,
                                      var_vx=m.twist.covariance[0],var_vy=m.twist.covariance[7],var_wz=m.twist.covariance[35])
        # Use only the same valid RGB-D frames for both map variants.
        writer.writerow(result)
        raw.write(f'{t},{sec(m.header.stamp)+t0-1000},{x},{y},{yaw},{vx},{vy},{wz}\n')
        if (k+1)%100==0:print('fused',k+1,flush=True)
    (out/(prefix+'_summary.json')).write_text(json.dumps({'gyro_updates':used,'frames':len(rows),
        'max_state_alignment_dt_s':max(map(abs,timing)),
        'covariance_policy':'VO delta covariance / dt^2; floors: 0.03 m/s, 0.04 rad/s. Gyro: recorded covariance.',
        'gyro_bias_corrected':bias_corrected,'gyro_yaw_bias_rad_s':bias,
        'encoder_used':False,'acceleration_fused_as_velocity':False,
        'acceleration_fused':acceleration,
        'acceleration_used_for_gravity_and_stationarity':True},indent=2))
finally:
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=15)
    except subprocess.TimeoutExpired:p.kill();p.wait()
    node.destroy_node();rclpy.shutdown();log.close()
