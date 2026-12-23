import rclpy,time,numpy as np
from rclpy.node import Node; from rclpy.qos import qos_profile_sensor_data as Q; from sensor_msgs.msg import Image,CameraInfo,Imu
rclpy.init(); n=Node("splat_grab"); L={}
for t,ty in (("/camera/image_raw",Image),("/camera/depth/image_raw",Image),("/camera/camera_info",CameraInfo),("/imu_raw",Imu)): n.create_subscription(ty,t,lambda m,t=t:L.setdefault(t,[]).append(m),Q)
t0=time.time()
while time.time()-t0<5: rclpy.spin_once(n,timeout_sec=.05)
print({k:len(v) for k,v in L.items()}); s=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
a=L["/camera/image_raw"][-3]; d=min(L["/camera/depth/image_raw"],key=lambda m:abs(s(m)-s(a))); print("dt",round(s(d)-s(a),4),d.encoding,d.width,d.height,d.header.frame_id)
D=np.stack([np.frombuffer(m.data,np.uint16).reshape(m.height,m.width) for m in L["/camera/depth/image_raw"][-15:]]); D=np.ma.masked_equal(D,0); z=np.ma.median(D,0).filled(0).astype(np.uint16)
im=np.frombuffer(a.data,np.uint8).reshape(a.height,a.width,3); g=np.mean([[m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z] for m in L["/imu_raw"]],0); print("depth valid",(z>0).mean().round(2),"imu g",g.round(2),"brightness",im.mean().round(1)); np.savez("/tmp/grab.npz",im=im,z=z,K=np.array(L["/camera/camera_info"][-1].k).reshape(3,3),g=g)
