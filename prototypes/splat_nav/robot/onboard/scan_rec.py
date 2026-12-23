import rclpy,sys,time,signal,numpy as np; from rclpy.node import Node; from rclpy.qos import qos_profile_sensor_data as Q; from sensor_msgs.msg import PointCloud2; from sensor_msgs_py import point_cloud2 as pc2
rclpy.init(); n=Node('splat_scan_rec'); R=[]; go=[1]; last=[0]
def cb(m):
    t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    if t-last[0]<.25 or len(R)>1500: return
    last[0]=t; a=pc2.read_points(m,('x','y','z','time'),skip_nans=True); R.append((t,np.stack([a['x'],a['y'],a['z'],a['time']],1).astype(np.float32)))
n.create_subscription(PointCloud2,'/lidar/points_raw',cb,Q)
for s in(signal.SIGINT,signal.SIGTERM,signal.SIGHUP): signal.signal(s,lambda *_:go.clear())
t0=time.time()
while go and time.time()-t0<float(sys.argv[1]): rclpy.spin_once(n,timeout_sec=.1)
np.savez('/tmp/splat_scans.npz',t=np.array([r[0] for r in R]),n=np.array([len(r[1]) for r in R]),P=np.concatenate([r[1] for r in R]) if R else np.zeros((0,4))); print('scans',len(R))
