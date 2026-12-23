import rclpy,time; from rclpy.node import Node; from rclpy.qos import QoSProfile,DurabilityPolicy; from nav_msgs.msg import Path; from sensor_msgs.msg import PointCloud2; from visualization_msgs.msg import MarkerArray; from tf2_msgs.msg import TFMessage
rclpy.init(); n=Node('viz_check'); L={}
for t,ty in(('/splat_nav/room',PointCloud2),('/splat_nav/path',Path),('/splat_nav/trail',Path),('/splat_nav/markers',MarkerArray),('/tf',TFMessage)): n.create_subscription(ty,t,lambda m,t=t:L.setdefault(t,[]).append(m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL) if 'room' in t else 5)
t0=time.time()
while time.time()-t0<16: rclpy.spin_once(n,timeout_sec=.1)
print({k:len(v) for k,v in L.items()},'room pts',L['/splat_nav/room'][0].width if '/splat_nav/room' in L else 0,'path pts',len(L['/splat_nav/path'][-1].poses) if '/splat_nav/path' in L else 0,'markers',len(L['/splat_nav/markers'][-1].markers) if '/splat_nav/markers' in L else 0,'tf',[(x.header.frame_id,x.child_frame_id) for x in L['/tf'][-1].transforms] if '/tf' in L else None)
