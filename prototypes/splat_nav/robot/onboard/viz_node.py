#!/usr/bin/env python3
"""Foxglove view of the splat-map drive. Display only: publishes under /splat_nav and the transform splat_map->base_footprint."""
import json,os,struct,numpy as np,rclpy; from rclpy.node import Node; from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String; from nav_msgs.msg import Path; from geometry_msgs.msg import PoseStamped,TransformStamped,Point; from sensor_msgs.msg import PointCloud2,PointField; from visualization_msgs.msg import Marker,MarkerArray; from tf2_ros import TransformBroadcaster
F='splat_map'; lat=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
class Viz(Node):
    def __init__(s):
        super().__init__('splat_viz'); s.br=TransformBroadcaster(s); s.room=s.create_publisher(PointCloud2,'/splat_nav/room',lat); s.pp=s.create_publisher(Path,'/splat_nav/path',1); s.tr=s.create_publisher(Path,'/splat_nav/trail',1); s.mk=s.create_publisher(MarkerArray,'/splat_nav/markers',1); s.trail=[]; s.x=None; s.q={}
        s.create_subscription(String,'/splat_nav/state',s.on_s,5); s.create_subscription(String,'/splat_nav/viz',s.on_v,2); s.create_timer(.1,s.tf); s.create_timer(10.,s.pub_room); s.pub_room()
    def now(s): return s.get_clock().now().to_msg()
    def pub_room(s):
        z=np.load(os.path.dirname(os.path.abspath(__file__))+'/room.npz'); X,C=z['X'],z['C'].astype(np.uint32); a=np.empty(len(X),[('x','<f4'),('y','<f4'),('z','<f4'),('rgb','<u4')]); a['x'],a['y'],a['z']=X.T; a['rgb']=0xff000000|(C[:,0]<<16)|(C[:,1]<<8)|C[:,2]; m=PointCloud2(); m.header.frame_id=F; m.header.stamp=s.now(); m.height=1; m.width=len(X); m.fields=[PointField(name=n,offset=4*i,datatype=7 if i<3 else 6,count=1) for i,n in enumerate(('x','y','z','rgb'))]; m.point_step=16; m.row_step=16*len(X); m.is_dense=True; m.data=a.tobytes(); s.room.publish(m)
    def tf(s):
        if s.x is None: return
        t=TransformStamped(); t.header.stamp=s.now(); t.header.frame_id=F; t.child_frame_id='base_footprint'; t.transform.translation.x,t.transform.translation.y=s.x[0],s.x[1]; t.transform.rotation.z,t.transform.rotation.w=float(np.sin(s.x[2]/2)),float(np.cos(s.x[2]/2)); s.br.sendTransform(t)
    def path(s,P,z):
        m=Path(); m.header.frame_id=F; m.header.stamp=s.now()
        for p in P: q=PoseStamped(); q.header=m.header; q.pose.position.x,q.pose.position.y,q.pose.position.z=float(p[0]),float(p[1]),z; q.pose.orientation.w=1.; m.poses.append(q)
        return m
    def on_s(s,m):
        s.q=json.loads(m.data)
        if s.q['pose']:
            s.x=s.q['pose']
            if not s.trail or np.hypot(s.x[0]-s.trail[-1][0],s.x[1]-s.trail[-1][1])>.02: s.trail.append(s.x[:2])
    def mark(s,i,ty,sc,c,p=None,pts=None,text=''):
        m=Marker(); m.header.frame_id=F; m.header.stamp=s.now(); m.ns='nav'; m.id=i; m.type=ty; m.action=0; m.scale.x,m.scale.y,m.scale.z=map(float,sc); m.color.r,m.color.g,m.color.b,m.color.a=map(float,c); m.pose.orientation.w=1.
        if p is not None: m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,p)
        if pts is not None: m.points=[Point(x=float(a),y=float(b),z=.06) for a,b in pts]
        m.text=text; return m
    def on_v(s,m):
        v=json.loads(m.data); s.pp.publish(s.path(v['path'],.03)); s.tr.publish(s.path(s.trail,.02)); M=[s.mark(1,Marker.SPHERE,(.15,.15,.15),(0,1,.3,.8),(*v['goal'],.08)),s.mark(2,Marker.CYLINDER,(.25,.25,.15),(1,0,1,.6),(*v['face'],.08))]
        if v['obst']: M.append(s.mark(3,Marker.CUBE_LIST,(.04,.04,.12),(1,.15,.1,.9),pts=v['obst']))
        else: d=s.mark(3,Marker.CUBE_LIST,(1,1,1),(0,0,0,0)); d.action=2; M.append(d)
        if v['home']: M.append(s.mark(4,Marker.CYLINDER,(.3,.3,.01),(.2,.5,1,.7),(v['home'][0],v['home'][1],.01)))
        if s.x: M.append(s.mark(5,Marker.TEXT_VIEW_FACING,(.1,.1,.1),(1,1,1,1),(s.x[0],s.x[1],.45),text=f"{s.q.get('state')} {s.q.get('why','')}"))
        s.mk.publish(MarkerArray(markers=M))
rclpy.init(); rclpy.spin(Viz())
