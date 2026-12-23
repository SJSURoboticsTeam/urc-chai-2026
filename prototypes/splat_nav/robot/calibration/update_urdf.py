"""Writes the measured sensor mounts (mounts.json) into a robot.urdf.xacro. usage: update_urdf.py robot.urdf.xacro"""
import json,os,re,sys
m=json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)),'mounts.json'))); f=sys.argv[1]; t=open(f).read(); s=lambda v:' '.join('%g'%x for x in v)
def joint(t,name,xyz,rpy,note):
    i=t.index(f'<joint name="{name}" type="fixed">'); j=t.index('</joint>',i); b=t[i:j]; b=re.sub(r'<!--.*?-->\s*','',b,flags=re.S); n,k=re.subn(r'<origin xyz="[^"]*" rpy="[^"]*"/>',f'<!-- {note} -->\n    <origin xyz="{s(xyz)}" rpy="{s(rpy)}"/>',b); assert k==1; return t[:i]+n+t[j:]
t=joint(t,'lidar_joint',m['lidar_xyz'],m['lidar_rpy'],'Measured 2026-12-22 by ICP of L2 scans at four poses against the phone-LiDAR room map\n         (held-out poses within 3 cm, 0.6 deg). +x is the sensor side. The L2 also reads ranges\n         about 11.5 cm long; that is a range error, not part of this transform.')
t=joint(t,'camera_joint',m['camera_xyz'],m['camera_rpy'],'Measured 2026-12-22 for the colour imager, height by ruler and floor plane, x/y from the\n         turn pivot (about 2 cm), pitch/roll from the floor plane.')
import xml.dom.minidom as X  # the launch parses the URDF as YAML: a colon in a comment breaks it
assert not re.search(r':\s', ' '.join(re.findall(r'<!--.*?-->', t, flags=re.S))), 'colon in a comment'
X.parseString(t.encode()); open(f,'w').write(t)
