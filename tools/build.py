import numpy as np,glob
U='/mnt/user-data/attachments/81f00755-4c71-507b-9d6c-ff1604dc1a75/';O='hexapod_sim/'
names={'mainbody_TOP':'body_top','mainbody_BOTTOM':'body_bottom','coxa_mirror':'coxa_mirror','-coxa.':'coxa','femur':'femur','tibia':'tibia','dummy_servo':'servo'}
for k,n in names.items():
    f=[f for f in glob.glob(U+'*') if k in f][0];d=open(f,'rb').read()
    assert len(d)==84+50*int.from_bytes(d[80:84],'little')
    open(O+f'meshes/{n}.stl','wb').write(b'binary stl'.ljust(80,b' ')+d[80:])
def rpy(R):
    if abs(R[2,0])>0.999999: return (np.arctan2(-R[1,2],R[1,1]),-np.sign(R[2,0])*np.pi/2,0.0)
    return (np.arctan2(R[2,1],R[2,2]),-np.arcsin(np.clip(R[2,0],-1,1)),np.arctan2(R[1,0],R[0,0]))
def f(v): return ' '.join(f'{x:.5g}' if abs(x)>1e-9 else '0' for x in v)
def org(p,r=(0,0,0),mm=True): return f'<origin xyz="{f(np.array(p)/(1000 if mm else 1))}" rpy="{f(r)}"/>'
def vis(m,p,r=(0,0,0),c='orange'):
    return f'    <visual>{org(p,r)}<geometry><mesh filename="MESH_DIR/{m}.stl" scale="0.001 0.001 0.001"/></geometry><material name="{c}"/></visual>\n'
def col(p,size,r=(0,0,0)): return f'    <collision>{org(p,r)}<geometry><box size="{f(np.array(size)/1000)}"/></geometry></collision>\n'
def inertial(m,c,s):
    x,y,z=np.array(s)/1000
    return f'    <inertial>{org(c)}<mass value="{m}"/><inertia ixx="{m*(y*y+z*z)/12:.3e}" iyy="{m*(x*x+z*z)/12:.3e}" izz="{m*(x*x+y*y)/12:.3e}" ixy="0" ixz="0" iyz="0"/></inertial>\n'
def link(n,body): return f'  <link name="{n}">\n{body}  </link>\n'
def joint(n,p,c,xyz,yaw,axis,lim):
    return f'''  <joint name="{n}" type="revolute"><parent link="{p}"/><child link="{c}"/>{org(xyz,(0,0,yaw))}<axis xyz="{axis}"/>
    <limit lower="{-lim}" upper="{lim}" effort="0.6" velocity="6.0"/><dynamics damping="0.01"/></joint>\n'''
out='<?xml version="1.0"?>\n<robot name="hexapod">\n  <material name="orange"><color rgba="0.95 0.5 0.1 1"/></material>\n  <material name="dark"><color rgba="0.15 0.15 0.18 1"/></material>\n'
H=np.pi/2
b=vis('body_bottom',(-77.915,64.21,-5),(H,0,0))+vis('body_top',(-77.915,64.21,36.4),(H,0,0))
b+=col((0,0,-2),(100,66,4))+col((0,0,39.4),(100,66,4))+inertial(0.35,(0,0,18),(130,90,40))
out+=link('base_link',b)
Rs=np.array([[0,0,1],[0,-1,0],[1,0,0]])   # servo -> coxa file
legs={'lf':(67.9,39.2,30),'lm':(0,54.2,90),'lr':(-67.9,39.2,150),'rf':(67.9,-39.2,-30),'rm':(0,-54.2,-90),'rr':(-67.9,-39.2,-150)}
for n,(x,y,a) in legs.items():
    left=n[0]=='l'; s=-1 if left else 1
    mesh,cy,piv=('coxa',-H,np.array([22,6.3,0])) if left else ('coxa_mirror',H,np.array([22,152.1,0]))
    Rc=np.array([[np.cos(cy),-np.sin(cy),0],[np.sin(cy),np.cos(cy),0],[0,0,1]])
    fp=np.array([8.5,22.9 if left else 135.5,16.05])
    c=vis(mesh,-Rc@piv,(0,0,cy))+vis('servo',(0,-s*5.05,7),(0,0,-s*H),'dark')
    c+=vis('servo',Rc@(fp-piv),rpy(Rc@Rs),'dark')+col((8,s*2,17),(28,24,30))+inertial(0.025,(8,s*2,17),(30,30,33))
    out+=joint(n+'_coxa_joint','base_link',n+'_coxa',(x,y,0),np.radians(a),'0 0 1',1.1)+link(n+'_coxa',c)
    fm=vis('femur',(-7.5,s*2,s*7.5),(np.pi if s>0 else 0,0,0))
    fm+=col((27.5,0,0),(50,4,10))+inertial(0.006,(27.5,0,0),(70,4,15))
    out+=joint(n+'_femur_joint',n+'_coxa',n+'_femur',(16.6,s*15.3,11),0,'0 1 0',1.4)+link(n+'_femur',fm)
    Rt=np.array([[0,0 ,0],[0,0,0],[-1,0,0]]);Rt[:,2]=(0,s,0);Rt[:,1]=np.cross(Rt[:,2],Rt[:,0])
    t=vis('tibia',(16,-2.5,14.35),(0,np.pi,0))+vis('servo',(0,-s*21,-5.05),rpy(Rt),'dark')
    t+=col((0,0,-40),(10,5,56))+inertial(0.018,(0,-s*5,-20),(16,20,60))
    out+=joint(n+'_tibia_joint',n+'_femur',n+'_tibia',(55,-s*7.8,0),0,'0 1 0',1.4)+link(n+'_tibia',t)
    out+=f'  <joint name="{n}_foot_joint" type="fixed"><parent link="{n}_tibia"/><child link="{n}_foot"/>{org((0,0,-72.6))}</joint>\n'
    out+=link(n+'_foot','    <collision><geometry><sphere radius="0.003"/></geometry></collision>\n'+inertial(0.001,(0,0,0),(6,6,6)))
    out+=f'  <gazebo reference="{n}_foot_joint"><preserveFixedJoint>false</preserveFixedJoint></gazebo>\n  <gazebo reference="{n}_tibia"><mu1>1.2</mu1><mu2>1.2</mu2></gazebo>\n'
for n in legs:
    for p in ('coxa','femur','tibia'):
        j=f'{n}_{p}_joint'
        out+=f'''  <gazebo><plugin filename="gz-sim-joint-position-controller-system" name="gz::sim::systems::JointPositionController">
    <joint_name>{j}</joint_name><topic>/hex/{j}</topic><use_velocity_commands>true</use_velocity_commands><p_gain>15</p_gain><cmd_max>6</cmd_max><cmd_min>-6</cmd_min></plugin></gazebo>\n'''
open(O+'hexapod.urdf','w').write(out+'</robot>\n')
