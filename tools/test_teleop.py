import sys,types,math,numpy as np,xml.etree.ElementTree as ET
for m in ['rclpy','rclpy.node','std_msgs','std_msgs.msg']: sys.modules[m]=types.ModuleType(m)
sys.modules['rclpy.node'].Node=object;sys.modules['std_msgs.msg'].Float64=None
sys.path.insert(0,'hexapod_sim');import teleop,walk
# 1. key parsing
assert teleop.parse_keys('wW \x1b[A\x1b[Dq+-')==['w','w',' ','w','a','q','+','-'],teleop.parse_keys('wW \x1b[A\x1b[Dq+-')
# 2. URDF forward kinematics
def T(e):
    o=e.find('origin');M=np.eye(4)
    if o is None:return M
    r,p,y=map(float,o.get('rpy').split());Rx=np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]]);Ry=np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]]);Rz=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
    M[:3,:3]=Rz@Ry@Rx;M[:3,3]=list(map(float,o.get('xyz').split()));return M
x=ET.parse('hexapod_sim/hexapod.urdf').getroot();J=x.findall('joint')
lim={j.get('name'):float(j.find('limit').get('upper')) for j in J if j.find('limit') is not None}
def feet(q):
    W={'base_link':np.eye(4)}
    for j in J:
        M=T(j);a=j.find('axis')
        if a is not None:
            v=q[j.get('name')];R=np.eye(4);c,s=np.cos(v),np.sin(v)
            if a.get('xyz')=='0 0 1':R[:2,:2]=[[c,-s],[s,c]]
            else:R[np.ix_([0,2],[0,2])]=[[c,s],[-s,c]]
            M=M@R
        W[j.find('child').get('link')]=W[j.find('parent').get('link')]@M
    return {l:W[l+'_foot'][:3,3]*1000 for l in walk.LEG_YAW}
for key in 'wsad':
    g=teleop.Gait();g.key(key);g.key(' ');assert g.on
    worst=0;zs=[];mv={l:[] for l in walk.LEG_YAW}
    for i in range(600):   # 12 s at 50 Hz
        out=g.step(0.02)
        q={f'{l}_{p}_joint':v for l,a in out.items() for p,v in zip(('coxa','femur','tibia'),a)}
        for n,v in q.items():
            assert not math.isnan(v),n
            worst=max(worst,abs(v)/lim[n])
        if i>300:
            F=feet(q)
            for l,p in F.items(): mv[l].append(p)
    # net motion of each foot in body frame during stance: check feet lowest z ~ constant, and span direction
    span={l:np.ptp(np.array(v),axis=0).round(0) for l,v in mv.items()}
    zmin=min(np.array(v)[:,2].min() for v in mv.values()); zmax_low=max(np.array(v)[:,2].min() for v in mv.values())
    print(key,'worst joint use %.0f%% of limit'%(worst*100),'| lowest foot z per leg spread %.1f mm'%(zmax_low-zmin),'| lf foot travel (x,y,z) mm',span['lf'],'| lm',span['lm'])
# 3. off switch brings everything to neutral
g=teleop.Gait();g.key('w');g.key(' ')
for _ in range(200):g.step(0.02)
g.key(' ')
for _ in range(200):o=g.step(0.02)
n=walk.ik(walk.REACH,0,teleop.HEIGHT)
print('OFF -> neutral pose reached:',all(np.allclose(o[l],n,atol=1e-3) for l in o),'| status:',g.status())
