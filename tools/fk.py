import numpy as np,matplotlib,importlib.util,sys,types,math;matplotlib.use('Agg')
import matplotlib.pyplot as plt,xml.etree.ElementTree as ET
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
for m in ['rclpy','rclpy.node','std_msgs','std_msgs.msg']: sys.modules[m]=types.ModuleType(m)
sys.modules['rclpy.node'].Node=object;sys.modules['std_msgs.msg'].Float64=None
sys.path.insert(0,'hexapod_sim');import walk
def T(e):
    o=e.find('origin');M=np.eye(4)
    if o is None: return M
    r,p,y=map(float,o.get('rpy').split())
    Rx=np.array([[1,0,0],[0,np.cos(r),-np.sin(r)],[0,np.sin(r),np.cos(r)]]);Ry=np.array([[np.cos(p),0,np.sin(p)],[0,1,0],[-np.sin(p),0,np.cos(p)]]);Rz=np.array([[np.cos(y),-np.sin(y),0],[np.sin(y),np.cos(y),0],[0,0,1]])
    M[:3,:3]=Rz@Ry@Rx;M[:3,3]=list(map(float,o.get('xyz').split()));return M
x=ET.parse('hexapod_sim/hexapod.urdf').getroot();links={l.get('name'):l for l in x.findall('link')}
q={}
for l in walk.LEG_YAW:
    for p,v in zip(['coxa','femur','tibia'],walk.ik(walk.REACH,0,walk.HEIGHT)): q[f'{l}_{p}_joint']=v
W={'base_link':np.eye(4)}
for j in x.findall('joint'):
    M=T(j);a=j.find('axis')
    if a is not None:
        v=q[j.get('name')];R=np.eye(4);c,s=np.cos(v),np.sin(v)
        if a.get('xyz')=='0 0 1': R[:2,:2]=[[c,-s],[s,c]]
        else: R[np.ix_([0,2],[0,2])]=[[c,s],[-s,c]]
        M=M@R
    W[j.find('child').get('link')]=W[j.find('parent').get('link')]@M
for l in walk.LEG_YAW: print(l,(W[l+'_foot'][:3,3]*1000).round(1))
tr=[];cl=[]
for n,l in links.items():
    for v in l.findall('visual'):
        d=open('hexapod_sim/meshes/'+v.find('.//mesh').get('filename').split('/')[1],'rb').read()
        p=np.frombuffer(d[84:],dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])['v'].reshape(-1,3)/1000
        M=W[n]@T(v);p=(p@M[:3,:3].T+M[:3,3]).reshape(-1,3,3);tr+=list(p)
        base=np.array([.95,.5,.1]) if v.find('material').get('name')=='orange' else np.array([.25,.25,.3])
        nn=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0]);nn/=np.linalg.norm(nn,axis=1)[:,None]+1e-15
        cl+=list(base*(.4+.6*np.abs(nn@[.3,.4,.86]))[:,None])
fig=plt.figure(figsize=(15,5))
for i,(el,az) in enumerate([(35,-50),(90,-90),(0,0)]):
    ax=fig.add_subplot(1,3,i+1,projection='3d',proj_type='ortho');ax.add_collection3d(Poly3DCollection(tr,facecolors=cl))
    ax.set_xlim(-.16,.16);ax.set_ylim(-.16,.16);ax.set_zlim(-.15,.17);ax.view_init(el,az);ax.set_box_aspect((1,1,1),zoom=1.35);ax.axis('off');ax.set_title(['3D','top','front'][i])
plt.tight_layout();plt.savefig('preview.png',dpi=130)
