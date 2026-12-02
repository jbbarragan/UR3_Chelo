"""Modelos originales aproximados, mm; requiere numpy, matplotlib para vista."""
from pathlib import Path
import numpy as np, struct
P=Path(__file__).parent/'modelos'; P.mkdir(exist_ok=True)
def box(c,s):
 c=np.array(c); a=np.array(s)/2
 v=np.array([[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]])*a+c
 f=[[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]]
 return v[f]
def cylinder(a,b,r,n=16):
 a=np.array(a,dtype=float); b=np.array(b,dtype=float); d=b-a; d/=np.linalg.norm(d)
 u=np.cross(d,[1,0,0] if abs(d[0])<.8 else [0,1,0]);u/=np.linalg.norm(u);v=np.cross(d,u)
 ring=np.array([r*(np.cos(t)*u+np.sin(t)*v) for t in np.linspace(0,2*np.pi,n,endpoint=False)])
 A=ring+a;B=ring+b;faces=[]
 for i in range(n):
  j=(i+1)%n;faces += [[A[i],A[j],B[j]],[A[i],B[j],B[i]],[a,A[j],A[i]],[b,B[i],B[j]]]
 return np.array(faces)
def save(name,parts):
 tri=np.concatenate(parts).astype(float)
 with open(P/name,'wb') as f:
  f.write(b'Original simplified cello, units mm'.ljust(80,b' ')); f.write(struct.pack('<I',len(tri)))
  for t in tri:
   n=np.cross(t[1]-t[0],t[2]-t[0]);n/=max(np.linalg.norm(n),1e-12)
   f.write(struct.pack('<12fH',*n,*t.flatten(),0))
 return tri
# Silueta simetrica con cintura y dos lobulos; caja de 720 mm de largo.
z=np.array([120,140,190,270,350,410,450,510,560,610,660,730,790,825,840])
w=np.array([35,115,190,220,210,170,115,110,145,175,180,155,110,60,25])
outline=np.array(list(zip(w,z))+list(zip(-w[::-1],z[::-1])))
front=np.column_stack((outline[:,0],np.full(len(outline),70),outline[:,1]));back=front.copy();back[:,1]=-60
faces=[]
for i in range(len(front)):
 j=(i+1)%len(front)
 faces += [[front[i],front[j],back[j]],[front[i],back[j],back[i]],[[0,70,480],front[j],front[i]],[[0,-60,480],back[i],back[j]]]
body=save('chelo_cuerpo.stl',[np.array(faces)])
neck=save('chelo_diapason.stl',[box([0,65,865],[48,28,470]),box([0,45,1135],[55,50,100])])
strings=save('chelo_cuerdas.stl',[cylinder([x,115-(x+6)**2/100,410],[x,85,1100],.65) for x in [-18,-6,6,18]])
details=save('chelo_detalles.stl',[box([0,87,410],[85,34,10]),box([0,77,245],[65,14,140]),cylinder([0,0,0],[0,0,120],5)]+[cylinder([-55,45,z],[55,45,z],5) for z in [1110,1150]])
# Herramientas en coordenadas TCP; eje z de herramienta apunta al chelo.
save('arco.stl',[box([-285,12,-8],[630,7,7]),box([-285,0,0],[630,2,1]),box([0,6,-5],[25,18,14]),cylinder([0,0,-100],[0,0,-12],7),box([-595,6,-4],[10,15,10])])
save('dedo.stl',[cylinder([0,0,-100],[0,0,-12],7),cylinder([0,0,-12],[0,0,0],3)])
save('chelo_completo.stl',[body,neck,strings,details])
# Vista frontal exacta del modelo, sin robots ficticios.
import matplotlib;matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
fig=plt.figure(figsize=(7,9));ax=fig.add_subplot(111,projection='3d')
for t,col in [(body,'#9c5326'),(neck,'#202124'),(strings,'#d4d8db'),(details,'#60321d')]:
 ax.add_collection3d(Poly3DCollection(t,facecolor=col,edgecolor='none'))
ax.set(xlim=(-400,400),ylim=(-300,300),zlim=(0,1220),xlabel='X (mm)',ylabel='Y (mm)',zlabel='Z (mm)')
ax.set_box_aspect([800,600,1220]);ax.view_init(elev=14,azim=70)
ax.set_title('Chelo simplificado para RoboDK · milímetros')
fig.tight_layout();fig.savefig(Path(__file__).parent/'vista_chelo.png',dpi=150)
print('STL generados:',len(list(P.glob('*.stl'))))
