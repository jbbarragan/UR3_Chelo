import hashlib
import itertools
import json
import time
from pathlib import Path
import numpy as np
from robodk.robolink import Robolink
from cinematica import Cinematica, array, disco, quintico

NOTAS = np.array([[0,.5],[74,.5],[74,.5],[73,.5],[72,.5],[71,.5],[70,.5],
                  [69,.5],[69,1.5],[0,.5],[0,.5],[69,.5],[69,.5],[68,.5],
                  [67,.5],[66,.5],[65,.5],[64,.5],[64,2.]])


def referencias(cfg):
    edges = np.floor(np.r_[0, np.cumsum(NOTAS[:,1]*60/cfg['bpm'])]/cfg['dt_plan_s']+.5).astype(int)
    semi = NOTAS[:,0]-62; rest = NOTAS[:,0] == 0
    semi[rest] = np.nan
    first = np.flatnonzero(~rest)[0]; semi[:first] = semi[first]
    for k in range(first+1, len(semi)):
        if np.isnan(semi[k]): semi[k] = semi[k-1]
    z_of = lambda s: 1100-690*(1-2**(-max(s,2)/12))
    B, F, phases = [], [], []
    last_z, xcur, direction = z_of(semi[0]), -260., -1
    rot = np.diag([-1.,1.,-1.])
    ang = np.deg2rad(cfg['giro_arco_deg'])
    rx = np.array([[1,0,0],[0,np.cos(ang),-np.sin(ang)],[0,np.sin(ang),np.cos(ang)]])
    for n,s in enumerate(semi):
        count = edges[n+1]-edges[n]
        if count < 4: raise ValueError('BPM demasiado alto para dt')
        new_z = z_of(s); xend = xcur if rest[n] else xcur+direction*80
        split = int(np.ceil(.3*(count-1)))
        phases += [(int(edges[n]), int(edges[n]+split+1)),
                   (int(edges[n]+split), int(edges[n+1]))]
        for j in range(count):
            u=(.3*j/split) if j<=split else .3+.7*(j-split)/(count-1-split)
            f=min(u/.3,1.)
            before_free = n==0 or rest[max(0,n-1)]
            free = rest[n]
            if f<1/3:
                z=last_z; lift=10*(before_free+(1-before_free)*quintico(3*f))
            elif f<2/3:
                z=last_z+(new_z-last_z)*quintico(3*f-1); lift=10
            else:
                z=new_z; lift=10*(1-(1-free)*quintico(3*f-2))
            y_contact=80.5; gap=max(0,115-30*(z-410)/690-y_contact)+10
            F.append(disco([-6,y_contact+gap*lift/10,z],cfg['beta_disco_deg'],cfg['azimut_disco_deg']))
            v=np.clip((u-.3)/.7,0,1)
            retreat=8*quintico(2*f) if f<.5 else 8*(1-quintico(2*f-1))
            h=np.eye(4); h[:3,:3]=rot@rx
            h[:3,3]=[xcur+(xend-xcur)*quintico(v)-(cfg['agarre_mm']-260),
                        115-30*(440-410)/690+retreat,440]
            B.append(h)
        last_z=new_z; xcur=xend
        if not rest[n]: direction=-direction
    return np.array(B),np.array(F),np.array(phases)


def connect(cfg):
    rdk=Robolink(); rdk.setRunMode(1)
    robots=[rdk.Item(cfg['robots'][r]['nombre_rdk'],2) for r in ('arco','dedo')]
    if not all(r.Valid() for r in robots):
        raise RuntimeError('Abre la estación de chelo que ya funciona; revisa nombre_rdk en config.json')
    required=['CELDA_CHELO','TCP_ARCO','TCP_DEDO','MESA_TABLA','CHELO_CUERPO',
              'CHELO_DIAPASON','CHELO_CUERDAS','CHELO_DETALLES','ARCO_GEOMETRIA',
              'DEDO_GEOMETRIA','SUELO_CHELO','CUBO_APOYO_CHELO']
    if any(not rdk.Item(name).Valid() for name in required):
        raise RuntimeError('La estación debe incluir chelo, mesa, disco, arco, suelo y cubo del montaje aceptado.')
    bases=[array(r.PoseAbs()) for r in robots]
    if abs(np.linalg.norm(bases[0][:3,3]-bases[1][:3,3])-1000)>.1:
        raise RuntimeError('Separación de bases distinta de 1000 mm')
    if abs(bases[0][2,3]-bases[1][2,3])>.1:
        raise RuntimeError('Bases a distinta altura')
    rdk.setCollisionActive(1)
    return rdk,robots


def signature(rdk,robots,cfg):
    rows=[]
    for item in rdk.ItemList():
        typ=item.Type()
        if typ not in (1,2,3,4,5): continue
        H=item.PoseAbs() if typ==2 else item.PoseTool() if typ==4 else item.Pose()
        row=[item.item,item.Name(),typ,item.Parent().item,np.round(array(H),7).tolist()]
        if typ==2:
            lo,hi,joint_type=item.JointLimits()
            row += [[lo.list(),hi.list(),joint_type],array(item.SolveFK([0]*6)).tolist(),array(item.PoseTool()).tolist()]
            if item not in robots: row.append(item.Joints().list())
        if typ==5: row.append(array(item.GeometryPose()).tolist())
        rows.append(row)
    h=hashlib.sha256(json.dumps([cfg,rows],sort_keys=True).encode())
    for p in sorted(Path(__file__).parent.glob('*.py')): h.update(p.read_bytes())
    for directory in ('carpeta_stl','carpeta_modelos'):
        for p in sorted(Path(cfg[directory]).rglob('*.stl')): h.update(p.read_bytes())
    return h.hexdigest()


def check_pair(rdk,robots,b,f):
    robots[0].setJoints(np.asarray(b).tolist()); robots[1].setJoints(np.asarray(f).tolist())
    rdk.Update()
    if rdk.Collisions():
        names=', '.join(i.Name() for i in rdk.CollisionItems())
        raise ValueError('Colisión: '+names)


def validate(rdk,robots,B,F):
    last=time.monotonic()
    for k in range(len(B)):
        a=max(0,k-1)
        count=max(1,int(np.ceil(np.max(np.abs(np.r_[B[k]-B[a],F[k]-F[a]])))))
        for u in np.linspace(0,1,count+1)[1:]:
            check_pair(rdk,robots,B[a]+u*(B[k]-B[a]),F[a]+u*(F[k]-F[a]))
        if time.monotonic()-last>5:
            print(f'Validando {k+1}/{len(B)}',flush=True);last=time.monotonic()


def plan(cfg,cache):
    rdk,robots=connect(cfg); previous=[np.array(r.Joints().list()) for r in robots]
    hcell=array(rdk.Item('CELDA_CHELO',3).PoseAbs())
    B,F,phases=referencias(cfg)
    transforms=[]
    for robot,local in zip(robots,(B,F)):
        base=np.linalg.inv(array(robot.PoseAbs()));tool=np.linalg.inv(array(robot.PoseTool()))
        transforms.append(np.array([base@hcell@h@tool for h in local]))
    models=[Cinematica(r) for r in robots]
    candidates=[m.candidates(H[0],q) for m,H,q in zip(models,transforms,previous)]
    if not all(candidates): raise RuntimeError('Sin IK inicial: revisa agarre/giro/azimut del montaje aceptado.')
    rdk.Render(False); start=time.monotonic(); accepted=None
    try:
        for pair in itertools.product(*candidates):
            paths=[[],[]]; q=[v.copy() for v in pair]
            try:
                for k in range(len(B)):
                    old=[v.copy() for v in q]
                    if k:
                        q=[m.solve(H[k],v) for m,H,v in zip(models,transforms,q)]
                    steps=max(1,int(np.ceil(np.max(np.abs(np.r_[q[0]-old[0],q[1]-old[1]])))))
                    for u in np.linspace(0,1,steps+1)[1:]:
                        check_pair(rdk,robots,old[0]+u*(q[0]-old[0]),old[1]+u*(q[1]-old[1]))
                    for path,v in zip(paths,q): path.append(v.copy())
                    if time.monotonic()-start>5:
                        print(f'Planificando muestra {k+1}/{len(B)}',flush=True);start=time.monotonic()
                accepted=paths;break
            except ValueError as exc:
                print(str(exc),flush=True)
        if accepted is None: raise RuntimeError('Ninguna rama válida; no se reproduce.')
        np.savez_compressed(cache,B=accepted[0],F=accepted[1],phases=phases,
                            dt=cfg['dt_plan_s'],signature=signature(rdk,robots,cfg))
        print('Plan validado y guardado.')
    finally:
        for r,q in zip(robots,previous): r.setJoints(q.tolist())
        rdk.Render(True)


def load_plan(cfg,cache):
    rdk,robots=connect(cfg)
    with np.load(cache,allow_pickle=False) as data: result={k:data[k] for k in data.files}
    if str(result['signature'])!=signature(rdk,robots,cfg):
        raise RuntimeError('La configuración/escena cambió. Ejecuta montar de nuevo.')
    return rdk,robots,result


def simulate(cfg,cache):
    rdk,robots,data=load_plan(cfg,cache); B,F=data['B'],data['F'];dt=float(data['dt'])
    for k in range(len(B)):
        started=time.monotonic(); old=[r.Joints().list() for r in robots]
        try: check_pair(rdk,robots,B[k],F[k])
        except Exception:
            for r,q in zip(robots,old): r.setJoints(q)
            raise
        time.sleep(max(0,dt-(time.monotonic()-started)))
    print('Finalizado; tocar reutiliza el plan.')
