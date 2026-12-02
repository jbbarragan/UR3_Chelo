"""R55: RTDE directo, moveJ punto a punto sin buffer de movimiento. Validacion geometrica secuencial; sin sincronizacion musical."""
import argparse
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parent
MAT = ROOT / 'trayectoria_home_verificada.mat'
SONG = ROOT / 'trayectoria_verificada.mat'
NAMES = ('UR3_DEDO', 'UR3_ARCO')  # arco, disco (montaje espejo)

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def load_path():
    require(MAT.is_file() and SONG.is_file(), 'Faltan los dos MAT originales de R43')
    d, song = loadmat(MAT), loadmat(SONG)
    for k in ('QB','QF','dt','Hcelda','beta_disco_deg'):
        require(k in d and k in song, 'Falta variable MAT: '+k)
        require(np.allclose(d[k],song[k],atol=1e-8,rtol=0) if k=='Hcelda' else np.array_equal(d[k],song[k]), 'MAT HOME no corresponde a cancion: '+k)
    for hkey,skey,tkey in [('QBhome','QB','QBtotal'),('QFhome','QF','QFtotal')]:
        home, orig, total = (np.asarray(d[k],dtype=float) for k in (hkey,skey,tkey))
        require(all(a.ndim==2 and a.shape[0]==6 and a.shape[1]>=2 and np.isfinite(a).all() for a in (home,orig,total)), 'MAT invalido: '+hkey)
        require(np.array_equal(home[:,-1],orig[:,0]), 'Union HOME/cancion invalida')
        require(np.array_equal(total,np.concatenate((home[:,:-1],orig),axis=1)), 'MAT total alterado')
    b,f = d['QBtotal'],d['QFtotal']
    require(b.shape==f.shape and d['QBhome'].shape==d['QFhome'].shape, 'Robots no sincronizados')
    dt=float(d['dt'].item()); h=np.asarray(d['Hcelda'],dtype=float)
    require(np.isfinite(dt) and dt>0 and h.shape==(4,4) and np.isfinite(h).all(), 'Tiempo o pose invalida')
    require(float(d['beta_disco_deg'].item())==75, 'Se esperaba contacto borde')
    return np.deg2rad(np.stack((b.T,f.T),axis=0)),dt,h,d['QBhome'].shape[1]-1


def pose_array(pose):
    return np.array([[pose[i,j] for j in range(4)] for i in range(4)], dtype=float)

def verify_pose(pose, expected, label):
    actual = pose_array(pose)
    if not np.allclose(actual, expected, atol=1e-4, rtol=0):
        print(label, '\nRoboDK:\n', actual, '\nEsperada:\n', expected)
        print('Diferencia de traslacion (mm):', actual[:3,3]-expected[:3,3])
        raise RuntimeError(label + ': pose distinta; volver a montar con el mismo MAT')

def preflight(q, dt, h):
    from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, ITEM_TYPE_FRAME, ITEM_TYPE_OBJECT, RUNMODE_SIMULATE
    rdk = Robolink()
    rdk.setRunMode(RUNMODE_SIMULATE)
    robots = [rdk.Item(n, ITEM_TYPE_ROBOT) for n in NAMES]
    frame = rdk.Item('CELDA_CHELO', ITEM_TYPE_FRAME)
    require(all(r.Valid() for r in robots) and frame.Valid(), 'Primero montar con MATLAB')
    verify_pose(frame.PoseAbs(), h, 'CELDA_CHELO')
    for r, x in zip(robots, (-400,600)):
        expected = np.eye(4); expected[:3,3] = [x,380,800]
        verify_pose(r.PoseAbs(), expected, 'Base '+r.Name())
    for n in ('CHELO_CUERPO','CHELO_DIAPASON','CHELO_CUERDAS','CHELO_DETALLES','ARCO_GEOMETRIA','DEDO_GEOMETRIA','MESA_TABLA','SUELO_CHELO','CHELO_PICA'):
        require(rdk.Item(n, ITEM_TYPE_OBJECT).Valid(), 'Falta objeto '+n)
    # TCP exactos del MATLAB final: arco Rz(-139), Z=130.4 mm; disco Z=69 mm.
    psi = np.deg2rad(-139.)
    tb = np.eye(4); tb[:3,:3] = [[np.cos(psi),-np.sin(psi),0],[np.sin(psi),np.cos(psi),0],[0,0,1]]; tb[2,3] = 130.4
    tf = np.eye(4); tf[2,3] = 69.
    for r, expected in zip(robots, (tb,tf)):
        verify_pose(r.PoseTool(), expected, 'TCP '+r.Name())
    # El mapa de pares de colision debe ser el del montaje MATLAB.
    rdk.setCollisionActive(1)
    old = [r.SimulatorJoints().list() for r in robots]
    try:
        rdk.Render(False)
        for k in range(q.shape[1]):
            if k%100==0 or k==q.shape[1]-1: print(f"Preflight: {k+1}/{q.shape[1]}",flush=True)
            prev = q[:,max(0,k-1),:]; target = q[:,k,:]
            n = max(1,int(np.ceil(np.max(np.abs(target-prev))/np.deg2rad(.5))))
            for j in range(1,n+1):
                sample = prev+(target-prev)*j/n
                for r, a in zip(robots, sample): r.setJoints(np.rad2deg(a).tolist())
                require(rdk.Collisions()==0, f'Colision simulada en muestra {k+1}, subpaso {j}')
    finally:
        for r,a in zip(robots,old): r.setJoints(a)
        rdk.Render(True)
    print('Preflight sin colisiones en el mapa activo. No certifica seguridad fisica.')

def state(r, label='Robot'):
    require(r.isConnected(), label + ': RTDE desconectado')
    mode, safety = r.getRobotMode(), r.getSafetyMode()
    require(mode==7 and safety==1, f'{label}: modo robot={mode}, seguridad={safety}; se requiere 7/1')
    a = np.asarray(r.getActualQ(),dtype=float)
    require(a.shape==(6,) and np.isfinite(a).all(), 'Telemetria invalida')
    return a


def sequential(actual, q):
    # Orden fijo: arco y luego disco; se comprueba la ruta realmente ordenada.
    points=[actual.copy()]; labels=['inicio']; active=[-1]
    for k in range(q.shape[1]):
        for i in range(2):
            x=points[-1].copy(); x[i]=q[i,k]
            if np.array_equal(x,points[-1]): continue
            points.append(x); labels.append('muestra %d, %s' % (k+1,NAMES[i])); active.append(i)
    return np.stack(points,axis=1),labels,active


def real(args,q,dt,h,n_home):
    from rtde_receive import RTDEReceiveInterface
    ips=(args.ip_arco,args.ip_disco)
    require(ips[0]!=ips[1],'IP duplicada')
    receivers=[]; controls=[]; moving=False
    def read():
        return np.stack([state(r,n) for r,n in zip(receivers,NAMES)])
    def stop():
        for c in controls:
            try: c.stopJ(.5)
            except Exception as e: print('Parada no confirmada:',e,flush=True)
    try:
        for ip in ips: receivers.append(RTDEReceiveInterface(ip))
        time.sleep(.5)
        actual=read(); home=q[:,0,:]
        for n,ip,a,b in zip(NAMES,ips,actual,home):
            print(n,ip,'actual grados:',np.round(np.rad2deg(a),3),'HOME:',np.round(np.rad2deg(b),3))
        if args.mode in ('check','montar'): return
        require(np.max(np.abs(actual-home))<=np.deg2rad(2),'Fuera de zona HOME (+/-2 grados); acercar manualmente bajo supervision')
        require(np.max(np.abs(q))<=2*np.pi,'Fuera de limites nominales')
        if args.mode=='home': requested=q[:,:1,:]
        elif args.mode=='posicionar': requested=q[:,:n_home+1,:]
        else: requested=q
        path,labels,active=sequential(actual,requested)
        print('Validando %d destinos secuenciales; no se supone simultaneidad.'%(path.shape[1]-1),flush=True)
        preflight(path,dt,h)
        if args.mode in ('planificar','home-preflight'): return
        require(args.confirmar_celda,'Se requiere --confirmar-celda')
        require(input('Celda despejada, parada fisica comun verificada. Escribe EJECUTAR SECUENCIAL: ').strip()=='EJECUTAR SECUENCIAL','Cancelado')
        from rtde_control import RTDEControlInterface
        for ip in ips:
            print('Control RTDE:',ip,flush=True); controls.append(RTDEControlInterface(ip))
        require(all(hasattr(c,'stopJ') and hasattr(c,'moveJ') for c in controls),'API RTDE sin moveJ/stopJ')
        require(all(hasattr(r,'getTimestamp') and hasattr(r,'getActualQd') for r in receivers),'API RTDE sin telemetria necesaria')
        require(np.max(np.abs(read()-actual))<=np.deg2rad(.05),'Postura inicial cambio; repetir validacion')
        tol=np.deg2rad(.05)
        for k in range(1,path.shape[1]):
            i=active[k]; other=1-i; target=path[:,k,:]; previous=path[:,k-1,:]
            measured=read()
            require(np.max(np.abs(measured-previous))<=tol,'Desviacion antes de movimiento: '+labels[k])
            # Velocidad conservadora, no pretende mantener el tempo del MAT.
            # Cada orden se ejecuta localmente, sin blend ni cola de destinos.
            v=min(.08,.16*args.home_speed) if k<=2 or args.mode=='home' or int(labels[k].split()[1].rstrip(','))<=n_home+1 else min(.12,4.8*args.speed)
            a=.10
            if k==1 or k%100==0: print('%d/%d %s'%(k,path.shape[1]-1,labels[k]),flush=True)
            moving=True
            require(controls[i].moveJ(target[i].tolist(),v,a,True),'moveJ rechazado: '+labels[k])
            deadline=time.monotonic()+max(5.,float(np.max(np.abs(target[i]-measured[i])))/v*3+3)
            stamps=[None,None]; fresh=[time.monotonic()]*2; stable=0
            while True:
                now=time.monotonic(); positions=read()
                require(np.max(np.abs(positions[other]-target[other]))<=tol,'El robot que debe estar quieto cambio de posicion')
                for j,r in enumerate(receivers):
                    stamp=float(r.getTimestamp())
                    if stamp!=stamps[j]: stamps[j]=stamp; fresh[j]=now
                    require(now-fresh[j]<.25,'Telemetria estancada: '+NAMES[j])
                # Supervisar que no se salga del segmento articular validado.
                delta=target[i]-previous[i]; denom=float(delta@delta)
                u=float(np.clip((positions[i]-previous[i])@delta/denom,0,1)) if denom>1e-16 else 0.
                require(np.max(np.abs(positions[i]-(previous[i]+u*delta)))<=np.deg2rad(.15),'Desviacion del segmento validado')
                qd=np.asarray(receivers[i].getActualQd(),dtype=float)
                require(qd.shape==(6,) and np.isfinite(qd).all(),'Velocidad real invalida')
                settled=np.max(np.abs(positions[i]-target[i]))<=tol and np.max(np.abs(qd))<.003
                stable=stable+1 if settled else 0
                if stable>=5: break
                require(now<deadline,'Destino no alcanzado: '+labels[k]); time.sleep(.05)
            moving=False
        print('Recorrido secuencial terminado. No se conserva el ritmo musical.')
    finally:
        if moving: stop()
        for c in controls:
            try: c.stopScript()
            except Exception as e: print('No se confirmo stopScript:',e)
            try: c.disconnect()
            except Exception: pass
        for r in receivers:
            try: r.disconnect()
            except Exception: pass


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--version',action='version',version='Chelo R55 - RTDE directo moveJ sin buffer')
    p.add_argument('mode',choices=['info','check','montar','home','planificar','home-preflight','posicionar','real'],nargs='?',default='info')
    p.add_argument('--ip-arco',default='192.168.3.75'); p.add_argument('--ip-disco',default='192.168.3.73')
    p.add_argument('--home-speed',type=float,default=.5); p.add_argument('--speed',type=float,default=.025)
    p.add_argument('--confirmar-celda',action='store_true')
    args=p.parse_args(); require(0<args.home_speed<=1 and 0<args.speed<=.25,'Factores invalidos')
    q,dt,h,n=load_path(); print('HOME: %d; cancion: %d; total: %d'%(n+1,q.shape[1]-n,q.shape[1]))
    if args.mode!='info': real(args,q,dt,h,n)

if __name__=='__main__': main()
