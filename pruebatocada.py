"""Reproducción fija de dos UR3. Python 3.8+; RTDE 1.4.4. No IK ni planificación."""
import argparse
import hashlib
import json
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parent
MAT = ROOT / 'trayectoria_verificada.mat'
CERT = ROOT / 'chelo_final_preflight.json'
NAMES = ('UR3_DEDO', 'UR3_ARCO')  # arco, disco (montaje espejo)

def require(condition, message):
    if not condition:
        raise RuntimeError(message)

def load_path():
    d = loadmat(MAT)
    b, f = (np.array(d[k], dtype=float, copy=True) for k in ('QB','QF'))
    require(b.ndim == 2 and b.shape == f.shape and b.shape[0] == 6 and b.shape[1] >= 2, 'MAT: dimensiones incorrectas')
    # Modelo final final: QB y QF se leen literalmente, sin offsets articulares.
    dt = float(d['dt'].item())
    require(np.isfinite(dt) and dt > 0 and np.isfinite(b).all() and np.isfinite(f).all(), 'Datos no finitos')
    require(float(d['beta_disco_deg'].item()) == 75, 'Se esperaba contacto borde (75 grados)')
    h = np.asarray(d['Hcelda'], dtype=float)
    require(h.shape == (4,4) and np.isfinite(h).all(), 'Hcelda inválida')
    return np.deg2rad(np.stack((b.T,f.T), axis=0)), dt, h

def digest(q, dt, h):
    return hashlib.sha256(q.tobytes()+np.array(dt).tobytes()+h.tobytes()).hexdigest()

def preflight(q, dt, h):
    from robodk.robolink import Robolink, ITEM_TYPE_ROBOT, ITEM_TYPE_FRAME, ITEM_TYPE_OBJECT, RUNMODE_SIMULATE
    rdk = Robolink()
    rdk.setRunMode(RUNMODE_SIMULATE)
    robots = [rdk.Item(n, ITEM_TYPE_ROBOT) for n in NAMES]
    frame = rdk.Item('CELDA_CHELO', ITEM_TYPE_FRAME)
    require(all(r.Valid() for r in robots) and frame.Valid(), 'Primero montar con MATLAB')
    require(np.allclose(np.array(frame.PoseAbs().tolist()), h, atol=1e-4), 'Pose del chelo distinta al MAT')
    for r, x in zip(robots, (-400,600)):
        expected = np.eye(4); expected[:3,3] = [x,380,800]
        require(np.allclose(np.array(r.PoseAbs().tolist()), expected, atol=1e-4), 'Base distinta: '+r.Name())
    for n in ('CHELO_CUERPO','CHELO_DIAPASON','CHELO_CUERDAS','CHELO_DETALLES','ARCO_GEOMETRIA','DEDO_GEOMETRIA','MESA_TABLA','SUELO_CHELO','CHELO_PICA'):
        require(rdk.Item(n, ITEM_TYPE_OBJECT).Valid(), 'Falta objeto '+n)
    # TCP exactos del MATLAB final: arco Rz(-139°), Z=130.4 mm; disco Z=69 mm.
    psi = np.deg2rad(-139.)
    tb = np.eye(4); tb[:3,:3] = [[np.cos(psi),-np.sin(psi),0],[np.sin(psi),np.cos(psi),0],[0,0,1]]; tb[2,3] = 130.4
    tf = np.eye(4); tf[2,3] = 69.
    for r, expected in zip(robots, (tb,tf)):
        require(np.allclose(np.array(r.PoseTool().tolist()), expected, atol=1e-4, rtol=0), 'TCP distinto: '+r.Name())
    # El mapa de pares de colisión debe ser el del montaje MATLAB.
    rdk.setCollisionActive(1)
    old = [r.Joints().list() for r in robots]
    CERT.unlink(missing_ok=True)
    try:
        rdk.Render(False)
        for k in range(q.shape[1]):
            prev = q[:,max(0,k-1),:]; target = q[:,k,:]
            n = max(1,int(np.ceil(np.max(np.abs(target-prev))/np.deg2rad(.5))))
            for j in range(1,n+1):
                sample = prev+(target-prev)*j/n
                for r, a in zip(robots, sample): r.setJoints(np.rad2deg(a).tolist())
                require(rdk.Collisions()==0, f'Colisión simulada en muestra {k+1}, subpaso {j}')
    finally:
        for r,a in zip(robots,old): r.setJoints(a)
        rdk.Render(True)
    CERT.write_text(json.dumps({'digest':digest(q,dt,h)},indent=2))
    print('Preflight sin colisiones en el mapa activo. No certifica seguridad física.')

def state(r):
    require(r.isConnected() and r.getRobotMode()==7 and r.getSafetyMode()==1, 'Robot desconectado o fuera de modo normal/running')
    a = np.asarray(r.getActualQ(),dtype=float)
    require(a.shape==(6,) and np.isfinite(a).all(), 'Telemetría inválida')
    return a

def real(args,q,dt,h):
    from rtde_receive import RTDEReceiveInterface
    require(args.ip_arco and args.ip_disco and args.ip_arco!=args.ip_disco, 'Indicar dos IP distintas')
    ips = (args.ip_arco,args.ip_disco)
    receivers=[]; controls=[]
    try:
        for ip in ips: receivers.append(RTDEReceiveInterface(ip))
        if args.mode == 'check':
            for n, ip, r, target in zip(NAMES, ips, receivers, q[:,0,:]):
                require(r.isConnected(), 'Sin conexión: '+ip)
                a = np.asarray(r.getActualQ(), dtype=float)
                require(a.shape == (6,) and np.isfinite(a).all(), 'Telemetría inválida: '+ip)
                print(n, ip, 'modo robot:', r.getRobotMode(), 'modo seguridad:', r.getSafetyMode())
                print('  actual (deg):', np.round(np.rad2deg(a), 2))
                print('  primera muestra (deg):', np.round(np.rad2deg(target), 2))
                print('  diferencia (deg):', np.round(np.rad2deg(a-target), 2))
            return
        actual = np.stack([state(r) for r in receivers])
        for i,n in enumerate(NAMES):
            print(n, ips[i], 'actual (deg):',np.round(np.rad2deg(actual[i]),2))
            print('  primera muestra (deg):',np.round(np.rad2deg(q[i,0]),2))
        require(CERT.is_file() and json.loads(CERT.read_text())['digest']==digest(q,dt,h), 'Ejecutar preflight con la trayectoria vigente')
        require(args.confirmar_celda, 'Se requiere --confirmar-celda tras verificar montaje, TCP, carga, límites y área despejada')
        require(0 < args.speed <= .25, 'Primera puesta en marcha: speed entre 0 y 0.25')
        require(np.max(np.abs(actual-q[:,0,:])) <= np.deg2rad(1), 'Colocar ambos robots manualmente en la primera muestra (error máximo 1 grado); no hay aproximación automática')
        require(np.max(np.abs(q)) <= 2*np.pi, 'Posición fuera del límite nominal ±360 grados; no se normaliza')
        step=dt/args.speed
        require(np.max(np.abs(np.diff(q,axis=1)))/step <= .25, 'Velocidad superior a 0.25 rad/s; reducir --speed')
        require(np.max(np.abs(np.diff(q,n=2,axis=1)), initial=0)/step**2 <= .5, 'Aceleración superior a 0.5 rad/s²; reducir --speed')
        require(input('Operador junto al paro físico de ambos robots. Escribe EJECUTAR: ')=='EJECUTAR','Cancelado')
        from rtde_control import RTDEControlInterface
        for ip in ips: controls.append(RTDEControlInterface(ip))
        # Revalidar tras iniciar las interfaces. No enviar moveJ de acercamiento.
        require(np.max(np.abs(np.stack([state(r) for r in receivers])-q[:,0,:])) <= np.deg2rad(1),'La postura inicial cambió')
        cycle=.008  # UR3 CB3: 125 Hz; interpolación lineal dentro del mismo segmento
        with ThreadPoolExecutor(max_workers=2) as pool:
            start=time.monotonic(); ticks=int(np.ceil((q.shape[1]-1)*step/cycle))
            for tick in range(ticks+1):
                due=start+tick*cycle
                delay=due-time.monotonic()
                if delay>0: time.sleep(delay)
                require(time.monotonic()-due < .04,'Retraso de comunicación; se detienen ambos brazos')
                u=min(tick*cycle/step,q.shape[1]-1)
                i=min(int(u),q.shape[1]-2); f=u-i
                target=q[:,i,:]*(1-f)+q[:,i+1,:]*f
                measured=np.stack([state(r) for r in receivers])
                require(np.max(np.abs(measured-target))<np.deg2rad(3),'Error de seguimiento >3 grados')
                futures=[pool.submit(c.servoJ,a.tolist(),0.,0.,cycle,.1,200.) for c,a in zip(controls,target)]
                require(all([f.result() for f in futures]),'servoJ rechazado')
        print('Reproducción terminada')
    finally:
        # Parada solicitada a ambos; no sustituye el paro de seguridad físico.
        def stop(c):
            try: c.servoStop()
            except Exception as e: print('No se confirmó servoStop:',e)
            try: c.stopScript()
            except Exception as e: print('No se confirmó stopScript:',e)
            try: c.disconnect()
            except Exception: pass
        with ThreadPoolExecutor(max_workers=2) as pool: list(pool.map(stop,controls))
        for r in receivers:
            try: r.disconnect()
            except Exception: pass

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode',choices=['info','preflight','check','real'],default='info',nargs='?')
    p.add_argument('--ip-arco', default='192.168.3.75'); p.add_argument('--ip-disco', default='192.168.3.73')
    p.add_argument('--speed',type=float,default=.10)
    p.add_argument('--confirmar-celda',action='store_true')
    args=p.parse_args(); q,dt,h=load_path()
    print(f'{q.shape[1]} muestras; dt={dt:g} s; duración nominal={(q.shape[1]-1)*dt:.2f} s')
    if args.mode=='preflight': preflight(q,dt,h)
    elif args.mode in ('check','real'): real(args,q,dt,h)
    else:
        for n,a in zip(NAMES,q): print(n,'primera postura (deg):',np.round(np.rad2deg(a[0]),3))

if __name__=='__main__': main()
