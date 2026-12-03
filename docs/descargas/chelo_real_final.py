"""R65: RTDE directo, moveJ punto a punto sin buffer de movimiento. Validacion geometrica secuencial; sin sincronizacion musical. Posicionamiento: primero ARCO completo, luego DEDO completo."""
import argparse
import csv
from datetime import datetime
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

JOINTS = ('Base','Hombro','Codo','Muneca 1','Muneca 2','Muneca 3')

class SafetyFault(RuntimeError):
    pass

def audit_limits(q, label, report=False):
    deg = np.rad2deg(np.asarray(q,dtype=float))
    require(deg.ndim==3 and deg.shape[0]==2 and deg.shape[2]==6 and np.isfinite(deg).all(), 'Matriz articular invalida')
    # Restriccion adicional; conservar tambien el limite anterior en muneca 3.
    limits=np.array([350.,350.,350.,350.,350.,360.])
    if report:
        for i,name in enumerate(NAMES):
            for j,joint in enumerate(JOINTS):
                print('%s %s: min %.3f max %.3f limite Python +/-%.0f deg'%(name,joint,deg[i,:,j].min(),deg[i,:,j].max(),limits[j]))
    bad=np.argwhere(np.abs(deg)>limits)
    if len(bad):
        i,k,j=bad[0]
        raise SafetyFault('%s: %s muestra %d %s = %.4f grados, fuera de margen +/-%.0f'%(label,NAMES[i],k+1,JOINTS[j],deg[i,k,j],limits[j]))
    if deg.shape[1]>1:
        jumps=np.argwhere(np.abs(np.diff(deg,axis=1))>180.)
        if len(jumps):
            i,k,j=jumps[0]
            raise SafetyFault('%s: discontinuidad %s %s muestras %d-%d: %.3f grados'%(label,NAMES[i],JOINTS[j],k+1,k+2,deg[i,k+1,j]-deg[i,k,j]))

def safe_state(r,label):
    require(r.isConnected(),label+': RTDE desconectado')
    mode,safety=r.getRobotMode(),r.getSafetyMode()
    if mode!=7 or safety!=1:
        raise SafetyFault('%s: robot=%s seguridad=%s; NO reintentar ni desbloquear automaticamente'%(label,mode,safety))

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
    def sim_joints(r):
        j = r.SimulatorJoints()
        return j.list() if hasattr(j, "list") else list(j)
    old = [sim_joints(r) for r in robots]
    try:
        rdk.Render(False)
        for k in range(q.shape[1]):
            if k%100==0 or k==q.shape[1]-1: print(f"Preflight: {k+1}/{q.shape[1]}",flush=True)
            prev = q[:,max(0,k-1),:]; target = q[:,k,:]
            n = max(1,int(np.ceil(np.max(np.abs(target-prev))/np.deg2rad(.1))))
            for j in range(1,n+1):
                sample = prev+(target-prev)*j/n
                for r, a in zip(robots, sample): r.setJoints(np.rad2deg(a).tolist())
                require(rdk.Collisions()==0, f'Colision simulada en muestra {k+1}, subpaso {j}')
    finally:
        for r,a in zip(robots,old): r.setJoints(a)
        rdk.Render(True)
    print('Preflight sin colisiones en el mapa activo. No certifica seguridad fisica.')

def state(r, label='Robot'):
    safe_state(r,label)
    a = np.asarray(r.getActualQ(),dtype=float)
    require(a.shape==(6,) and np.isfinite(a).all(), 'Telemetria invalida')
    return a


def selected_samples(q, offset, end, n_home, step_deg):
    # Select original samples, never change their joint values or wrap angles.
    # Preserve phase endpoints and validate the NEW sequential path separately.
    out=[offset]; threshold=np.deg2rad(step_deg)
    for k in range(offset+1,end):
        if k==n_home or k==end-1 or np.max(np.abs(q[:,k]-q[:,out[-1]]))>=threshold:
            out.append(k)
    return out

def sequential(actual, q, indices=None, block=1, n_pos=0):
    # Las primeras n_pos muestras (fase de posicionamiento, HOME -> inicio de la
    # cancion) se ordenan en UN solo bloque: primero el ARCO completo y despues
    # el DEDO/disco completo. El resto (cancion) conserva el orden por bloques
    # de `block` muestras (arco y luego disco). block=1 reproduce el orden
    # alternado original. La ruta realmente ordenada se valida despues con
    # preflight (RoboDK).
    points=[actual.copy()]; labels=['inicio']; active=[-1]
    n=q.shape[1]
    bounds=[(0,min(n_pos,n))] if n_pos>0 else []
    bounds+=[(b0,min(b0+block,n)) for b0 in range(min(n_pos,n),n,block)]
    for b0,b1 in bounds:
        for i in range(2):   # i=0 arco, i=1 dedo
            for k in range(b0,b1):
                x=points[-1].copy(); x[i]=q[i,k]
                if np.array_equal(x,points[-1]): continue
                points.append(x); labels.append('muestra %d, %s' % ((indices[k]+1 if indices is not None else k+1),NAMES[i])); active.append(i)
    return np.stack(points,axis=1),labels,active


def trapezoid(S, v, a):
    # Perfil de velocidad trapezoidal/triangular s(t) sobre longitud S (norma infinito articular).
    ta=v/a; sa=.5*a*ta*ta
    if S>=2*sa:
        tc=(S-2*sa)/v; T=2*ta+tc
        def s_of(t):
            if t<=ta: return .5*a*t*t
            if t<=ta+tc: return sa+v*(t-ta)
            td=min(t-ta-tc,ta); return sa+v*tc+v*td-.5*a*td*td
    else:
        vp=np.sqrt(a*S); ta=vp/a; T=2*ta
        def s_of(t):
            if t<=ta: return .5*a*t*t
            td=min(t-ta,ta); return .5*a*ta*ta+vp*td-.5*a*td*td
    return T,s_of

def poly_dev(pos, pts):
    # Distancia (norma infinito) de pos a la poligonal articular validada pts.
    a=pts[:-1]; d=pts[1:]-a
    den=np.einsum('ij,ij->i',d,d)
    u=np.clip(np.einsum('ij,ij->i',pos-a,d)/den,0,1)
    return float(np.min(np.max(np.abs(pos-(a+d*u[:,None])),axis=1)))


def return_home(actual, home, step_deg):
    # No automatic IK or wrapping. Reject ambiguous large rotations; supervised recovery needed.
    require(np.max(np.abs(home-actual))<=np.deg2rad(180),'Retorno HOME requiere giro superior a 180 grados; preparar ruta de recuperacion supervisada')
    points=[actual.copy()]; labels=['inicio']; active=[-1]
    for i in range(2):
        start=points[-1].copy()
        delta=home[i]-start[i]
        if np.max(np.abs(delta))<1e-12: continue
        n=max(1,int(np.ceil(np.max(np.abs(delta))/np.deg2rad(step_deg))))
        for j in range(1,n+1):
            x=start.copy(); x[i]=home[i] if j==n else start[i]+delta*j/n
            points.append(x); labels.append('muestra 1, %s HOME %d/%d'%(NAMES[i],j,n)); active.append(i)
    return np.stack(points,axis=1),labels,active


def real(args,q,dt,h,n_home):
    from rtde_receive import RTDEReceiveInterface
    ips=(args.ip_arco,args.ip_disco)
    require(ips[0]!=ips[1],'IP duplicada')
    receivers=[]; controls=[]; moving=False; last_ok=None
    VMAX=args.vmax  # rad/s, tope absoluto de velocidad articular
    logdir=Path(args.log_dir) if args.log_dir else ROOT
    logdir.mkdir(parents=True,exist_ok=True)
    logpath=logdir / ('R65_RTDE_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
    log=logpath.open('w',newline='',encoding='utf-8',buffering=1<<20)
    writer=csv.writer(log)
    writer.writerow(['host_iso','event','robot','ip','controller_s','robot_mode','safety_mode','q_deg','target_q_deg','command_deg','qd_rad_s','current_A','speed_scaling','target_speed_fraction','detail'])
    log.flush()
    print('Registro:',logpath,flush=True)
    def record(event,command=None,detail='',flush=True):
        def get(r,name,deg=False):
            try:
                v=getattr(r,name)()
                if deg: v=np.rad2deg(v).tolist()
                return v
            except Exception: return ''
        for j,r in enumerate(receivers):
            writer.writerow([datetime.now().isoformat(timespec='milliseconds'),event,NAMES[j],ips[j],get(r,'getTimestamp'),get(r,'getRobotMode'),get(r,'getSafetyMode'),get(r,'getActualQ',True),get(r,'getTargetQ',True),'' if command is None else np.rad2deg(command[j]).tolist(),get(r,'getActualQd'),get(r,'getActualCurrent'),get(r,'getSpeedScaling'),get(r,'getTargetSpeedFraction'),detail])
        if flush: log.flush()

    def read():
        return np.stack([state(r,n) for r,n in zip(receivers,NAMES)])
    def close_receivers():
        while receivers:
            r=receivers.pop()
            try: r.disconnect()
            except Exception as e: print('Cierre RTDE:',e,flush=True)
    def open_receivers():
        # Reintentos solo antes del movimiento; nunca reanudar automaticamente.
        for attempt in range(3):
            close_receivers()
            try:
                for ip in ips:
                    print('Recepcion RTDE:',ip,flush=True)
                    receivers.append(RTDEReceiveInterface(ip))
                time.sleep(.5)
                require(all(hasattr(r,'getTimestamp') for r in receivers),'Sin timestamp RTDE')
                stamps=[float(r.getTimestamp()) for r in receivers]
                deadline=time.monotonic()+2.
                while time.monotonic()<deadline:
                    positions=read()
                    if all(float(r.getTimestamp())>t for r,t in zip(receivers,stamps)):
                        return positions
                    time.sleep(.05)
                raise RuntimeError('Telemetria inicial sin actualizacion')
            except SafetyFault as e:
                record("SAFETY",detail=str(e))
                close_receivers()
                raise
            except Exception as e:
                close_receivers()
                print('Recepcion intento %d/3: %s'%(attempt+1,e),flush=True)
                if attempt==2: raise
                time.sleep(.5)
    def stop():
        for c in controls:
            try: c.servoStop(2.0)
            except Exception as e: print('servoStop no confirmado:',e,flush=True)
            try: c.stopJ(.5)
            except Exception as e: print('Parada no confirmada:',e,flush=True)
    try:
        actual=open_receivers(); home=q[:,0,:]
        record("INITIAL")
        audit_limits(actual[:,None,:],"Posicion real")
        for n,ip,a,b in zip(NAMES,ips,actual,home):
            print(n,ip,'actual grados:',np.round(np.rad2deg(a),3),'HOME:',np.round(np.rad2deg(b),3))
        if args.mode in ('check','montar','resume-info'):
            if args.mode=='resume-info':
                errors=np.max(np.abs(q-actual[:,None,:]),axis=(0,2))
                for idx in np.argsort(errors)[:10]:
                    print('Muestra %d: error max %.5f grados'%(idx+1,np.rad2deg(errors[idx])))
                print('Solo lectura. Elegir muestra coherente con el ultimo avance observado.')
            return
        if args.resume_sample is None:
            print('Retorno automatico a HOME desde postura medida; sujeto a validacion de toda la ruta.',flush=True)
        else:
            require(args.mode in ('posicionar','real'),'Reanudacion solo para posicionar o real')
            require(1<=args.resume_sample<=q.shape[1],'Muestra fuera de rango')
            require(np.max(np.abs(actual-q[:,args.resume_sample-1,:]))<=np.deg2rad(args.resume_tol_deg),'Posicion no coincide con muestra de reanudacion (%.2f grados)'%args.resume_tol_deg)
        audit_limits(q,"MAT completo")
        if args.mode in ('home','home-preflight'): requested=q[:,:1,:]
        elif args.mode=='posicionar': requested=q[:,:n_home+1,:]
        else: requested=q
        offset=0 if args.resume_sample is None else args.resume_sample-1
        require(offset<requested.shape[1],'Muestra fuera de fase solicitada')
        indices=selected_samples(q,offset,requested.shape[1],n_home,args.step_deg)
        n_pos=sum(1 for k in indices if k<=n_home)   # muestras de la fase de posicionamiento (arco completo, luego dedo completo)
        if args.resume_sample is None:
            # Return one arm at a time, in bounded increments, without angular wrapping.
            hp,hl,ha=return_home(actual,home,args.step_deg)
            tail,tl,ta=sequential(home,q[:,indices,:],indices,args.block,n_pos)
            path=np.concatenate((hp,tail[:,1:,:]),axis=1)
            labels=hl+tl[1:]; active=ha+ta[1:]; home_end=hp.shape[1]-1
            print('Retorno HOME: %d destinos; despues: %d destinos'%(home_end,len(labels)-1-home_end),flush=True)
        else:
            path,labels,active=sequential(actual,q[:,indices,:],indices,args.block,n_pos)
            home_end=None
        print('Muestras originales seleccionadas: %d/%d; umbral %.3f grados'%(len(indices),requested.shape[1]-offset,args.step_deg),flush=True)
        if offset: print('Reanudacion manual desde muestra',offset+1,flush=True)
        print('Validando %d destinos secuenciales; no se supone simultaneidad.'%(path.shape[1]-1),flush=True)
        close_receivers()
        print("Recepcion cerrada durante preflight y confirmacion.",flush=True)
        audit_limits(path,"Ruta secuencial")
        preflight(path,dt,h)
        if args.mode in ('planificar','home-preflight'): return
        require(args.confirmar_celda,'Se requiere --confirmar-celda')
        require(input('Celda despejada, parada fisica comun verificada. Escribe EJECUTAR SECUENCIAL: ').strip()=='EJECUTAR SECUENCIAL','Cancelado')
        tol=np.deg2rad(.05)
        initial=actual.copy()
        def stationary_guard(pos, reference, limit, label):
            audit_limits(pos[:,None,:],label)
            dif=np.abs(pos-reference)
            i,j=np.unravel_index(np.argmax(dif),dif.shape)
            require(dif[i,j]<=limit,
                    '%s: %s %s cambio %.5f grados (max %.3f)' %
                    (label,NAMES[i],JOINTS[j],np.rad2deg(dif[i,j]),np.rad2deg(limit)))
        from rtde_control import RTDEControlInterface
        close_receivers()
        for ip in ips:
            print('Control RTDE:',ip,flush=True); controls.append(RTDEControlInterface(ip))
        print('Restableciendo telemetria tras abrir controles RTDE.',flush=True)
        current=open_receivers()
        require(all(hasattr(c,'stopJ') and hasattr(c,'moveJ') for c in controls),'API RTDE sin moveJ/stopJ')
        require(all(hasattr(r,'getTimestamp') and hasattr(r,'getActualQd') for r in receivers),'API RTDE sin telemetria necesaria')
        stamps=[float(r.getTimestamp()) for r in receivers]; fresh=[time.monotonic()]*2
        def check_fresh(limit=None):
            limit=args.stale_s if limit is None else limit
            now=time.monotonic()
            for j,r in enumerate(receivers):
                stamp=float(r.getTimestamp())
                require(np.isfinite(stamp) and stamp>=stamps[j],'Timestamp invalido: '+NAMES[j])
                if stamp>stamps[j]: stamps[j]=stamp; fresh[j]=now
                require(now-fresh[j]<limit,'Telemetria estancada %.0f ms: %s'%((now-fresh[j])*1000,NAMES[j]))
        actual=current.copy()
        check_fresh()
        # El resto de la ruta no cambia: solo revalidamos el nuevo prefijo hasta
        # el mismo HOME (o muestra de reanudacion), con ambos brazos en el modelo.
        anchor=home if args.resume_sample is None else q[:,offset,:]
        if args.resume_sample is not None:
            require(np.max(np.abs(actual-anchor))<=np.deg2rad(args.resume_tol_deg),'Postura ya no coincide con muestra de reanudacion')
        prefix,pl,pa=return_home(actual,anchor,args.step_deg)
        if args.resume_sample is not None:
            pl=[x.replace('muestra 1,','muestra %d,'%(offset+1)).replace(' HOME ',' REANUDAR ') for x in pl]
        tail,tl,ta=sequential(anchor,q[:,indices,:],indices,args.block,n_pos)
        audit_limits(prefix,'Prefijo actualizado')
        print('Revalidando %d destinos iniciales desde postura RTDE actual.'%(len(pl)-1),flush=True)
        record('REVALIDATE',detail='Cambio max desde lectura inicial %.5f grados'%np.rad2deg(np.max(np.abs(actual-initial))))
        preflight(prefix,dt,h)
        path=np.concatenate((prefix,tail[:,1:,:]),axis=1)
        labels=pl+tl[1:]; active=pa+ta[1:]
        home_end=prefix.shape[1]-1 if args.resume_sample is None else None
        audit_limits(path,'Ruta actualizada')
        # No ignorar una conexion caducada durante la comprobacion geometrica.
        current=read(); check_fresh()
        stationary_guard(current,actual,tol,'Postura cambio despues de revalidar prefijo')
        print('Postura actual revalidada; %d destinos. Comenzando movimiento.'%(path.shape[1]-1),flush=True)
        # ---- Ejecucion por tramos: cada tramo es una racha de destinos del MISMO brazo,
        # recorrida de forma continua (servoJ) sobre la poligonal articular ya validada.
        tol_end=np.deg2rad(.1); TRK=np.deg2rad(5.); DEV=np.deg2rad(.5); DEV_T=np.deg2rad(.25); CORNER_SPLIT=.4
        SERVO_DT=.008; LOOK=args.lookahead; GAIN=300
        def guard(positions,i,other_ref,cmd,pts,label):
            audit_limits(positions[:,None,:],'Posicion durante tramo')
            require(np.max(np.abs(positions[1-i]-other_ref))<=tol,'El robot que debe estar quieto cambio de posicion: '+label)
            err=float(np.max(np.abs(positions[i]-cmd)))
            require(err<=TRK,'Seguimiento perdido %.2f grados: %s'%(np.rad2deg(err),label))
            dev=poly_dev(positions[i],pts)
            require(dev<=DEV,'Desviacion %.3f grados del tramo validado: %s'%(np.rad2deg(dev),label))
        def servo_run(i,pts,v,a,other_ref,label):
            ctrl=controls[i]
            seg=np.max(np.abs(np.diff(pts,axis=0)),axis=1)
            cum=np.concatenate(([0.],np.cumsum(seg))); S=float(cum[-1])
            T,s_of=trapezoid(S,v,a)
            def q_at(sv):
                n=min(int(np.searchsorted(cum,sv,side='right'))-1,len(seg)-1)
                return pts[n]+(pts[n+1]-pts[n])*((sv-cum[n])/seg[n])
            full=np.zeros((2,6)); full[1-i]=other_ref
            st={'log':0.,'next':time.perf_counter()}
            def cycle(cmd):
                require(ctrl.servoJ(cmd.tolist(),.5,.5,SERVO_DT,LOOK,GAIN),'servoJ rechazado: '+label)
                positions=read(); check_fresh()
                guard(positions,i,other_ref,cmd,pts,label)
                now=time.monotonic()
                if now-st['log']>=.25:
                    full[i]=cmd; record('TRACK',full,label,flush=False); st['log']=now
                st['next']+=SERVO_DT
                if time.perf_counter()>st['next']: st['next']=time.perf_counter()  # retraso: no acumular
                else:
                    while time.perf_counter()<st['next']: pass
                return positions
            for n in range(1,max(1,int(np.ceil(T/SERVO_DT)))+1):
                cycle(q_at(s_of(min(n*SERVO_DT,T))))
            final=pts[-1]; end=time.monotonic()+3.; stable=0
            while True:
                positions=cycle(final)
                qd=np.asarray(receivers[i].getActualQd(),dtype=float)
                stable=stable+1 if (np.max(np.abs(positions[i]-final))<=tol_end and np.max(np.abs(qd))<.05) else 0
                if stable>=5: break
                require(time.monotonic()<end,'Fin de tramo no alcanzado: '+label)
            ctrl.servoStop(2.0)
            full[i]=final; record('RUN_END',full,label)
        def settle(i,target_full,label,v=.1,a=.5):
            # Ajuste fino al destino exacto validado (solo si hace falta) y confirmacion de llegada.
            measured=read(); check_fresh()
            distance=float(np.max(np.abs(target_full[i]-measured[i])))
            if distance<=tol: return
            audit_limits(measured[:,None,:],'Posicion antes de ajuste final')
            record('COMMAND',target_full,label+' ajuste final')
            require(controls[i].moveJ(target_full[i].tolist(),v,a,True),'moveJ rechazado: '+label)
            deadline=time.monotonic()+max(10.,distance/v*4+10.)
            stable=0; last_stamp=None
            while True:
                positions=read(); check_fresh()
                audit_limits(positions[:,None,:],'Posicion durante ajuste final')
                require(np.max(np.abs(positions[1-i]-target_full[1-i]))<=tol,'El robot que debe estar quieto cambio de posicion: '+label)
                err=float(np.max(np.abs(positions[i]-target_full[i])))
                require(err<=distance+np.deg2rad(.15),'Ajuste final se aleja del destino: '+label)
                qd=np.asarray(receivers[i].getActualQd(),dtype=float)
                require(qd.shape==(6,) and np.isfinite(qd).all(),'Velocidad real invalida')
                stamp=float(receivers[i].getTimestamp())
                if stamp!=last_stamp:
                    stable=stable+1 if (err<=tol and np.max(np.abs(qd))<.02) else 0
                    last_stamp=stamp
                if stable>=5: break
                require(time.monotonic()<deadline,'Ajuste final no alcanzado: %s; error %.5f grados'%(label,np.rad2deg(err)))
                time.sleep(.005)
        t_run0=time.monotonic()
        total=path.shape[1]-1; k=1
        while k<=total:
            if home_end is not None and k==home_end+1:
                require(np.max(np.abs(read()-home))<=tol,'HOME no alcanzado por ambos robots')
                check_fresh(); print('HOME confirmado en ambos robots. Iniciando posicionamiento.',flush=True)
            i=active[k]; other=1-i
            lim=total if (home_end is None or k>home_end) else home_end
            k2=k
            while k2<lim and active[k2+1]==i: k2+=1
            previous=path[:,k-1,:]
            measured=read(); check_fresh()
            require(np.max(np.abs(measured-previous))<=tol,'Desviacion antes de movimiento: '+labels[k])
            is_return = home_end is not None and k<=home_end
            sample_no=int(labels[k].split()[1].rstrip(','))
            v=min(VMAX,VMAX*args.home_speed) if sample_no<=n_home+1 else min(VMAX,4.8*args.speed)
            a=args.accel
            if is_return or args.mode=='home': v=min(v,.20); a=min(a,.40)
            raw=[measured[i]]+[path[i,kk] for kk in range(k,k2+1)]
            pts=[raw[0]]; pid=[None]
            for pp,kk in zip(raw[1:],range(k,k2+1)):
                if np.max(np.abs(pp-pts[-1]))>1e-9: pts.append(pp); pid.append(kk)
            pts=np.array(pts)
            # El filtro de servoJ recorta las esquinas: se corta el tramo en esquinas muy
            # pronunciadas y se limita v segun la esquina mas fuerte para acotar ese recorte.
            dmax=0.
            if len(pts)>2:
                dv=np.diff(pts,axis=0); ln=np.max(np.abs(dv),axis=1); tv=dv/ln[:,None]
                dd=np.max(np.abs(np.diff(tv,axis=0)),axis=1)
                cut=np.nonzero(dd>CORNER_SPLIT)[0]
                if len(cut):
                    pts=pts[:cut[0]+2]; k2=pid[cut[0]+1]; dd=dd[:cut[0]]
                dmax=float(dd.max()) if len(dd) else 0.
            if dmax>0: v=min(v,DEV_T/(1.5*LOOK*dmax))
            S=float(np.sum(np.max(np.abs(np.diff(pts,axis=0)),axis=1))) if len(pts)>1 else 0.
            tag='%s -> %s'%(labels[k],labels[k2])
            if S<=tol:
                print('Ya dentro de tolerancia (sin ordenar movimiento): '+tag,flush=True)
            else:
                print('%d/%d %s: %d puntos, %.2f grados, v=%.2f rad/s a=%.2f'%(k2,total,tag,len(pts)-1,np.rad2deg(S),v,a),flush=True)
                audit_limits(measured[:,None,:],'Posicion antes de orden')
                record('COMMAND',path[:,k2,:],tag)
                servo_run(i,pts,v,a,path[other,k],tag)
                settle(i,path[:,k2,:],labels[k2])
            last_ok=labels[k2]
            k=k2+1
        print('Tiempo de movimiento: %.1f s'%(time.monotonic()-t_run0),flush=True)
        if home_end is not None and home_end==path.shape[1]-1:
            require(np.max(np.abs(read()-home))<=tol,'HOME no alcanzado por ambos robots')
            check_fresh(); print('HOME confirmado en ambos robots.',flush=True)
        print('Recorrido secuencial terminado. No se conserva el ritmo musical.')
    except BaseException as e:
        if controls: stop()
        if last_ok:
            if ' HOME ' in last_ok:
                print('Ultimo destino confirmado: %s (fase HOME). Repetir sin --resume-sample.'%last_ok,flush=True)
            else:
                print('Ultimo destino confirmado: %s. Para continuar: modo resume-info y luego --resume-sample %s --resume-tol-deg 3'%(last_ok,last_ok.split()[1].rstrip(',')),flush=True)
        try: record("ABORT",detail=str(e))
        except Exception: pass
        raise
    finally:
        if controls: stop()
        for c in controls:
            try: c.stopScript()
            except Exception as e: print('No se confirmo stopScript:',e)
            try: c.disconnect()
            except Exception: pass
        close_receivers()
        log.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--version',action='version',version='Chelo R65 - RTDE directo, tramos servoJ por bloques; posicionamiento arco->dedo')
    p.add_argument('mode',choices=['info','check','montar','home','planificar','home-preflight','posicionar','real','resume-info','audit'],nargs='?',default='info')
    p.add_argument('--ip-arco',default='192.168.3.74'); p.add_argument('--ip-disco',default='192.168.3.73')
    p.add_argument('--home-speed',type=float,default=.5); p.add_argument('--speed',type=float,default=.05); p.add_argument('--accel',type=float,default=.8)
    p.add_argument('--step-deg',type=float,default=1.0)
    p.add_argument('--block',type=int,default=10)
    p.add_argument('--vmax',type=float,default=.35)
    p.add_argument('--stale-s',type=float,default=.5)
    p.add_argument('--lookahead',type=float,default=.06)
    p.add_argument('--resume-tol-deg',type=float,default=.05)
    p.add_argument('--log-dir',default=None)
    p.add_argument('--resume-sample',type=int,default=None)
    p.add_argument('--confirmar-celda',action='store_true')
    args=p.parse_args(); require(.2<=args.step_deg<=1.0,'Paso permitido 0.2 a 1.0 grados'); require(0<args.home_speed<=1 and 0<args.speed<=.25 and 0<args.accel<=1.5,'Factores invalidos'); require(1<=args.block<=40 and 0<args.vmax<=.6 and .1<=args.stale_s<=3 and .03<=args.lookahead<=.2 and .05<=args.resume_tol_deg<=10,'Parametros fuera de rango')
    q,dt,h,n=load_path(); print('HOME: %d; cancion: %d; total: %d'%(n+1,q.shape[1]-n,q.shape[1]))
    audit_limits(q,'MAT completo',report=True)
    if args.mode in ('info','audit'): return
    real(args,q,dt,h,n)

if __name__=='__main__': main()