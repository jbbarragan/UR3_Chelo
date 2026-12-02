import argparse
import asyncio
import hashlib
import json
import time
import uuid
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.io import loadmat
from planificador import plan, simulate, load_plan, signature, check_pair
from red import phases_from_plan, validate_config, check_dynamics, robot_script, Coordinator

ROOT=Path(__file__).resolve().parent


def digest(cfg):
    h=hashlib.sha256(json.dumps(cfg,sort_keys=True).encode())
    for p in sorted(ROOT.glob('*.py')): h.update(p.read_bytes())
    h.update((ROOT/'plan.npz').read_bytes())
    return h.hexdigest()


def validate_async(rdk,robots,phases):
    before=[r.Joints().list() for r in robots];last=time.monotonic()
    rdk.Render(False)
    try:
        for seq,(B,F) in enumerate(phases):
            # Todas las muestras retemporizadas, sin asumir avance simultáneo.
            B=np.unique(B,axis=0);F=np.unique(F,axis=0)
            for b in B:
                for f in F:
                    check_pair(rdk,robots,b,f)
                if time.monotonic()-last>5:
                    print(f'Validación de desfase: fase {seq+1}/{len(phases)}',flush=True)
                    last=time.monotonic()
    finally:
        for robot,q in zip(robots,before): robot.setJoints(q)
        rdk.Render(True)


def prepare(cfg):
    validate_config(cfg)
    rdk,robots,data=load_plan(cfg,ROOT/'plan.npz')
    phases=phases_from_plan(data,cfg);check_dynamics(phases,cfg)
    # Verifica continuidad de fase, incluido el paso entre notas.
    for i in range(1,len(phases)):
        for role in range(2):
            if np.max(np.abs(phases[i-1][role][-1]-phases[i][role][0]))>1e-4:
                raise RuntimeError('Salto entre fases; no exportar al controlador.')
    validate_async(rdk,robots,phases)
    from cinematica import array
    tcps=[]
    for robot in robots:
        H=array(robot.PoseTool())
        tcps.append(np.r_[H[:3,3]/1000,Rotation.from_matrix(H[:3,:3]).as_rotvec()].tolist())
    manifest={'hash':digest(cfg),'scene':signature(rdk,robots,cfg),'tcp':tcps}
    (ROOT/'validacion_real.json').write_text(json.dumps(manifest,indent=2))
    scripts={r:robot_script(r,i,phases,cfg,'VISTA_PREVIA_NO_EJECUTAR',tcps[i]) for i,r in enumerate(('arco','dedo'))}
    for role,script in scripts.items(): (ROOT/f'{role}_vista_previa.script').write_text(script)
    print('Validación geométrica discreta completada. Programas de vista previa generados.')
    print('Posturas iniciales [grados], para colocar manualmente antes de real:')
    for r,q in zip(('arco','dedo'),phases[0]): print(r,np.round(q[0],4))


def real(cfg):
    validate_config(cfg)
    rdk,robots,data=load_plan(cfg,ROOT/'plan.npz')
    manifest=json.loads((ROOT/'validacion_real.json').read_text())
    if manifest['hash']!=digest(cfg) or manifest['scene']!=signature(rdk,robots,cfg):
        raise RuntimeError('Validación real vencida; ejecuta preparar-real.')
    phases=phases_from_plan(data,cfg);check_dynamics(phases,cfg)
    token=uuid.uuid4().hex
    scripts={r:robot_script(r,i,phases,cfg,token,manifest['tcp'][i]) for i,r in enumerate(('arco','dedo'))}
    asyncio.run(Coordinator(cfg,token).run(scripts,phases))


def import_mount(cfg,path):
    d=loadmat(path,simplify_cells=True)
    fields={'agarre':'agarre_mm','giro':'giro_arco_deg','beta_disco_deg':'beta_disco_deg','azimutDisco':'azimut_disco_deg'}
    for old,new in fields.items():
        if old in d:cfg[new]=float(d[old])
    (ROOT/'config.json').write_text(json.dumps(cfg,indent=2))
    print('Agarre, giro y disco importados. Se conserva la pose del chelo de la estación abierta.')


def main():
    parser=argparse.ArgumentParser(description='UR3 Chelo: simulación y coordinación inalámbrica por eventos')
    parser.add_argument('modo',choices=['montar','simular','tocar','preparar-real','real','importar-montaje'])
    parser.add_argument('--archivo',type=Path)
    args=parser.parse_args()
    cfg=json.loads((ROOT/'config.json').read_text())
    for key in ('carpeta_stl','carpeta_modelos'):
        p=Path(cfg[key]);cfg[key]=str(p if p.is_absolute() else ROOT/p)
    if args.modo=='importar-montaje':
        if args.archivo is None: parser.error('Falta --archivo montaje_chelo_disco.mat')
        import_mount(cfg,args.archivo)
    elif args.modo=='montar': plan(cfg,ROOT/'plan.npz')
    elif args.modo in ('simular','tocar'): simulate(cfg,ROOT/'plan.npz')
    elif args.modo=='preparar-real': prepare(cfg)
    elif args.modo=='real': real(cfg)


if __name__=='__main__':
    try: main()
    except KeyboardInterrupt: print('\nInterrumpido. Si real estaba activo, se cierran las conexiones de vigilancia.')
    except Exception as exc: raise SystemExit(f'ERROR: {exc}')
