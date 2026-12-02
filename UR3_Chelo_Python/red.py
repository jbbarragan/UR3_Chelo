"""Programas residentes + eventos TCP persistentes; sin streaming Wi-Fi de servoj."""
import asyncio
import ipaddress
import json
import socket
import struct
import time
import uuid
from pathlib import Path
import numpy as np


def resample(q,dt,period,scale):
    duration=max(dt,(len(q)-1)*dt)*scale
    n=max(2,int(np.ceil(duration/period))+1)
    t=np.linspace(0,len(q)-1,n)
    return np.column_stack([np.interp(t,np.arange(len(q)),q[:,j]) for j in range(6)])


def phases_from_plan(data,cfg):
    phases=[]
    for start,end in data['phases']:
        pair=[resample(data[key][start:end],float(data['dt']),cfg['dt_servo_s'],
                       cfg['escala_tiempo_real']) for key in ('B','F')]
        phases.append(pair)
    return phases


def validate_config(cfg):
    ips=[cfg['pc_ip']]+[cfg['robots'][r]['ip'] for r in ('arco','dedo')]
    for ip in ips:
        if ip is None or not ipaddress.ip_address(ip).is_private:
            raise ValueError('Configura las tres IP privadas en config.json')
    if len(set(ips))!=3: raise ValueError('Las tres IP deben ser diferentes')
    if not cfg['montaje_real_verificado']:
        raise ValueError('Falta verificar montaje, TCP, herramientas y límites reales; consulta LEEME.txt.')
    for spec in cfg['robots'].values():
        if spec['masa_kg'] is None or not 0<float(spec['masa_kg'])<3:
            raise ValueError('Configura masa_kg medida de cada efector, inferior a 3 kg')
        if len(spec['cog_m'])!=3 or not np.isfinite(spec['cog_m']).all():
            raise ValueError('cog_m debe tener tres valores finitos')
    ports=[cfg['robots'][r][p] for r in ('arco','dedo') for p in ('puerto_eventos','puerto_watchdog')]
    if len(set(ports))!=4 or any(not 1024<=p<=65535 for p in ports):
        raise ValueError('Usa cuatro puertos TCP distintos, entre 1024 y 65535')
    if not .008<=cfg['dt_servo_s']<=.04: raise ValueError('dt_servo_s: .008 a .04')
    if not .03<=cfg['lookahead_s']<=.2 or not 100<=cfg['gain']<=2000:
        raise ValueError('lookahead/gain fuera de rango')
    if not 0<cfg['heartbeat_s']<=cfg['watchdog_s']/3:
        raise ValueError('Heartbeat debe ser al menos tres veces más frecuente que watchdog')
    if cfg['escala_tiempo_real']<1: raise ValueError('No acelerar la trayectoria al exportar')


def check_dynamics(phases,cfg):
    for i,pair in enumerate(phases):
        for q in pair:
            q=np.deg2rad(q); v=np.diff(q,axis=0)/cfg['dt_servo_s']
            a=np.diff(np.vstack([np.zeros((1,6)),v,np.zeros((1,6))]),axis=0)/cfg['dt_servo_s']
            if np.max(np.abs(v))>cfg['max_velocidad_rad_s'] or np.max(np.abs(a))>cfg['max_aceleracion_rad_s2']:
                raise ValueError(f'Fase {i}: supera límite cinemático; aumenta escala_tiempo_real y vuelve a validar.')


def robot_script(role,index,phases,cfg,token,tcp):
    spec=cfg['robots'][role]; period=cfg['dt_servo_s']
    vector=lambda q:'['+','.join(f'{float(v):.9f}' for v in q)+']'
    servo=lambda q:f'servoj({vector(np.deg2rad(q))},t={period},lookahead_time={cfg["lookahead_s"]},gain={cfg["gain"]})'
    lines=['def chelo():',
           f'  set_tcp(p{vector(tcp)})',
           f'  set_payload({spec["masa_kg"]},{vector(spec["cog_m"])})',
           f'  if not socket_open("{cfg["pc_ip"]}",{spec["puerto_eventos"]},"cmd"):',
           '    halt','  end',
           f'  if not socket_open("{cfg["pc_ip"]}",{spec["puerto_watchdog"]},"hb"):',
           '    halt','  end',
           f'  socket_send_line("{token}","cmd")',f'  socket_send_line("{token}","hb")',
           '  thread watchdog():', '    last = 0','    while True:',
           f'      packet = socket_read_binary_integer(1,"hb",{cfg["watchdog_s"]})',
           '      if packet[0] != 1:', '        halt','      end',
           '      if packet[1] <= last:', '        halt','      end',
           '      last = packet[1]','      socket_send_int(last,"hb")','    end','  end',
           '  monitor = run watchdog()',
           '  def close_enough(target):','    q = get_actual_joint_positions()',
           '    v = get_actual_joint_speeds()','    k = 0','    good = True',
           '    while k < 6:',
           f'      if abs(q[k]-target[k]) > {np.deg2rad(cfg["tolerancia_posicion_deg"]):.9f} or abs(v[k]) > {cfg["tolerancia_velocidad_rad_s"]}:',
           '        good = False','      end','      k = k+1','    end','    return good','  end',
           f'  if not close_enough({vector(np.deg2rad(phases[0][index][0]))}):',
           '    socket_send_line("ERROR:POSTURA_INICIAL","cmd")','    halt','  end',
           '  socket_send_line("READY:-1","cmd")']
    for seq,pair in enumerate(phases):
        qpath=pair[index]; target=vector(np.deg2rad(qpath[-1]))
        lines += [f'  packet = socket_read_binary_integer(1,"cmd",{cfg["timeout_fase_s"]})',
                  '  if packet[0] != 1:','    halt','  end',
                  f'  if packet[1] != {seq}:','    halt','  end']
        lines += ['  '+servo(q) for q in qpath]
        lines += ['  stable = 0','  cycles = 0',
                  f'  while stable < {cfg["estabilidad_ciclos"]}:',
                  '    '+servo(qpath[-1]), f'    if close_enough({target}):',
                  '      stable = stable+1','    else','      stable = 0','    end',
                  '    cycles = cycles+1', f'    if cycles > {int(2/period)}:',
                  '      socket_send_line("ERROR:NO_ESTABLE","cmd")','      halt','    end','  end',
                  f'  socket_send_line("READY:{seq}","cmd")']
    lines += [f'  packet = socket_read_binary_integer(1,"cmd",{cfg["timeout_fase_s"]})',
              '  if packet[0] != 1:','    halt','  end',
              '  if packet[1] != -2:','    halt','  end',
              '  kill monitor','  socket_close("hb")','  socket_close("cmd")','end','']
    return '\n'.join(lines)


class Coordinator:
    def __init__(self,cfg,token):
        self.cfg,self.token=cfg,token
        self.clients={}; self.servers=[]; self.tasks=set()
        self.failed=asyncio.Event();self.finished=False;self.rtt=[];self.log=[]

    async def accept(self,reader,writer,role,channel):
        key=(role,channel)
        try:
            if writer.get_extra_info('peername')[0]!=self.cfg['robots'][role]['ip']:
                raise RuntimeError('Cliente con IP inesperada')
            writer.get_extra_info('socket').setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
            hello=await asyncio.wait_for(reader.readline(),3)
            if hello.decode().strip()!=self.token or key in self.clients:
                raise RuntimeError('Sesión incorrecta/duplicada')
            self.clients[key]=(reader,writer)
            if channel=='hb':
                task=asyncio.create_task(self.heartbeat(reader,writer))
                self.tasks.add(task)
        except Exception:
            writer.close();self.failed.set()

    async def heartbeat(self,reader,writer):
        seq=0
        try:
            while not self.finished:
                seq+=1; start=time.perf_counter()
                writer.write(struct.pack('!i',seq));await writer.drain()
                raw=await asyncio.wait_for(reader.readexactly(4),self.cfg['watchdog_s'])
                if struct.unpack('!i',raw)[0]!=seq: raise RuntimeError('Heartbeat fuera de secuencia')
                self.rtt.append((time.perf_counter()-start)*1000)
                await asyncio.sleep(max(0,self.cfg['heartbeat_s']-(time.perf_counter()-start)))
        except (OSError,asyncio.IncompleteReadError,asyncio.TimeoutError,RuntimeError):
            if not self.finished: self.failed.set()

    async def listen(self):
        for role,spec in self.cfg['robots'].items():
            for channel,portkey in [('cmd','puerto_eventos'),('hb','puerto_watchdog')]:
                server=await asyncio.start_server(lambda r,w,role=role,ch=channel:
                    self.accept(r,w,role,ch),self.cfg['pc_ip'],spec[portkey],limit=1024)
                self.servers.append(server)

    async def guarded(self,awaitable,timeout):
        action=asyncio.ensure_future(awaitable); failed=asyncio.create_task(self.failed.wait())
        try:
            done,_=await asyncio.wait([action,failed],timeout=timeout,return_when=asyncio.FIRST_COMPLETED)
            if failed in done: raise RuntimeError('Comunicación perdida: se detienen ambos programas')
            if action not in done: raise TimeoutError('Tiempo de espera agotado')
            return action.result()
        finally:
            for task in (action,failed):
                if not task.done(): task.cancel()
            await asyncio.gather(action,failed,return_exceptions=True)

    async def ready(self,role,seq):
        reader,_=self.clients[(role,'cmd')]
        line=(await reader.readline()).decode().strip()
        if line!=f'READY:{seq}': raise RuntimeError(f'{role}: respuesta inesperada {line!r}')
        self.log.append({'event':'ready','role':role,'phase':seq,'pc_time':time.perf_counter()})

    async def go(self,role,seq):
        _,writer=self.clients[(role,'cmd')]
        writer.write(struct.pack('!i',seq)); await writer.drain()
        self.log.append({'event':'go','role':role,'phase':seq,'pc_time':time.perf_counter()})

    async def close(self):
        self.finished=True
        for _,writer in self.clients.values(): writer.close()
        for task in self.tasks: task.cancel()
        await asyncio.gather(*self.tasks,return_exceptions=True)
        for server in self.servers: server.close();await server.wait_closed()
        Path('latencia_eventos.json').write_text(json.dumps({'events':self.log,'heartbeat_rtt_ms':self.rtt},indent=2))

    async def run(self,scripts,phases):
        try:
            await self.listen()
            async def upload(role):
                reader,writer=await asyncio.wait_for(asyncio.open_connection(self.cfg['robots'][role]['ip'],30002),3)
                try:
                    writer.write(scripts[role].encode());await writer.drain()
                finally: writer.close();await writer.wait_closed()
            await self.guarded(asyncio.gather(*(upload(r) for r in ('arco','dedo'))),10)
            async def wait_connections():
                while len(self.clients)<4: await asyncio.sleep(.01)
            await self.guarded(wait_connections(),20)
            await self.guarded(asyncio.gather(*(self.ready(r,-1) for r in ('arco','dedo'))),5)
            for seq,pair in enumerate(phases):
                # READY de ambos, incluida posición/velocidad del dedo, precede a cada fase.
                await self.guarded(asyncio.gather(*(self.go(r,seq) for r in ('dedo','arco'))),2)
                duration=max(len(q) for q in pair)*self.cfg['dt_servo_s']
                await self.guarded(asyncio.gather(*(self.ready(r,seq) for r in ('arco','dedo'))),duration+3)
                if seq%2: print(f'Nota {seq//2+1}/{len(phases)//2}',flush=True)
            self.finished=True
            await asyncio.gather(*(self.go(r,-2) for r in ('arco','dedo')))
        finally:
            await self.close()
        if self.rtt:
            print('RTT heartbeat p50/p95/máximo [ms]:',np.percentile(self.rtt,[50,95,100]).round(2))
