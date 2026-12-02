import asyncio
import copy
import json
import struct
import unittest
import numpy as np
from planificador import referencias
from cinematica import quintico,disco,Cinematica,dh
from robodk.robomath import Mat
from red import Coordinator,robot_script

CFG=json.load(open('config.json',encoding='utf-8'))


class GeometryTests(unittest.TestCase):
    def test_quintic(self):
        s=quintico(np.linspace(0,1,1001))
        self.assertTrue(np.all(np.diff(s)>=0))
        np.testing.assert_allclose(s[[0,-1]],[0,1])

    def test_phases_and_contact(self):
        B,F,phases=referencias(CFG)
        self.assertEqual(len(B),545)
        for start,end in phases[::2]:
            self.assertAlmostEqual(B[start,0,3],B[end-1,0,3])
        for (_,end),(start,_) in zip(phases[:-1],phases[1:]):
            np.testing.assert_allclose(B[end-1],B[start])
            np.testing.assert_allclose(F[end-1],F[start])
        H=disco([0,80,1000]);R=H[:3,:3];n=R.T@np.array([0.,-1.,0.])
        D=np.diag([55**2,55**2,15**2]);p=D@n/np.sqrt(n@D@n)
        np.testing.assert_allclose(H[:3,3]+R@p,[0,80,1000])

    def test_native_seed_and_lm(self):
        class FakeRobot:
            def JointLimits(self):return Mat([-360]*6),Mat([360]*6),0
            def SolveFK(self,q):return Mat(dh(np.deg2rad(q)).tolist())
            def SolveIK(self,H,prev):return Mat([10,-80,-60,20,70,0])
        model=Cinematica(FakeRobot());q=np.array([10,-80,-60,20,70,0.])
        result=model.solve(dh(np.deg2rad(q)),q+.01)
        np.testing.assert_allclose(result,q,atol=1e-7)

    def test_script(self):
        c=copy.deepcopy(CFG);c['robots']['arco']['masa_kg']=.2
        script=robot_script('arco',0,[[np.zeros((3,6))]*2],c,'test',[0]*6)
        self.assertIn('get_actual_joint_positions()',script)
        self.assertIn('get_actual_joint_speeds()',script)
        self.assertIn('socket_read_binary_integer(1,"hb",0.3)',script)
        self.assertIn('READY:0',script)


class NetworkTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.cfg=copy.deepcopy(CFG);self.cfg['pc_ip']='127.0.0.1'
        self.cfg['watchdog_s']=.15;self.cfg['heartbeat_s']=.02
        for r in ('arco','dedo'):
            self.cfg['robots'][r]['ip']='127.0.0.1'
            self.cfg['robots'][r]['puerto_eventos']=0
            self.cfg['robots'][r]['puerto_watchdog']=0
        self.co=Coordinator(self.cfg,'test');await self.co.listen()
        self.tasks=[];self.writers=[]
        for idx,(role,ch) in enumerate([('arco','cmd'),('arco','hb'),('dedo','cmd'),('dedo','hb')]):
            port=self.co.servers[idx].sockets[0].getsockname()[1]
            reader,writer=await asyncio.open_connection('127.0.0.1',port)
            writer.write(b'test\n');await writer.drain();self.writers.append(writer)
            if ch=='hb':self.tasks.append(asyncio.create_task(self.echo(reader,writer)))
            else:self.tasks.append(asyncio.create_task(self.robot(reader,writer,role)))
        while len(self.co.clients)<4:await asyncio.sleep(.001)

    async def echo(self,r,w):
        try:
            while True:w.write(await r.readexactly(4));await w.drain()
        except (asyncio.IncompleteReadError,ConnectionError):pass

    async def robot(self,r,w,role):
        try:
            w.write(b'READY:-1\n');await w.drain()
            for phase in range(2):
                value=struct.unpack('!i',await r.readexactly(4))[0]
                self.assertEqual(value,phase)
                if role=='dedo':await asyncio.sleep(.03)
                w.write(f'READY:{phase}\n'.encode());await w.drain()
        except asyncio.IncompleteReadError:pass

    async def asyncTearDown(self):
        await self.co.close()
        for w in self.writers:w.close()
        for t in self.tasks:t.cancel()
        await asyncio.gather(*self.tasks,return_exceptions=True)

    async def test_ready_before_bow(self):
        for seq in range(2):
            await self.co.guarded(asyncio.gather(*(self.co.ready(r,seq-1) for r in ('arco','dedo'))),1)
            await asyncio.gather(*(self.co.go(r,seq) for r in ('arco','dedo')))
        ready=[e for e in self.co.log if e['role']=='dedo' and e['event']=='ready' and e['phase']==0][0]
        go=[e for e in self.co.log if e['role']=='arco' and e['event']=='go' and e['phase']==1][0]
        self.assertLessEqual(ready['pc_time'],go['pc_time'])

    async def test_watchdog_loss(self):
        self.tasks[1].cancel() # Arco heartbeat echo stops.
        await asyncio.wait_for(self.co.failed.wait(),1)
        with self.assertRaises(RuntimeError):
            await self.co.guarded(asyncio.sleep(1),2)


if __name__=='__main__':unittest.main()
