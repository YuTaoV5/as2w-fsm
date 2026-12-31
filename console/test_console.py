"""Offline checks. Add --sim to exercise the real local MuJoCo harness."""
import copy
import http.client
import io
import json
import pathlib
import subprocess
import sys
import tarfile
import tempfile
import threading
import unittest
from unittest.mock import patch

import app
import domain as d
import start

SIM='--sim' in sys.argv
if SIM:sys.argv.remove('--sim')

class TestProfiles(unittest.TestCase):
    def setUp(self):
        self.p=copy.deepcopy(d.BASE)

    def test_axis_and_boost(self):
        self.assertEqual(d.speeds(self.p,[.05,.05,.05],False)[1],[0,0,0])
        for a,expected in (([1,1,1],[2.1,.42,1.05]),([-1,-1,-1],[-.7,-.42,-1.05])):
            self.assertEqual([round(v,5) for v in d.speeds(self.p,a,False)[1]],expected)
        self.assertEqual(d.speeds(self.p,[1,0,0],True)[1],[3,0,0])
        self.p['boost']=False
        self.assertAlmostEqual(d.speeds(self.p,[1,0,0],True)[1][0],2.1)
        self.p['wheel']=52
        self.assertAlmostEqual(d.speeds(self.p,[1,0,0],True)[1][0],2.1)
        for invalid in ([float('nan'),0,0],[1.1,0,0],[0,True,0]):
            with self.assertRaises(ValueError):d.speeds(self.p,invalid,False)

    def test_button_samples(self):
        for k in d.ACTIONS:self.assertEqual(d.translate(self.p,d.mask(k)),k)
        self.p['bindings'].update(flat='Up',boost='L1')
        self.assertEqual(d.translate(self.p,4096),'flat')
        self.assertEqual(d.translate(self.p,512),'unbound')
        self.assertEqual(d.translate(self.p,2),'boost')
        self.assertEqual(d.translate(self.p,514),'rear')
        self.assertEqual(d.translate(self.p,514|1024),'stop')
        self.assertEqual(d.translate(self.p,0),'idle')

    def test_invalid_profiles(self):
        for k,val in [('forward',101),('side',-1),('wheel',True),('model','../other'),('deadzone',31),('id',1)]:
            with self.assertRaises(ValueError):d.validate(dict(self.p,**{k:val}))
        for k,val in [('flat','A'),('stop','B'),('am097','Up'),('flip','R1+Y')]:
            with self.assertRaises(ValueError):d.validate(dict(self.p,bindings=dict(self.p['bindings'],**{k:val})))
        with self.assertRaises(ValueError):d.parse(b'{"x":2,"x":3}')

    def test_rollback_and_conflict(self):
        with tempfile.TemporaryDirectory() as path:
            store=d.Store(path)
            base=store.status()['id']
            custom=store.save(dict(self.p,side=32),base)['id']
            self.assertNotEqual(base,custom)
            with self.assertRaises(d.Conflict):store.save(self.p,base)
            self.assertEqual(d.Store(path).status()['id'],custom)
            self.assertEqual(store.save(store.load(base),custom)['id'],base)
            self.assertEqual(len(store.status()['history']),2)
            with self.assertRaises(ValueError):store.load('../test')
            (store.root/(custom+'.json')).write_bytes(d.packed(self.p))
            with self.assertRaises(ValueError):store.load(custom)

    def test_closed_trace(self):
        with tempfile.TemporaryDirectory() as folder:
            f=pathlib.Path(folder)/'test.jsonl'
            f.write_bytes(b'{"event":"KEY","keys":512,"axes":[0,0,0,0,0]}\nxxx\n{"event":"TX_CLOSED","state":"GLIDE"}\n{"ev')
            with patch.object(d,'files',return_value={'test':f}):
                t=d.trace(True,'test')
                self.assertEqual(t['bad'],1)
                self.assertEqual(t['rows'][0]['axes'],[0,0,0])
                self.assertIn('结束',t['status'])
                self.assertTrue(d.trace(True,'test',t['stamp'])['unchanged'])
                with self.assertRaises(ValueError):d.trace(True,'..')

    def test_package_allowlist(self):
        ver,blob=start.package()
        with tarfile.open(fileobj=io.BytesIO(blob)) as buf:
            self.assertEqual(set(buf.getnames()),{'FILES.sha256','domain.py','app.py','catalog.json',
                             'web/index.html','web/style.css','web/ui.js','debug.json'})
            self.assertEqual(ver,d.digest(buf.extractfile('FILES.sha256').read()))

    def test_onboard_flat_candidate(self):
        import models
        import shutil
        with tempfile.TemporaryDirectory() as folder:
            m=pathlib.Path(folder)/'candidate_test'
            m.mkdir()
            for src in ('exported/policy.onnx','params/deploy.yaml','contract.json'):
                shutil.copyfile(models.FLAT/src,m/pathlib.Path(src).name)
            base=models.config(models.FLAT)
            item=models.inspect_extra(m,base)
            self.assertTrue(item['selectable'])
            (m/'task.json').write_bytes(d.packed(dict(scope='sim_only',id=m.name,
                sha256={f:models.sha(m/f) for f in ('policy.onnx','contract.json','deploy.yaml')})))
            with patch.object(models,'EXTRA',m.parent):
                rebuilt=models.build()
                self.assertEqual(d.baseline(rebuilt),d.baseline(d.catalog()))
            (m/'deploy.yaml').write_text('step_dt: 42',encoding='utf8')
            with self.assertRaises(ValueError):models.inspect_extra(m,base)

    def test_server_boundaries(self):
        with tempfile.TemporaryDirectory() as path,app.server(0,board=True,key='x'*64,folder=path) as server:
            threading.Thread(target=server.serve_forever,daemon=True).start()
            def req(route,**kwargs):
                con=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
                headers={'X-Console':server.token,'Origin':'http://127.0.0.1:%d'%server.server_port,
                         'Content-Type':'application/json'}
                headers.update(kwargs)
                con.request('POST',route,b'{}',headers)
                r=con.getresponse()
                r.read()
                con.close()
                return r.status
            try:
                self.assertEqual(req('/api/open'),200)
                self.assertEqual(req('/api/open',Origin='http://rogue.invalid'),403)
                self.assertEqual(req('/api/open',Host='rogue.invalid'),403)
                self.assertEqual(req('/api/save',**{'X-Console':''}),403)
                for route in ('/api/run','/api/dds','/api/sim','/api/close','/api/exec','/api/../app.py'):
                    self.assertEqual(req(route),404)
            finally:server.shutdown()

    @unittest.skipUnless(SIM,'--sim')
    def test_integration(self):
        p=self.p
        p.update(forward=43,wheel=82)
        p['bindings']['flat']='Up'
        for key in ['flat','boost','rear','flip','am100','stop']:
            with self.subTest(key=key):
                r=app.simulate(dict(profile=p,combo=p['bindings'][key],axes=[.32,0,0],boost=False,seed=101))
                print(key,r['ok'],[e[1] for e in r['events']],flush=True)
                self.assertTrue(r['ok'],r)
                self.assertEqual(r['action'],key)
                self.assertEqual(r['scope'],'SIM_ONLY')
                if key in ('flat','boost'):
                    self.assertAlmostEqual(r['after']/r['before'],.82,places=5)
                    self.assertAlmostEqual(r['command'][0],.4128 if key=='flat' else .96,places=5)
                if key=='flip':
                    self.assertEqual([e[1] for e in r['events']][-4:],['RETURN','STAND','FLIP','STAND'])

if __name__=='__main__':unittest.main()
