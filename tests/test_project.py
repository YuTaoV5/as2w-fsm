"""Offline packaging regression. Never initializes a DDS participant."""
import hashlib
import tarfile
import tempfile
from unittest.mock import patch
import subprocess
import sys
import unittest
from pathlib import Path

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from src.project import build, read, sha, layout, PROFILES
from src.registry import tasks
from orin.bundle import members, BANK, AM
from orin import bundle
from workstation.stage import unpack


class Project(unittest.TestCase):
    def test_release_images(self):
        lock=layout()
        for key in PROFILES:
            with self.subTest(key=key):
                parent=build(key)
                for name,src in lock['profiles'][key]['files'].items():
                    self.assertEqual(sha(parent/'field'/name),lock['hashes'][src])
                self.assertFalse((parent/'field/libfsm_ort.so').exists())

    def test_preflight_offline(self):
        for key in PROFILES[:3]:
            cmd=[sys.executable,'-B',str(ROOT/'workstation/field.py'),key,'validate']
            res=subprocess.run(cmd,capture_output=True,timeout=100)
            self.assertEqual(res.returncode,0,res.stderr)
            self.assertIn(b'57 pins' if key=='glide_r2' else b'59 pins',res.stdout)

    def test_different_am7_snapshots(self):
        def manifest(key):
            return read(ROOT/'config/releases'/key/'orin_release.json')
        board,local=map(manifest,('am7_board','am7_hw'))
        self.assertEqual(board['policy_id'],local['policy_id'])
        self.assertTrue(board['runtime']['field_session.py'].startswith('fbf69d1e'))
        self.assertTrue(local['runtime']['field_session.py'].startswith('c1e24abd'))
        self.assertNotEqual(board['contract_sha256'],local['contract_sha256'])

    def test_assembly(self):
        for key in PROFILES[:3]:
            files,links=members(key)
            self.assertFalse(set(files)&set(links))
            self.assertFalse(any(p.endswith('.jsonl') for p in files))
            self.assertTrue(any(p.endswith('core/lib/libddsc.so') for p in links))
            self.assertEqual((AM+'/'+BANK+'/SHA256SUMS') in files,key.startswith('am7'))
            self.assertTrue(all(p.is_file() for p in files.values()))
        with self.assertRaises(ValueError):members('sim03')

    def test_menu(self):
        registry=tasks()
        clips={v['clip'] for v in registry.values() if v['driver']=='anymotion'}
        self.assertEqual(clips,{94,96,97,100,101,103,104})
        self.assertEqual(registry['glide_d']['weights'],'weights/glide_d.onnx')

    def test_archive(self):
        with tempfile.TemporaryDirectory() as output, patch.object(bundle, 'BUILD', Path(output)):
            key='glide_r2'
            archive=bundle.package(key)
            files,links=members(key)
            with tarfile.open(archive) as tar:
                self.assertEqual(set(tar.getnames()), set(files)|set(links)|{key+'.sha256'})
                for row in tar.extractfile(key+'.sha256').read().decode().splitlines():
                    h,name=row.split('  ',1)
                    self.assertEqual(h,hashlib.sha256(tar.extractfile(name).read()).hexdigest())
                for path,target in links.items():
                    self.assertTrue(tar.getmember(path).issym())
                    self.assertEqual(tar.getmember(path).linkname,target)
                    self.assertTrue(tar.extractfile(path).read(1))
            script=unpack(key,sha(archive))
            self.assertIn('mktemp -d',script)
            self.assertNotIn('field_session',script)
            with self.assertRaises(ValueError):unpack('sim03',sha(archive))
            with self.assertRaises(ValueError):unpack(key,'bad digest')

    def test_onnx_interfaces(self):
        import onnx
        for name,item in tasks().items():
            with self.subTest(task=name):
                model=onnx.load(ROOT/item['weights'],load_external_data=False)
                def dims(t):
                    # These three exports declare a symbolic batch; inference uses one.
                    dimensions = list(t.type.tensor_type.shape.dim)
                    if name in {"dr199","glide_d","land_mode2"}:
                        self.assertEqual(dimensions[0].dim_param,"batch")
                        return [1]+[d.dim_value for d in dimensions[1:]]
                    return [d.dim_value for d in dimensions]
                inputs=', '.join(t.name+str(dims(t)).replace(' ','') for t in model.graph.input)
                self.assertEqual(inputs,item['input'])
                self.assertEqual([t.name for t in model.graph.output],
                                 [item['output']]+item.get("auxiliary_outputs",[]))
                self.assertEqual(dims(model.graph.output[0]),[1,16])

if __name__=='__main__':
    unittest.main(verbosity=2)
