import hashlib,importlib.util,json,tempfile,unittest
from pathlib import Path
spec=importlib.util.spec_from_file_location('teleop_export',Path(__file__).resolve().parents[1]/'scripts/q1/export-teleop-collection.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
class ExportTests(unittest.TestCase):
    def test_checksums_identity_and_incomplete_tail(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp);pc=root/'pc';policy=root/'policy';sdk=root/'sdk'
            for p in [pc,policy,sdk]:p.mkdir()
            summary=root/'summary.json';summary.write_text(json.dumps({'status':'complete','collection_id':'sample'}))
            (pc/'collection.json').write_text('{"collection_id":"sample"}')
            (pc/'summary.json').write_text('{"complete":true}')
            raw=b'{"packet":1}\n';(pc/'raw-000.jsonl').write_bytes(raw)
            (pc/'SHA256SUMS').write_text(hashlib.sha256(raw).hexdigest()+'  raw-000.jsonl\n')
            (policy/'part.jsonl').write_bytes(b'{"inference":1}\n');(sdk/'part.jsonl').write_bytes(b'{"feedback":1}\n{"unfinished":')
            result=module.seal(summary,pc,policy,sdk,root/'export')
            self.assertFalse(result['dataset_complete']);self.assertFalse(result['training_ready'])
            self.assertEqual((root/'export/sdk/part.jsonl').read_bytes(),b'{"feedback":1}\n')
            (sdk/'part.jsonl').write_bytes(b'{"feedback":1}\n')
            complete=module.seal(summary,pc,policy,sdk,root/'complete')
            self.assertTrue(complete['dataset_complete']);self.assertEqual(complete['alignment_quality'],'unknown')
            self.assertFalse(complete['training_ready'])
            (pc/'raw-000.jsonl').write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError,'checksum'):module.seal(summary,pc,policy,sdk,root/'invalid')
