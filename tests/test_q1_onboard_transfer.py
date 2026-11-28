"""Local fake transport: archive lifetime and bounded large-model transfer."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('onboard_transfer',ROOT/'scripts/q1/deploy-onboard.py');tool=importlib.util.module_from_spec(spec);spec.loader.exec_module(tool)
class TransferTests(unittest.TestCase):
 def test_archive_remains_readable_during_each_upload_then_is_cleaned(self):
  with tempfile.TemporaryDirectory() as folder:
   base=Path(folder);packages=[]
   for name in ['console','sdk']:
    p=base/name;p.mkdir();(p/'payload').write_text(name);(p/'SHA256SUMS').write_text('0'*64+'  payload\n');packages.append(p)
   key=base/'fixture-key';key.write_text('not an actual key');uploads=[]
   def transport(args,**kw):
    if args[0]=='scp':
     archive=Path(args[-2]);self.assertTrue(archive.is_file())
     with tarfile.open(archive) as t:self.assertEqual(set(t.getnames()),{'payload','SHA256SUMS'})
     self.assertGreater(kw['timeout'],240);uploads.append(archive)
    return subprocess.CompletedProcess(args,1 if args[0]=='ssh' and args[-1].startswith('test -d ') else 0,stdout='',stderr='')
   args=['deploy','--console-package',str(packages[0]),'--sdk-package',str(packages[1]),'--ssh-key',str(key),'--stage-only','--hoisted-sdk']
   with patch.object(sys,'argv',args),patch.object(tool.onboard,'verify_package',side_effect=['a'*64,'b'*64]),patch.object(tool.subprocess,'run',side_effect=transport):tool.main()
   self.assertEqual(len(uploads),2);self.assertTrue(all(not p.exists() for p in uploads))
