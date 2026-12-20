import os,subprocess,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import build_electrical

class ElectricalBuildTests(unittest.TestCase):
 def test_failed_link_preserves_existing_library(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory);(root/'bin').mkdir()
   old=root/'bin'/('agc-electrical'+('.dll' if os.name=='nt' else '.so'));old.write_bytes(b'previous valid library')
   with patch.object(build_electrical,'ROOT',root),patch.object(build_electrical,'generate_agc_compat',return_value=root/'agc_engine_compat.c'),patch.object(build_electrical.subprocess,'run',side_effect=subprocess.CalledProcessError(1,['cc'])):
    with self.assertRaises(subprocess.CalledProcessError):build_electrical.build()
   self.assertEqual(old.read_bytes(),b'previous valid library')
 def test_successful_build_is_staged_then_replaced(self):
  with tempfile.TemporaryDirectory() as directory:
   root=Path(directory)
   def link(args,**kwargs):
    target=Path(args[args.index('-o')+1]);self.assertNotEqual(target.parent,root/'bin');target.write_bytes(b'new library')
   with patch.object(build_electrical,'ROOT',root),patch.object(build_electrical,'generate_agc_compat',return_value=root/'agc_engine_compat.c'),patch.object(build_electrical.subprocess,'run',side_effect=link):
    build_electrical.build()
   self.assertEqual(len(list((root/'bin').iterdir())),3)
   self.assertTrue(all(p.read_bytes()==b'new library' for p in (root/'bin').iterdir()))
