import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
ROOT=Path(__file__).resolve().parents[1]

class RadarCduOutputTests(unittest.TestCase):
    def test_pinned_defect_and_source_preserving_correction(self):
        spec=importlib.util.spec_from_file_location("agc_compat",ROOT/"original/agc_compat.py")
        module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
        cc=os.environ.get("CC") or (r"C:\\Strawberry\\c\\bin\\gcc.exe" if os.name=="nt" else shutil.which("gcc"))
        vendor=ROOT/"original/vendor/yaAGC"
        with tempfile.TemporaryDirectory() as directory:
            temp=Path(directory)
            # Generator receives the pinned source tree but writes only in scratch.
            (temp/"vendor/yaAGC").mkdir(parents=True)
            shutil.copy2(vendor/"agc_engine.c",temp/"vendor/yaAGC/agc_engine.c")
            shutil.copy2(vendor.parent/"UPSTREAM.json",temp/"vendor/UPSTREAM.json")
            corrected=module.generate(temp)
            for name,source,expected in (("original",vendor/"agc_engine.c",1),("corrected",corrected,0)):
                binary=temp/(name+(".exe" if os.name=="nt" else ""))
                subprocess.run([cc,"-O2","-fcommon","-I"+str(vendor),str(ROOT/"tests/radar_cdu_output_test.c"),
                                str(source),str(vendor/"agc_engine_init.c"),"-o",str(binary),"-lm"],check=True)
                result=subprocess.run([str(binary),str(ROOT/"original/programs/Luminary210/Luminary210.bin")],
                                      capture_output=True,text=True)
                self.assertEqual(result.returncode,expected,result.stdout+result.stderr)
            (temp/"vendor/yaAGC/agc_engine.c").write_text("modified")
            with self.assertRaisesRegex(ValueError,"hash"):module.generate(temp)

if __name__=="__main__":unittest.main()
