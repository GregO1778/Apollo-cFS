import hashlib,json,subprocess,sys,tempfile,unittest
from pathlib import Path
from agc_state_units import state_words
from p27_inputs import physical_procedure
from procedure_schedule import validate

class PhysicalProcedureTests(unittest.TestCase):
    def test_signed_vector_and_csm_destination(self):
        r=state_words([1747400,0,0],[0,-1600,0],0)
        for target,field in [('LM','lm_state_vector'),('CSM','csm_state_vector')]:
            p=physical_procedure(r,target);validate(p)
            self.assertEqual(len(p['checks']),16)
            self.assertEqual([c['equals'] for c in p['checks'][:14]],r['words'])
            self.assertTrue(all(c['path'][2]==field for c in p['checks'][:14]))
            self.assertTrue(all(e['computer']=='LM' for e in p['events']))
    def test_export_records_exact_source_and_procedure_hashes(self):
        root=Path(__file__).resolve().parents[1]
        source=root/'scenarios/lunar-state-vector-bench.json'
        with tempfile.TemporaryDirectory() as folder:
            output=Path(folder)/'procedure.json'
            subprocess.run([sys.executable,str(root/'agc_state_units.py'),str(source),'--cfs-procedure','--output',str(output)],check=True,capture_output=True)
            proof=json.loads(output.with_suffix('.provenance.json').read_text())
            self.assertEqual(proof['input_sha256'],hashlib.sha256(source.read_bytes()).hexdigest())
            self.assertEqual(proof['procedure_sha256'],hashlib.sha256(output.read_bytes()).hexdigest())
            self.assertFalse(proof['mission_values_validated'])

if __name__=='__main__':unittest.main()
