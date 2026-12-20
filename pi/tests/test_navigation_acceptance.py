import json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
import navigation_acceptance

ROOT=Path(__file__).resolve().parents[1]
class AcceptanceControllerTests(unittest.TestCase):
    def test_cfs_result_requires_additional_assessment(self):
        for mode,file in [('lm-alignment','scenarios/cfs-lm-star-alignment.native.json'),('v47-transfer','validation/native-v47-navigation.json')]:
            sample=json.loads((ROOT/file).read_text())
            with patch('cfs_procedure.run',return_value=sample) as run:
                result=navigation_acceptance.execute(mode)
                self.assertTrue(result['passed'])
                self.assertTrue(result['acceptance_assessment']['passed'])
                self.assertEqual(run.call_args.kwargs['navigation'],mode=='v47-transfer')
        sample=json.loads((ROOT/'validation/native-v47-navigation.json').read_text())
        sample['receiver_history']=[]
        with patch('cfs_procedure.run',return_value=sample):
            self.assertFalse(navigation_acceptance.execute('v47-transfer')['passed'])

    def test_native_timing_cli_does_not_rewrite_pinned_inputs(self):
        import v47_navigation
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);output=root/'result.json'
            with patch.object(v47_navigation,'ROOT',root),patch.object(v47_navigation,'procedure',return_value={}),patch.object(v47_navigation,'run_native',return_value={'passed':True}),patch('sys.argv',['v47_navigation.py','--native','--output',str(output)]):
                self.assertEqual(v47_navigation.main(),0)
            self.assertEqual(json.loads(output.read_text()),{'passed':True})
            self.assertFalse((root/'scenarios').exists())

    def test_changed_procedure_rejected_before_opening_runtime(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'scenarios').mkdir()
            (root/'scenarios/cfs-lm-star-alignment.json').write_text('{}')
            with patch.object(navigation_acceptance,'ROOT',root),patch('cfs_procedure.run') as run:
                with self.assertRaises(ValueError):navigation_acceptance.execute('lm-alignment')
                run.assert_not_called()
if __name__=='__main__':unittest.main()
