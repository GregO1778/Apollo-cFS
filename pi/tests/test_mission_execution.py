import copy
import json
from pathlib import Path
import tempfile
import unittest
from mission_execution import execute,inspect_trace,validate_plan
from historical_comparison import compare,verify_source


def plan():
    return dict(schema=1,name='Synthetic controller test',basis='Unit fixture, no historical claim',session_id='test',initial_sequence=0,initial_revision=0,
        phases=[dict(name='coast',procedure=dict(name='coast',duration=.02,events=[],checks=[dict(at=.02,computer='LM',path=['paused'],equals=1)]))])


class FakeConsole:
    def __init__(self):
        self.state=dict(runtime='Linux cFS original engines',session_id='test',sequence=0,revision=0,connected=True,busy=False,fault=None,all_computers_paused=True)
        self.calls=[];self.fail=False;self.bad_sequence=False;self.pause_fail=False
    def call(self,path,body=None):
        self.calls.append(body)
        if body is None:return copy.deepcopy(self.state)
        if body['command']=='pause_request':
            if self.pause_fail:raise TimeoutError('pause acknowledgement lost')
            return dict(state=copy.deepcopy(self.state))
        if self.fail:raise TimeoutError('procedure acknowledgement lost')
        self.state['revision']+=1;self.state['sequence']+=0 if self.bad_sequence else 1
        self.state['last_procedure']=dict(passed=True)
        return dict(ok=True,state=copy.deepcopy(self.state))


class ExecutionTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup);self.path=Path(self.tmp.name)/'trace.jsonl';self.console=FakeConsole()
    def test_records_success_without_historical_claim(self):
        r=execute(plan(),self.path,self.console)
        self.assertTrue(r['procedure_execution_passed']);self.assertFalse(r['historical_execution_verified'])
        report=inspect_trace(self.path);self.assertTrue(report['integrity_passed']);self.assertFalse(report['authenticated'])
        self.assertEqual(report['records']['receipt'],1)
    def test_stale_plan_does_not_touch_hardware(self):
        p=plan();p['initial_revision']=1;r=execute(p,self.path,self.console)
        self.assertFalse(r['procedure_execution_passed']);self.assertEqual(self.console.calls,[None])
    def test_timeout_preserves_request_and_pauses_without_retry(self):
        self.console.fail=True;r=execute(plan(),self.path,self.console)
        self.assertFalse(r['procedure_execution_passed']);self.assertEqual(len(self.console.calls),3)
        self.assertEqual(self.console.calls[-1]['command'],'pause_request');self.assertTrue(inspect_trace(self.path)['integrity_passed'])
    def test_incomplete_advance_fails(self):
        self.console.bad_sequence=True;self.assertFalse(execute(plan(),self.path,self.console)['procedure_execution_passed'])
    def test_pause_failure_invalidates_success(self):
        self.console.pause_fail=True;self.assertFalse(execute(plan(),self.path,self.console)['procedure_execution_passed'])
    def test_existing_trace_preserved(self):
        self.path.write_text('existing')
        with self.assertRaises(FileExistsError):execute(plan(),self.path,self.console)
        self.assertEqual(self.path.read_text(),'existing');self.assertEqual(self.console.calls,[])
    def test_tampering_and_truncation_rejected(self):
        execute(plan(),self.path,self.console);original=self.path.read_text()
        self.path.write_text(original.replace('Synthetic controller','Altered controller'))
        with self.assertRaises(ValueError):inspect_trace(self.path)
        self.path.write_text('\n'.join(original.splitlines()[:-1])+'\n')
        with self.assertRaises(ValueError):inspect_trace(self.path)
    def test_bad_later_phase_rejected_before_execution(self):
        p=plan();p['phases'].append(dict(name='bad',procedure={}))
        with self.assertRaises(ValueError):execute(p,self.path,self.console)
        self.assertFalse(self.path.exists());self.assertEqual(self.console.calls,[])
    def test_duplicate_phase_rejected(self):
        p=plan();p['phases']*=2
        with self.assertRaises(ValueError):validate_plan(p)


class HistoricalReferenceTests(unittest.TestCase):
    def setUp(self):
        self.reference=json.loads((Path(__file__).resolve().parents[1]/'references/apollo17-checkpoints.json').read_text())
        self.run=copy.deepcopy(self.reference);self.run.update(tolerances=dict(seconds=1,altitude_m=1,speed_m_s=1,flight_path_deg=.1),tolerance_basis='Synthetic comparator regression')
    def test_reference_duplicates_empty_nan_and_negative_speed_rejected(self):
        for mutate in (lambda r:r.update(events=[]),lambda r:r['events'].append(r['events'][0]),lambda r:r['events'][0].update(seconds=float('nan')),lambda r:r['events'][0].update(speed_m_s=-1)):
            r=copy.deepcopy(self.reference);mutate(r)
            with self.assertRaises(ValueError):compare(r,self.run)
    def test_matching_fixture_never_verifies_execution(self):
        r=compare(self.reference,self.run);self.assertTrue(r['comparison_passed']);self.assertFalse(r['historical_execution_verified']);self.assertFalse(r['full_mission_validated'])
        source=Path(__file__).resolve().parents[1]/'references/Apollo17-mission-report.pdf'
        self.assertEqual(verify_source(self.reference,source),self.reference['sha256'])
        bad=copy.deepcopy(self.reference);bad['sha256']='0'*64
        with self.assertRaises(ValueError):verify_source(bad,source)
    def test_signed_residual_and_tolerance_failure(self):
        self.run['events'][0]['altitude_m']-=2;r=compare(self.reference,self.run)
        self.assertFalse(r['comparison_passed']);self.assertEqual(r['checks'][0]['residuals']['altitude_m'],-2)


if __name__=='__main__':unittest.main()
