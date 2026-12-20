import copy
import hashlib
import http.client
import json
from pathlib import Path
import threading
import tempfile
import sys
import unittest
from unittest.mock import patch
from http.server import ThreadingHTTPServer
from navigation_initialization import compile_bytes, compile_inputs, matrix_words, run_native, verify_record, procedure_bytes
from agc_p27 import matrix_bench, apply_physical_state
from original_runtime import OriginalSession
from server import make_handler

ROOT=Path(__file__).resolve().parents[1]


class NavigationInitializationTests(unittest.TestCase):
    def config(self):
        return json.loads((ROOT/'scenarios/dual-agc-initialization.json').read_text())

    def test_matrix_rejects_reflection_scale_and_nonfinite(self):
        for matrix in ([[[-1,0,0],[0,1,0],[0,0,1]],
                        [[1,0,0],[0,1,0],[0,0,2]],
                        [[1,0,0],[0,1,0],[0,0,float('nan')]],
                        [[True,0,0],[0,1,0],[0,0,1]], [[1,0,0]]]):
            with self.assertRaises(ValueError):matrix_words(matrix)
        r=matrix_words([[0,-1,0],[1,0,0],[0,0,1]])
        self.assertEqual(r['words'][2:4],[0o57777,0o77777])

    def test_record_rejects_changed_procedure_input_and_encoding(self):
        bundle=compile_bytes(json.dumps(self.config()).encode())
        raw=procedure_bytes(bundle)
        record=json.dumps(bundle).encode()
        self.assertEqual(verify_record(raw,record)['procedure_bytes_sha256'],hashlib.sha256(raw).hexdigest())
        with self.assertRaises(ValueError):verify_record(raw+b' ',record)
        for key in ('input_sha256','procedure_sha256','input_text','scope'):
            changed=copy.deepcopy(bundle);changed[key]+='changed'
            with self.assertRaises(ValueError):verify_record(raw,json.dumps(changed).encode())
        changed=copy.deepcopy(bundle);changed['encodings']['CM']['reference_matrix']['words'][0]=123
        with self.assertRaises(ValueError):verify_record(raw,json.dumps(changed).encode())

    def test_cli_checks_record_before_opening_runtime(self):
        import cfs_procedure
        bundle=compile_bytes(json.dumps(self.config()).encode())
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);procedure=root/'procedure.json';record=root/'record.json';output=root/'result.json'
            procedure.write_bytes(procedure_bytes(bundle)+b' ')
            record.write_text(json.dumps(bundle))
            with patch.object(sys,'argv',['cfs_procedure.py',str(procedure),'--output',str(output),
                                         '--initialization-record',str(record)]), patch.object(cfs_procedure,'run') as run:
                self.assertEqual(cfs_procedure.main(),1)
                run.assert_not_called()
            self.assertFalse(json.loads(output.read_text())['passed'])

    def test_bad_inputs_rejected_before_any_execution(self):
        for change in (lambda c:c.update(reference_frame='moon_fixed'),
                       lambda c:c['computers']['CM'].update(program='Luminary210'),
                       lambda c:c['computers'].pop('CM'),
                       lambda c:c.update(epoch_definition=''),
                       lambda c:c['computers']['LM']['states']['LM'].update(position_m=[1e20,0,0]),
                       lambda c:c['computers']['LM'].update(set_alignment_valid=True)):
            c=self.config();change(c)
            with self.assertRaises(ValueError):compile_inputs(c)

    def test_both_original_programs_accept_combined_schedule(self):
        bundle=compile_bytes(json.dumps(self.config()).encode())
        r=run_native(bundle)
        self.assertTrue(r['passed'],r.get('error'))
        self.assertEqual(len(r['checks']),len(bundle['procedure']['checks']))
        self.assertEqual(set(r['images']),{'LM','CM'})
        lm=r['final_computers']['LM']['state'];cm=r['final_computers']['CM']['state']
        self.assertNotEqual(lm['pgns_initialization']['reference_matrix'],cm['pgns_initialization']['reference_matrix'])
        for state in (lm,cm):
            self.assertEqual(state['dsky']['program'],'00')
            self.assertEqual(state['pgns_initialization']['reference_matrix_valid'],0)

    def test_artemis_cancel_and_earth_state(self):
        self.assertTrue(matrix_bench('Artemis072')['passed'])
        s=OriginalSession()
        try:
            s.command({'command':'load','program':'Artemis072'})
            s.command({'command':'step','seconds':2})
            for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):
                s.command({'command':'key','key':key})
            r=apply_physical_state(s,'CSM',[7000000,-200,400],[0,7500,-100],123.45,'earth')
            self.assertTrue(r['passed'])
            self.assertEqual(r['identifier_octal'],'00001')
            self.assertTrue(r['other_vehicle_unchanged'])
        finally:s.close()

    def test_browser_preparation_and_exact_download_hash(self):
        # No Mission or engine instance: this endpoint must only prepare inputs.
        server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(None))
        worker=threading.Thread(target=server.serve_forever);worker.start()
        def request(raw,origin=None):
            c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=5)
            headers={'Content-Type':'application/json'}
            if origin:headers['Origin']=origin
            c.request('POST','/api/navigation/prepare',raw,headers)
            r=c.getresponse();result=r.status,json.loads(r.read());c.close();return result
        try:
            config=self.config();config['provenance']='Synthetic test: étoile, not a flight source'
            raw=json.dumps(config,ensure_ascii=False).encode('utf-8')
            status,bundle=request(raw);self.assertEqual(status,200)
            self.assertEqual(bundle['input_sha256'],hashlib.sha256(raw).hexdigest())
            self.assertEqual(bundle['procedure_sha256'],hashlib.sha256(bundle['procedure_text'].encode()).hexdigest())
            self.assertEqual(json.loads(bundle['procedure_text']),bundle['procedure'])
            self.assertEqual(request(raw,'https://example.invalid')[0],403)
            self.assertEqual(request(b'{}')[0],400)
            self.assertEqual(request(b' '*32769)[0],400)
        finally:server.shutdown();server.server_close();worker.join(3)


if __name__=='__main__':unittest.main()
