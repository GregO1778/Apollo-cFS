import http.client
import json
import threading
import unittest
from http.server import ThreadingHTTPServer
from server import make_handler


class BackendShutdownTests(unittest.TestCase):
    def test_shutdown_rejects_foreign_origin_and_requires_explicit_json(self):
        server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(None))
        worker=threading.Thread(target=server.serve_forever);worker.start()
        def request(body,origin=None):
            c=http.client.HTTPConnection('127.0.0.1',server.server_port,timeout=3)
            headers={'Content-Type':'application/json'}
            if origin:headers['Origin']=origin
            c.request('POST','/api/backend/shutdown',json.dumps(body),headers)
            r=c.getresponse();result=(r.status,json.loads(r.read()));c.close();return result
        try:
            self.assertEqual(request({'command':'shutdown'},'https://example.invalid')[0],403)
            self.assertEqual(request({'command':'state'})[0],400)
            self.assertTrue(worker.is_alive())
            self.assertEqual(request({'command':'shutdown'}),(202,{'shutdown_requested':True}))
            worker.join(3);self.assertFalse(worker.is_alive())
        finally:server.shutdown();server.server_close();worker.join(3)


if __name__=='__main__':unittest.main()
