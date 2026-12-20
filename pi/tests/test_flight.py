import binascii
import ctypes as C
import json
import math
from pathlib import Path
import random
import socket
import tempfile
import threading
import time
import unittest
from urllib.request import Request, urlopen
from urllib.error import HTTPError
from http.server import ThreadingHTTPServer
from flight import Flight, LIB
from protocol import encode, decode, StreamDecoder
from server import Mission, make_handler

class MathTests(unittest.TestCase):
    def test_ones_complement_all_integers(self):
        w=C.c_uint16()
        for v in range(-16383,16384):
            self.assertEqual(LIB.agc_encode(v,C.byref(w)),1)
            self.assertEqual(LIB.agc_decode(w.value),v)
        self.assertEqual(LIB.agc_encode(16384,C.byref(w)),0)
        self.assertEqual(LIB.agc_encode(-16384,C.byref(w)),0)
    def test_signed_zeros_and_end_around_carry(self):
        self.assertEqual(LIB.agc_decode(0x7fff),0)
        self.assertEqual(LIB.agc_add(1,0x7ffe),0x7fff)
        self.assertEqual(LIB.agc_add(0x7ffe,0x7ffe),0x7ffd)
        self.assertEqual(LIB.agc_add(0x3fff,1),0x4000)
    def test_tmr_single_channel_upsets(self):
        rng=random.Random(11);fault=C.c_uint16()
        for i in range(600):
            word=rng.getrandbits(32);words=[word]*3;bad=i%3;words[bad]^=1<<(i%32)
            self.assertEqual(LIB.lvdc_vote(*words,C.byref(fault)),word)
            self.assertEqual(fault.value,1<<bad)
    def test_tmr_disagreement_not_false_consensus(self):
        fault=C.c_uint16();v=LIB.lvdc_vote(1,2,4,C.byref(fault))
        self.assertEqual(v,0);self.assertEqual(fault.value,7)
    def test_deda_fraction_digit_order(self):
        a=C.c_uint16();f=C.c_double()
        for text,expected in [(b'+40000',.5),(b'-40000',-.5),(b'+00001',1/32768),(b'+77777',32767/32768)]:
            self.assertEqual(LIB.ags_parse(b'400',text,C.byref(a),C.byref(f)),1)
            self.assertEqual(a.value,256);self.assertEqual(f.value,expected)
    def test_deda_invalid(self):
        a=C.c_uint16();f=C.c_double()
        for address,text in [(b'800',b'+40000'),(b'40',b'+40000'),(b'400',b'+80000'),(b'400',b'40000'),(b'400',b'?40000'),(b'400',b'+400000')]:
            self.assertEqual(LIB.ags_parse(address,text,C.byref(a),C.byref(f)),0)
    def test_ags_18bit(self):
        for value in [-1,-.5,0,.5,131071/131072]:
            self.assertAlmostEqual(LIB.ags_decode(LIB.ags_encode(value)),value,places=6)
    def test_crc_known_vector(self):
        self.assertEqual(LIB.apollo_crc(b'123456789',9),0x29b1)
    def test_display_bounds(self):
        out=C.create_string_buffer(8)
        for value,text in [(35.2,b'+00035'),(-1.5,b'-00002'),(-0.0,b'-00000'),(99999,b'+99999')]:
            self.assertEqual(LIB.dsky_format(value,out),1);self.assertEqual(out.value,text)
        for value in [100000,float('nan'),float('inf')]:self.assertEqual(LIB.dsky_format(value,out),0)

class ScenarioTests(unittest.TestCase):
    def land(self,radar=False):
        f=Flight();f.command('program',63)
        if radar:f.command('radar',1)
        phases=set()
        for _ in range(1600):
            f.tick(10);s=f.snapshot();phases.add(s['program'])
            self.assertTrue(0<=s['throttle']<=100)
            self.assertTrue(all(math.isfinite(v) for v in s['position']+s['velocity']))
            if s['contact']:break
        self.assertTrue(s['contact']);self.assertFalse(s['crashed']);self.assertEqual(phases,{63,64,65})
        self.assertLess(abs(s['touchdown_v']),1.2);self.assertLess(s['touchdown_horizontal'],.1)
        self.assertEqual(s['throttle'],0);self.assertGreater(s['fuel'],0)
        return s
    def test_nominal_landing(self):self.land()
    def test_radar_overload_keeps_guidance(self):
        a=self.land();b=self.land(True)
        self.assertEqual(a['touchdown_v'],b['touchdown_v']);self.assertGreater(b['dropped'],0);self.assertEqual(b['alarm'],1202)
    def test_abort_authority_latched(self):
        f=Flight();f.command('program',63);f.tick(500);f.command('abort');f.tick(4000);s=f.snapshot()
        self.assertEqual(s['authority'],2);self.assertGreater(s['velocity'][2],20);self.assertEqual(s['throttle'],100)
        with self.assertRaises(ValueError):f.command('program',63)
        with self.assertRaises(ValueError):f.command('abort')
    def test_abort_escape_does_not_claim_orbit(self):
        f=Flight();f.command('abort');f.tick(40000);s=f.snapshot()
        self.assertEqual(s['ags_mode'],2);self.assertEqual(s['engine'],0);self.assertIn('orbit not established',s['event'])
    def test_dsky_standard_program_entry(self):
        f=Flight()
        for key in ['VERB','3','7','ENTER','6','3','ENTER']:f.key(key)
        self.assertEqual(f.snapshot()['program'],63)
    def test_dsky_document_alias(self):
        f=Flight()
        for key in ['VERB','3','7','NOUN','6','3','ENTER']:f.key(key)
        self.assertEqual(f.snapshot()['program'],63)
    def test_dsky_incomplete_sets_operator_error(self):
        f=Flight();f.key('VERB');f.key('3')
        with self.assertRaises(ValueError):f.key('ENTER')
        self.assertEqual(f.snapshot()['op_error'],1);f.key('CLR');self.assertEqual(f.snapshot()['op_error'],0)
    def test_monitor(self):
        f=Flight()
        for key in ['VERB','1','6','NOUN','6','8','ENTER']:f.key(key)
        self.assertEqual(f.snapshot()['noun'],68)
    def test_deda_command(self):
        f=Flight();f.deda('400','+40000');self.assertEqual(f.snapshot()['deda_value'],.5)
    def test_reject_nonfinite_and_out_of_range(self):
        f=Flight()
        for name,a,b in [('program',float('nan'),0),('program',1e300,0),('jet',16,1),('jet',1,3),('tmr',3,0),('tmr',0,-1),('radar',2,0)]:
            with self.assertRaises(ValueError):f.command(name,a,b)
    def test_redesignation_phase_gate(self):
        f=Flight()
        with self.assertRaises(ValueError):f.command('target',100,0)
        f.command('program',63);f.tick(6500);f.command('target',100,-100)
        self.assertEqual(f.snapshot()['target'],[100,-100,0])
    def test_handoff_does_not_mix_reference_frames(self):
        f=Flight();before=f.snapshot();f.command('handoff');s=f.snapshot()
        self.assertEqual(s['orbit_position'][0],6571000);self.assertEqual(s['position'],before['position'])
        self.assertEqual(s['program'],11)
        with self.assertRaises(ValueError):f.command('program',63)
    def test_handoff_rejected_during_descent(self):
        f=Flight();f.command('program',63)
        with self.assertRaises(ValueError):f.command('handoff')
    def test_jet_inhibit_and_stuck_open(self):
        f=Flight();f.command('program',63);f.command('jet',0,2);f.tick(100);s=f.snapshot()
        self.assertEqual(s['jets']&1,0);self.assertEqual(s['actual_jets']&1,1);self.assertEqual(s['inhibit']&1,1)
        f.command('jet',0,0);f.tick();self.assertEqual(f.snapshot()['stuck'],0)
    def test_scheduler_counts(self):
        f=Flight();f.tick(1000)
        self.assertEqual(f.snapshot()['counts'],[500,100,200,50])
    def test_imu_replay_and_validation(self):
        f=Flight();p=(C.c_int*3)(1,2,3)
        self.assertEqual(LIB.apollo_pulses(f.memory,1,p,.02),1);before=f.snapshot()
        self.assertEqual(LIB.apollo_pulses(f.memory,1,p,.02),0);self.assertEqual(f.snapshot(),before)
        self.assertEqual(LIB.apollo_pulses(f.memory,0,p,.02),0)
        p[0]=16384;self.assertEqual(LIB.apollo_pulses(f.memory,2,p,.02),0)
    def test_checkpoint_continuation_and_corruption(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'state.bin';f=Flight();f.command('program',63);f.tick(5000);f.checkpoint(p)
            g=Flight();g.restore(p);f.tick(1000);g.tick(1000);self.assertEqual(f.snapshot(),g.snapshot())
            data=bytearray(p.read_bytes());data[70]^=1;p.write_bytes(data)
            before=g.snapshot()
            with self.assertRaises(ValueError):g.restore(p)
            self.assertEqual(g.snapshot(),before)
    def test_imu_loss_and_realign(self):
        f=Flight();f.command('program',63);f.command('imu',1);f.tick(500)
        self.assertEqual(f.snapshot()['alarm'],1201);f.command('imu',0);f.tick()
        self.assertEqual(f.snapshot()['alarm'],0)

class ProtocolTests(unittest.TestCase):
    def test_packet_roundtrip(self):
        p=encode(1,99,{'command':'start'});self.assertEqual(decode(p),(1,99,{'command':'start'}))
    def test_crc_and_length_rejected(self):
        p=bytearray(encode(1,1,{'command':'start'}));p[10]^=1
        for bad in [p,p[:8],p+bytes(1),p[:-1]]:
            with self.assertRaises(ValueError):decode(bad)
    def test_serial_fragmentation_and_resync(self):
        decoder=StreamDecoder();p=encode(1,22,{'command':'pause'});broken=bytearray(p);broken[-1]^=1
        data=b'noise'+broken+p+p;out=[]
        for b in data:out.extend(decoder.feed(bytes([b])))
        self.assertEqual(len(out),2);self.assertEqual(out[0][1],22);self.assertGreater(decoder.errors,0)
    def test_nonfinite_json_rejected(self):
        with self.assertRaises(ValueError):encode(1,0,{'a':float('nan')})

class HttpTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp=tempfile.TemporaryDirectory();cls.mission=Mission(cls.temp.name,udp_port=0,telemetry_port=0)
        cls.server=ThreadingHTTPServer(('127.0.0.1',0),make_handler(cls.mission))
        cls.thread=threading.Thread(target=cls.server.serve_forever,daemon=True);cls.thread.start()
        cls.worker=threading.Thread(target=cls.mission.run,daemon=True);cls.worker.start()
        cls.base='http://127.0.0.1:'+str(cls.server.server_port)
    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown();cls.server.server_close();cls.mission.stop.set();cls.worker.join();cls.temp.cleanup()
    def post(self,data,origin=None):
        headers={'Content-Type':'application/json'}
        if origin:headers['Origin']=origin
        return urlopen(Request(self.base+'/api/command',data=json.dumps(data).encode(),headers=headers),timeout=3)
    def test_state_and_page(self):
        with urlopen(self.base+'/api/state') as r:self.assertIn('position',json.load(r))
        with urlopen(self.base+'/') as r:self.assertIn(b'Apollo Flight Lab',r.read())
    def test_original_console_and_engine_api(self):
        with urlopen(self.base+'/original') as r:self.assertIn(b'Original DSKY',r.read())
        def original(c):
            with urlopen(Request(self.base+'/api/original/command',data=json.dumps(c).encode(),headers={'Content-Type':'application/json'}),timeout=10) as r:return json.load(r)
        s=original({'command':'load','program':'Artemis072'})
        self.assertEqual(s['cycles'],0)
        s=original({'command':'step','seconds':1})
        self.assertEqual(s['cycles'],85333)
        with urlopen(self.base+'/api/original/state') as r:self.assertEqual(json.load(r)['program_name'],'Artemis072')
    def test_synchronized_console_and_api(self):
        with urlopen(self.base+'/synchronized') as r:self.assertIn(b'Synchronized computer bench',r.read())
        c={'command':'load'}
        with urlopen(Request(self.base+'/api/fleet/command',data=json.dumps(c).encode(),headers={'Content-Type':'application/json'}),timeout=20) as r:
            self.assertEqual(len(json.load(r)['computers']),4)
        with urlopen(self.base+'/api/fleet/trace.json') as r:
            self.assertIn('attachment',r.headers['Content-Disposition'])
            self.assertEqual(json.load(r)['seconds'],0)
    def test_command_and_live_progress(self):
        with self.post({'command':'reset'}):pass
        with self.post({'command':'start'}):pass
        time.sleep(.25)
        with urlopen(self.base+'/api/state') as r:self.assertGreater(json.load(r)['time'],.1)
        with self.post({'command':'pause'}):pass
    def test_invalid_command(self):
        with self.assertRaises(HTTPError) as caught:self.post({'command':'unknown'})
        self.assertEqual(caught.exception.code,400)
        caught.exception.close()
    def test_cross_origin_blocked(self):
        with self.assertRaises(HTTPError) as caught:self.post({'command':'reset'},'https://example.com')
        self.assertEqual(caught.exception.code,403)
        caught.exception.close()
    def test_telemetry_export(self):
        with urlopen(self.base+'/api/log.csv') as r:self.assertIn(b'altitude_m',r.read())

    def test_dsky_starts_clock(self):
        with self.post({'command':'reset'}):pass
        for key in ['VERB','3','7','ENTER','6','3','ENTER']:
            with self.post({'command':'key','key':key}):pass
        with urlopen(self.base+'/api/state') as r:self.assertTrue(json.load(r)['running'])
        with self.post({'command':'pause'}):pass

class CfsAdapterTests(unittest.TestCase):
    def test_cfs_wire_command_and_telemetry(self):
        from cfs_backend import CfsFlight
        from protocol import HEADER
        bridge=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);bridge.bind(('127.0.0.1',0));bridge.settimeout(2)
        probe=socket.socket(socket.AF_INET,socket.SOCK_DGRAM);probe.bind(('127.0.0.1',0));port=probe.getsockname()[1];probe.close()
        stop=threading.Event()
        def send():
            while not stop.wait(.02):bridge.sendto(encode(2,1,{'paused':1,'time':0}),('127.0.0.1',port))
        worker=threading.Thread(target=send,daemon=True);worker.start()
        client=None
        try:
            client=CfsFlight(bridge.getsockname()[1],port)
            self.assertEqual(client.snapshot()['paused'],1)
            client.deda('400','+40000');packet,_=bridge.recvfrom(1000)
            sync,version,kind,seq,size=HEADER.unpack(packet[:10])
            self.assertEqual((sync,version,kind),(b'\xab\xcd',1,3))
            self.assertEqual(packet[10:-2],b'deda 256 0 +40000')
            self.assertEqual(binascii.crc_hqx(packet[2:-2],0xffff),int.from_bytes(packet[-2:],'big'))
        finally:
            stop.set();worker.join()
            if client:client.close()
            bridge.close()

if __name__=='__main__':unittest.main()
