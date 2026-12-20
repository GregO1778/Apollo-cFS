import io,json,unittest
from unittest.mock import patch
from types import SimpleNamespace
from mission_continuation import MissionContinuation
from mission_wire_history import CLOCKS,PROGRAMS
from mission_wire_extension import checked


class ContinuationTests(unittest.TestCase):
    def setUp(self):
        self.sources={n:dict(program=PROGRAMS[n],clock_seconds=list(c),image_sha256='a'*64,
                       engine_sha256='b'*64,definitions_sha256='c'*64) for n,c in CLOCKS.items()}
        self.bridge=SimpleNamespace(states={n:dict(cycles=0,state=dict(output_writes=0)) for n in CLOCKS},
                                    command=lambda *args:None)
        for name in ['check_barrier','drain']:
            p=patch('mission_continuation.'+name,return_value=[])
            p.start()
            self.addCleanup(p.stop)
        self.original=MissionContinuation(self.bridge,self.sources,io.StringIO())
        self.original.barrier(1)
        self.cut=json.loads(json.dumps(self.original.boundary()))

    def restart(self):
        return MissionContinuation(self.bridge,self.sources,io.StringIO(),self.cut)

    def test_resume(self):
        other=self.restart()
        for c in (other,self.original):c.barrier(2)
        self.assertEqual(checked(other.boundary()['end']),checked(self.original.boundary()['end']))

    def test_confirmed_frames_return_to_plant(self):
        frames=self.original.barrier(2)
        self.assertEqual(frames,json.loads(self.original.stream.getvalue().splitlines()[-1])['state']['frames'])
        self.assertEqual(set(frames),set(CLOCKS))

    def test_clock(self):
        self.bridge.states['CM']['cycles']=1
        with self.assertRaises(ValueError):self.restart()

    def test_writes(self):
        self.bridge.states['AGS']['state']['output_writes']=1
        with self.assertRaises(ValueError):self.restart()
        with self.assertRaises(ValueError):self.original.boundary()

    def test_source(self):
        self.sources['LM']['engine_sha256']='d'*64
        with self.assertRaises(ValueError):self.restart()

    def test_decoder(self):
        self.cut['fleet']['state']['LVDC']['sequence']=5
        with self.assertRaises(ValueError):self.restart()

    def test_history(self):
        self.cut['end']['previous_sha256']='0'*64
        with self.assertRaises(ValueError):self.restart()
