import unittest,json,random
from pathlib import Path
from coupled_checkpoint import encode,decode,LunarEnvironment
from processor_checkpoint import instrument
ROOT=Path(__file__).resolve().parents[1]


class RestoreTests(unittest.TestCase):
    def test_context(self):
        source=(ROOT/'cfs/original_app.c').read_text()
        text=instrument(source,110,160)
        self.assertIn('StepSequence==110',text)
        self.assertIn('StepSequence==160',text)
        self.assertIn('CheckpointFile',text.split('if(command->Operation==0)')[1].split('else if')[0])
        for bad in [(0,5),(5,5),(True,3),(2,2**31)]:
            with self.assertRaises(ValueError):instrument(source,*bad)
        with self.assertRaises(ValueError):instrument('',1,2)

    def test_schedule(self):
        from processor_checkpoint import schedule,scheduled_instrument
        for args in [(True,2),(0,3),(1,1),(2,1),(1,2**31)]:
            with self.assertRaises(ValueError):schedule(*args)
        self.assertEqual(schedule(670000,673000),dict(APOLLO_BENCH_CUT='670000',APOLLO_BENCH_END='673000'))
        text=scheduled_instrument((ROOT/'cfs/original_app.c').read_text())
        for field in ('first','last'):
            self.assertEqual(text.count('StepSequence=='+field+' && CheckpointFile'),1)

    def test_rng_alias(self):
        item=random.Random(123)
        item.gauss(0,1)
        d=decode(json.loads(json.dumps(encode([item,item]))))
        self.assertIs(d[0],d[1])
        self.assertEqual(item.gauss(0,1),d[0].gauss(0,1))
        self.assertEqual(item.random(),d[1].random())

    def test_release(self):
        v=LunarEnvironment(json.loads((ROOT/'scenarios/radar-response-bench.json').read_bytes()))
        w=decode(json.loads(json.dumps(encode(v))))
        for x in (v,w):x.separate()
        self.assertEqual(encode(v),encode(w))
        self.assertEqual(encode(decode(encode(w))),encode(v))

    def test_reject(self):
        with self.assertRaises(ValueError):decode(['unknown',0,{}])
        with self.assertRaises(ValueError):encode(float('nan'))
