import copy
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from audit_wire_transitions import audit
from mission_event_index import EventIndex


class IndexTests(unittest.TestCase):
    def test_initial_repeated_and_changed(self):
        index = EventIndex()
        frame = dict(cycle=7,sequence=2)
        event = dict(kind='telemetry_mode',mode=0)
        self.assertTrue(index.consume('LVDC',event,frame,1)[0]['initial'])
        self.assertEqual(index.consume('LVDC',event,frame,1), [])
        event['mode']=2
        item=index.consume('LVDC',event,frame,1)[0]
        self.assertEqual((item['previous'],item['value'],item['initial']),(0,2,False))
        self.assertEqual(index.counts['LVDC/mode'],1)

    def test_agc_independent(self):
        index=EventIndex()
        frame=dict(cycle=99,sequence=10)
        event=dict(kind='known_list',id_octal='77777')
        for name in ('CM','LM'):
            self.assertTrue(index.consume(name,event,frame,1)[0]['initial'])

    def test_reject_dropped_sample(self):
        with self.assertRaisesRegex(ValueError,'sample reconciliation'):
            EventIndex().report({'AGS':{'telemetry_fields':1}})

    def test_corruption(self):
        frame=dict(cycle=1,sequence=1,address=6,value=0)
        record=dict(kind='barrier',state=dict(sequence=1,frames=dict(CM=[],LM=[],AGS=[],LVDC=[frame])))
        change=dict(signal='LVDC/mode',initial=True,previous=None,value=0,cycle=1,sequence=1,barrier=1)
        base=dict(computer='LVDC',barrier=1,computer_seconds=dict(numerator=168,denominator=2048000),
                  event=dict(raw_word=0,cycle=1,sequence=1,wire_observations=[change]))
        with TemporaryDirectory() as directory, patch('audit_wire_transitions.verify',return_value={}), \
             patch('audit_wire_transitions.iter_lines',return_value=[json.dumps(record)]):
            path=Path(directory)/'data'
            for key,value,reason in [('barrier',2,'clock'),('raw_word',1,'Raw event'),
                                      ('wire_observations',[],'Missing'),('wire_observations',[dict(change,cycle=2)],'Transition')]:
                item=copy.deepcopy(base)
                (item if key=='barrier' else item['event'])[key]=value
                path.write_text(json.dumps(item))
                with self.assertRaisesRegex(ValueError,reason):
                    audit(path,path)
