import unittest
from ags_downlink_history import Decoder
from fp8_history_values import Engineering


class HistoryTests(unittest.TestCase):
    def setUp(self):
        self.decoder=Decoder()
        self.layer=Engineering(self.decoder)

    def emit(self,address,value):
        seq=self.decoder.sequence+1
        event=self.decoder.consume(dict(address=address,value=value,cycle=seq,sequence=seq))
        self.layer.enrich(event)
        return event

    def test_navigation_and_unknown(self):
        for n,units,value in [(13,'m',-19.5072),(30,'m/s',-.01905),
                              (8,'dimensionless',-1/65536),(27,'s',-1/256)]:
            self.emit(0o37,n<<12)
            item=self.emit(0o36,262143)
            self.assertEqual(item['engineering_units'],units)
            self.assertAlmostEqual(item['engineering_value'],value)
            self.assertEqual(item['raw_word'],262143)
        self.emit(0o37,15<<12)
        self.assertFalse(self.emit(0o36,1)['physical_units_known'])
        self.assertEqual(self.layer.report()['unknown_fields'],{'QL':1})

    def test_contacts(self):
        self.emit(0o40,0o777777)
        self.emit(0o40,0o777777^1024)
        self.emit(0o40,0o777777^1024)
        self.emit(0o40,0o777777^1536)
        self.emit(0o40,0o777777)
        self.emit(0o40,0o777777^512)
        self.assertEqual(self.layer.edges,dict(engine_on=1,engine_off=1))
        self.assertEqual(self.layer.conflicts,1)

    def test_unknown_listing_rejected(self):
        self.decoder.identity='0'*64
        with self.assertRaises(ValueError):Engineering(self.decoder)


    def test_complete_list_and_gap(self):
        for n in list(range(1,51))+[1,3]:
            self.emit(0o37,n<<12)
            e=self.emit(0o36,1)
            if n==24:self.assertEqual(e['engineering_value'],2**-23)
            if n==20:self.assertEqual(e['engineering_value'],.3048/65536)
            if n==49:self.assertEqual(e['engineering_value'],.3048/16)
        self.assertEqual(self.layer.complete_lists,1)
        self.assertEqual(self.layer.discontinuities,1)
        self.assertEqual(self.layer.partial,0)
        self.assertEqual(self.layer.breaks[0]['data_cycle'],104)
        self.assertEqual(self.layer.breaks[0]['received'],3)
