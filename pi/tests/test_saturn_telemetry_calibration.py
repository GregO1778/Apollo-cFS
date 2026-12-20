import unittest,json
from saturn_telemetry_calibration import TelemetryCalibration,estimate,STAGES
class CalibrationTests(unittest.TestCase):
    def sample(self,r):r.advance(r.seconds+.02,{s:dict(value=.2) for s in STAGES},{s:True for s in STAGES})
    def test_all_four_calibrators_change_measurements_and_restore(self):
        pairs={'SIC':(0o137,0o177),'SII':(0o3,0o23),'SIVB':(0o112,0o7),'IU':(0o42,0o22)}
        r=TelemetryCalibration(estimate());self.sample(r)
        for stage,(on,off) in pairs.items():
            original=r.words[stage]['value'];r.command(stage,on,r.seconds);self.assertEqual(r.words[stage]['value'],2048)
            r.command(stage,off,r.seconds);self.assertEqual(r.words[stage]['value'],original)
    def test_power_and_calibration_relay_faults(self):
        c=estimate();c['stages']['SIC']['relay_fault']='open';c['stages']['SII']['relay_fault']='closed';c['stages']['IU']['powered']=False
        r=TelemetryCalibration(c);self.sample(r);r.command('SIC',0o137,r.seconds)
        self.assertEqual(r.words['SIC']['value'],819);self.assertEqual(r.words['SII']['value'],2048);self.assertIsNone(r.words['IU']['value'])
    def test_disconnection_does_not_emit_old_measurements(self):
        r=TelemetryCalibration(estimate());self.sample(r);r.advance(.04,r.samples,dict(SIC=False,SII=True,SIVB=True,IU=True));self.assertIsNone(r.words['SIC']['value'])
    def test_real_vehicle_measurement_is_switched(self):
        from saturn_flight import SaturnFlight
        from saturn_flight_fixture import configuration
        c=configuration();c['telemetry_calibration']=estimate();p=SaturnFlight(c);p.advance(168/2048000)
        self.assertEqual(p.telemetry_calibration.words['SIC']['fuel_fraction'],4095)
        p.consume_selector(dict(sequence=1,cycle=1,stage_mask=0o2000000,address=0o137))
        self.assertEqual(p.telemetry_calibration.words['SIC']['fuel_fraction'],2048);json.dumps(p.snapshot())
    def test_invalid_channel_is_atomic(self):
        r=TelemetryCalibration(estimate());self.sample(r);before=r.snapshot();samples={s:dict(x=float('nan')) for s in STAGES}
        with self.assertRaises(ValueError):r.advance(.04,samples,{s:True for s in STAGES})
        self.assertEqual(r.snapshot(),before)
if __name__=='__main__':unittest.main()
