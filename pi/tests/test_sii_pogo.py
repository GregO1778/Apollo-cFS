import itertools,unittest
from sii_pogo import SiiPogo,estimate
class PogoTests(unittest.TestCase):
    def test_two_of_three_and_arming_fault_matrix(self):
        for flags in itertools.product((False,True),repeat=3):
            c=estimate();c['sensor_faults']=['high' if f else 'low' for f in flags];p=SiiPogo(c);p.advance(.02,0);self.assertFalse(p.cutoff)
            p.command(0o5,.02);p.advance(.04,0);self.assertEqual(p.cutoff,sum(flags)>=2)
    def test_backup_arm_and_unpowered_inhibition(self):
        c=estimate();c['failed_contacts']=['arm1'];c['sensor_faults']=['high']*3;p=SiiPogo(c);p.command(0o5,0);p.advance(.02,0);self.assertFalse(p.cutoff)
        p.command(0o135,.02);p.advance(.04,0);self.assertTrue(p.cutoff)
        c['powered']=False;p=SiiPogo(c);p.command(0o135,0);p.advance(.02,0);self.assertFalse(p.cutoff)
    def test_finite_helium_bleed_and_supply_conservation(self):
        c=estimate();p=SiiPogo(c)
        for i in range(1,51):p.advance(i*.02,0)
        self.assertLess(p.gas,c['initial_gas_kg']);p.command(0o166,1);p.command(0o152,1)
        for i in range(51,101):p.advance(i*.02,0)
        self.assertAlmostEqual(p.gas,c['required_gas_kg']);self.assertAlmostEqual(p.gas+p.bottle+p.leaked,c['initial_gas_kg']+c['bottle_gas_kg'])
    def test_mechanical_vibration_can_trip_healthy_sensors(self):
        import math
        c=estimate();c['initial_gas_kg']=1e-12;p=SiiPogo(c);p.command(0o166,0);p.command(0o5,0)
        for i in range(1,501):p.advance(i*.02,1e6*(1+.9*math.sin(2*math.pi*16*i*.02)))
        self.assertTrue(p.cutoff)
        event=next(e for e in p.events if e.get('event')=='pogo_backup_cutoff')
        self.assertEqual(event['sensors'],[True]*3);self.assertGreaterEqual(abs(event['acceleration_g']),c['threshold_g'])
    def test_voted_signal_cuts_actual_center_engine_only(self):
        from saturn_flight_fixture import configuration
        from saturn_flight import SaturnFlight
        c=configuration();c['sii_pogo']=estimate();c['sii_pogo']['sensor_faults']=['high','high','low'];p=SaturnFlight(c)
        s=p.propulsion.stages['SII'];s['commands']=[True]*5;s['starts']=1
        p.sii_pogo.command(0o5,0);p.advance(.02)
        s=p.propulsion.stages['SII'];self.assertFalse(s['commands'][0]);self.assertTrue(all(s['commands'][1:]))
        for i in range(2,101):p.advance(i*.02)
        self.assertLess(p.propulsion.stages['SII']['fractions'][0],.01);self.assertTrue(all(v>.9 for v in p.propulsion.stages['SII']['fractions'][1:]))
        self.assertEqual(sum(e['kind']=='pogo_center_cutoff' for e in p.propulsion.events),1)
    def test_force_drives_mode_and_suppression_reduces_response(self):
        import math
        wet=estimate();dry=estimate();dry['initial_gas_kg']=1e-12
        a=SiiPogo(wet);b=SiiPogo(dry);peaks=[0.,0.]
        for p in (a,b):p.command(0o166,0)
        for i in range(1,501):
            force=1e6*(1+.2*math.sin(2*math.pi*16*i*.02))
            for j,p in enumerate((a,b)):
                p.advance(i*.02,force)
                if i>250:peaks[j]=max(peaks[j],abs(p.acceleration_g))
        self.assertGreater(peaks[1],peaks[0]*2);self.assertGreater(peaks[0],0)
if __name__=='__main__':unittest.main()
