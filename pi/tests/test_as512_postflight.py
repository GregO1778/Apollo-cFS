import copy
import unittest
from as512_postflight import compare,references

class PostflightTests(unittest.TestCase):
    def fixture(self):
        r=references()
        run={k:r[k] for k in ('range_time_zero_utc','altitude_reference','velocity_reference')}
        run.update(schema_version=1,provenance='Validator fixture copied from reference, not a simulated flight',
                   events={e['name']:float(e['range_seconds']) for e in r['events']},
                   states={s['event']:{k:float(s[k]) for k in ('range_seconds','altitude_m','speed_m_s')} for s in r['states']})
        budget=dict(event_time_s=.01,state_time_s=.01,altitude_m=1.,speed_m_s=.1,provenance='Test limits only')
        return run,budget

    def test_source_hash_and_visually_checked_values(self):
        r=references();self.assertEqual(len(r['events']),18)
        e={x['name']:x['range_seconds'] for x in r['events']}
        self.assertEqual(e['sic_separation_command'],'162.9')
        self.assertEqual(e['parking_orbit_insertion'],'712.65')

    def test_complete_reference_fixture_only_passes_comparison(self):
        r=compare(*self.fixture());self.assertTrue(r['comparison_passed'])
        self.assertEqual(len(r['comparisons']),24)
        self.assertFalse(r['full_flight_validated']);self.assertFalse(r['flight_calibration_verified'])

    def test_drift_fails_and_reports_signed_residual(self):
        run,b=self.fixture();run['events']['sic_separation_command']+=2
        r=compare(run,b);self.assertFalse(r['comparison_passed'])
        row=next(x for x in r['comparisons'] if x['name']=='sic_separation_command')
        self.assertAlmostEqual(row['residual'],2)

    def test_missing_events_and_state_are_not_vacuous_success(self):
        run,b=self.fixture();run['events']={};run['states']={}
        r=compare(run,b);self.assertFalse(r['comparison_passed']);self.assertEqual(len(r['missing']),20)

    def test_clock_frame_and_provenance_must_be_explicit(self):
        for key in ('range_time_zero_utc','altitude_reference','velocity_reference','provenance'):
            run,b=self.fixture();del run[key]
            with self.assertRaises(ValueError):compare(run,b)

    def test_no_nonfinite_or_boolean_limits_and_values(self):
        for value in (float('nan'),float('inf'),True):
            run,b=self.fixture();run['events']['first_motion']=value
            with self.assertRaises(ValueError):compare(run,b)
        for value in (0,-1,float('inf'),True):
            run,b=self.fixture();b['altitude_m']=value
            with self.assertRaises(ValueError):compare(run,b)

    def test_unknown_labels_and_partial_states_rejected(self):
        run,b=self.fixture();run['events']['invented']=0
        with self.assertRaises(ValueError):compare(run,b)
        run,b=self.fixture();del run['states']['translunar_injection']['speed_m_s']
        with self.assertRaises(ValueError):compare(run,b)

    def test_state_epoch_and_frame_speed_are_checked(self):
        run,b=self.fixture();run['states']['parking_orbit_insertion']['range_seconds']+=1
        self.assertFalse(compare(run,b)['comparison_passed'])
        run,b=self.fixture();run['states']['parking_orbit_insertion']['speed_m_s']=7385.6
        self.assertFalse(compare(run,b)['comparison_passed'])

if __name__=='__main__':unittest.main()
