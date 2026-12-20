"""Exercise real original-program recording, not a fabricated trace."""
import unittest
from saturn_navigation_acceptance import native,plant_configuration,navigation_configuration
from saturn_flight import SaturnFlight


class FlightRecordTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result=native()

    def test_initial_and_terminal_iu_states_are_recorded(self):
        r=self.result;rows=r['trajectory_samples'];nav=navigation_configuration()
        initial=SaturnFlight(plant_configuration()).point_state(nav['component'],nav['offset_m'])
        self.assertEqual(rows[0],initial)
        self.assertEqual(len(rows),31)
        self.assertEqual(rows[-1]['seconds'],r['plant']['seconds'])
        self.assertTrue(all(b['seconds']>a['seconds'] for a,b in zip(rows,rows[1:])))

    def test_sensor_lever_position_and_rotation_are_not_com_values(self):
        p=SaturnFlight(plant_configuration());first=self.result['trajectory_samples'][0]
        self.assertNotEqual(first['position_m'],p.position)
        self.assertNotEqual(first['velocity_m_s'],p.velocity)
        self.assertEqual(first['component'],'payload')
        self.assertFalse(first['flight_calibration_verified'])

    def test_original_image_and_fault_guards_remain_enabled(self):
        r=self.result
        self.assertEqual(r['profile']['archived_words'],r['profile']['preserved_archived_words'])
        self.assertFalse(r['full_saturn_flight_validated'])
        self.assertFalse(r['state']['failure'])
        self.assertFalse(r['plant']['fault'])

    def test_raw_boundary_status_preserves_detailed_execution_exactly(self):
        detailed=native(detailed_sampling=True)
        for key in ('profile','frames','events','feedback','inputs','samples','trajectory_samples','plant','navigation','state'):
            self.assertEqual(self.result[key],detailed[key],key)

    def test_bounded_records_preserve_full_run_and_digest(self):
        import hashlib,json
        compact=native(compact_records=True)
        for key in ('profile','events','feedback','samples','trajectory_samples','plant','navigation','state'):
            self.assertEqual(self.result[key],compact[key],key)
        for key in ('frames','inputs'):
            rows=self.result[key]
            digest=hashlib.sha256(b''.join((json.dumps(r,sort_keys=True,separators=(',',':'))+'\n').encode() for r in rows)).hexdigest()
            self.assertEqual(compact[key]['record_count'],len(rows))
            self.assertEqual(compact[key]['ordered_sha256'],digest)

if __name__=='__main__':unittest.main()
