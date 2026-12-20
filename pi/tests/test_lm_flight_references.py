import hashlib,json,unittest
from decimal import Decimal
from pathlib import Path
APP=Path(__file__).resolve().parents[1]
class LmFlightReferenceTests(unittest.TestCase):
    def test_transcribed_primary_sources_are_pinned(self):
        for name in ('lm12-assembly-stations-1971.json','apollo17-lm-propellant-reference.json','lm10-dps-tank-reference.json'):
            data=json.loads((APP/'references'/name).read_text());source=data['source']
            self.assertEqual(hashlib.sha256((APP/source['file']).read_bytes()).hexdigest(),source['sha256'])
    def test_actual_budgets_close_at_published_rounding(self):
        d=json.loads((APP/'references/apollo17-lm-propellant-reference.json').read_text(),parse_float=Decimal)
        for stage,last in (('descent','remaining_at_engine_cutoff'),('ascent','remaining_at_ascent_stage_jettison')):
            rows=d[stage]
            for key in ('loaded','consumed',last):
                row=rows[key];self.assertEqual(row['fuel']+row['oxidizer'],row['total'])
            for propellant in ('fuel','oxidizer','total'):
                residual=rows['loaded'][propellant]-rows['consumed'][propellant]-rows[last][propellant]
                self.assertLessEqual(abs(residual),Decimal('.5'))
        for propellant in ('fuel','oxidizer','total'):
            self.assertLess(d['descent']['usable_at_engine_cutoff'][propellant],d['descent']['remaining_at_engine_cutoff'][propellant])
    def test_reference_does_not_invent_sensor_point_or_accuracy(self):
        stations=json.loads((APP/'references/lm12-assembly-stations-1971.json').read_text())
        self.assertFalse(stations['sensor_geometry_calibrated']);self.assertFalse(stations['flight_configuration_verified'])
        budget=json.loads((APP/'references/apollo17-lm-propellant-reference.json').read_text())
        self.assertIsNone(budget['uncertainty']);self.assertNotIn('remaining_at_engine_cutoff',budget['ascent'])
    def test_later_tank_rows_close_without_inventing_inertia(self):
        d=json.loads((APP/'references/lm10-dps-tank-reference.json').read_text(),parse_float=Decimal)
        for role in ('fuel','oxidizer'):
            rows=d[role]['samples'];full=rows[0]['weight_lb']
            for r in rows:
                self.assertLessEqual(abs(r['weight_lb']-r['rigid_lb']-r['slosh_lb']),Decimal('.1'))
                self.assertLessEqual(abs(r['weight_lb']-full*r['percent_full']/100),Decimal('.1'))
            self.assertEqual(rows[0]['printed_iyy_izz_slug_ft2'],0)
        self.assertFalse(d['flight_calibration_verified']);self.assertIsNone(d['uncertainty'])
if __name__=='__main__':unittest.main()
