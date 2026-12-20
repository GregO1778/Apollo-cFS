import copy,math,unittest
from unittest.mock import patch
from test_saturn_ullage import configuration as ullage_configuration
from saturn_ullage import SaturnUllage
from saturn_propulsion import SaturnPropulsion
from saturn_flight import SaturnFlight
from saturn_aps import SaturnApsControl


def configuration():
    c=ullage_configuration()
    for module in c['propulsion']['ullage']:
        module['attitude_engines']=[dict(thrust_n=10.,flow_kg_s=.01,rise_s=.02,fall_s=.03) for _ in range(3)]
    jets=[]
    for side in (1.,-1.):
        rows=[]
        for direction in (1.,-1.):
            rows.append(dict(location_body_m=[-10.,0.,2*side],direction_body=[0.,direction,0.],allocation=[side*direction,0.,direction]))
        rows.append(dict(location_body_m=[-10.,0.,2*side],direction_body=[0.,0.,side],allocation=[0.,-side,0.]))
        jets.append(rows)
    c['aps_control']=dict(attitude_gain=[1.,1.,1.],rate_gain_s=[2.,2.,2.],on_threshold_rad=.01,off_threshold_rad=.005,minimum_on_s=.07,jets=jets,provenance='Synthetic analytic APS fixture')
    return c


class ApsTests(unittest.TestCase):
    def setup_control(self):
        c=configuration();p=SaturnPropulsion(c['propulsion']);a=SaturnApsControl(c['aps_control'],p.ullage)
        for name in ('SIC','SII'):p.stages[name]['attached']=False
        return p,a

    def test_shared_reservoir_depletes_all_engines_at_same_instant(self):
        c=configuration()['propulsion']['ullage'];c[0]['propellant_kg']=.00001
        u=SaturnUllage(c);u.command(0o136)
        for e in u.engines[0]['attitude']:e['command']=True
        other=u.engines[1]['propellant'];u.advance(.02)
        self.assertEqual(u.engines[0]['propellant'],0.)
        self.assertEqual(u.engines[1]['propellant'],other)
        burners=[u.engines[0]]+u.engines[0]['attitude']
        self.assertTrue(all(e['fraction']==0. for e in burners))
        self.assertAlmostEqual(sum(e['burned'] for e in burners),.00001,places=14)
        self.assertAlmostEqual(u.mass+u.burned,u.initial_mass,places=13)
        self.assertTrue(all(e['impulse']>0 for e in burners))

    def test_combined_impulse_matches_analytic_response_and_refinement(self):
        a=SaturnUllage(configuration()['propulsion']['ullage']);b=copy.deepcopy(a)
        for u in (a,b):
            u.command(0o136);u.engines[0]['attitude'][0]['command']=True
        for _ in range(50):a.advance(.02)
        for _ in range(100):b.advance(.01)
        integral=1.-.02*(1.-math.exp(-50.))
        self.assertAlmostEqual(a.engines[0]['attitude'][0]['impulse'],10.*integral,places=11)
        self.assertAlmostEqual(a.impulse,b.impulse,places=11)
        self.assertAlmostEqual(a.mass,b.mass,places=12)

    def test_minimum_pulse_hysteresis_and_disabled_mode(self):
        p,a=self.setup_control();a.command(0.,[.02,0,0],[0,0,0],p)
        jet=p.ullage.engines[0]['attitude'][0];self.assertTrue(jet['command'])
        a.command(.06,[0,0,0],[0,0,0],p);self.assertTrue(jet['command'])
        a.command(.07,[.007,0,0],[0,0,0],p);self.assertTrue(jet['command'])
        a.command(.08,[0,0,0],[0,0,0],p);self.assertFalse(jet['command'])
        p.stages['SII']['attached']=True;a.command(.09,[1,1,1],[0,0,0],p)
        self.assertEqual(a.mode,'disabled');self.assertFalse(any(j['command'] for m in p.ullage.engines for j in m['attitude']))

    def test_burn_uses_roll_and_coast_uses_all_axes(self):
        p,a=self.setup_control();a.consume_selector(dict(stage_mask=0o40000000,address=0o43,cycle=0),0.)
        a.command(0.,[0,.02,.02],[0,0,0],p)
        self.assertEqual(a.mode,'burn_roll');self.assertFalse(any(j['command'] for m in p.ullage.engines for j in m['attitude']))
        a.consume_selector(dict(stage_mask=0o40000000,address=0o115,cycle=1000),1000*168/2048000)
        a.command(.1,[0,.02,.02],[0,0,0],p)
        self.assertEqual(a.mode,'coast_three_axis');self.assertTrue(p.ullage.engines[1]['attitude'][2]['command'])

    def test_redundant_contacts_remain_independent_and_stage_address_matters(self):
        p,a=self.setup_control()
        def send(stage,address):return a.consume_selector(dict(stage_mask=stage,address=address,cycle=0),0.)
        self.assertFalse(send(0o10000000,0o43))
        send(0o40000000,0o43);send(0o40000000,0o4);send(0o40000000,0o115)
        a.command(0.,[0,.02,0],[0,0,0],p);self.assertEqual(a.mode,'burn_roll')
        self.assertEqual(a.burn_contacts,[False,True])
        send(0o40000000,0o24);a.command(0.,[0,.02,0],[0,0,0],p)
        self.assertEqual(a.mode,'coast_three_axis')

    def test_each_axis_generates_restoring_rigid_torque_with_fuel_consumption(self):
        for axis in range(3):
            for sign in (-1.,1.):
                with self.subTest(axis=axis,sign=sign):
                    c=configuration();c['initial_ladder_words'][axis]=20 if sign>0 else 256+20
                    p=SaturnFlight(c)
                    p.propulsion.stages['SIC']['separation_due']=.005
                    p.propulsion.stages['SII']['separation_due']=.01
                    for i in range(10):p.advance((i+1)*.02)
                    self.assertLess(p.torque[axis]*sign,0.)
                    self.assertGreater(p.propulsion.ullage.burned,0.)
                    self.assertAlmostEqual(p.properties['mass'],p.propulsion.mass,places=10)
                    self.assertEqual(p.aps.mode,'coast_three_axis')

    def test_missing_partial_or_invalid_configuration_is_rejected(self):
        for kind in ('partial','missing','direction','hysteresis'):
            c=configuration()
            if kind=='partial':del c['propulsion']['ullage'][0]['attitude_engines']
            elif kind=='missing':del c['aps_control']
            elif kind=='direction':c['aps_control']['jets'][0][0]['direction_body']=[0,2,0]
            else:c['aps_control']['off_threshold_rad']=.02
            with self.assertRaises(ValueError):SaturnFlight(c)

    def test_transaction_copy_matches_full_copy_through_staging_and_aps_firing(self):
        c=configuration();c['initial_ladder_words']=[20,20,20]
        a=SaturnFlight(c);b=copy.deepcopy(a)
        for p in (a,b):
            p.propulsion.stages['SIC']['separation_due']=.005
            p.propulsion.stages['SII']['separation_due']=.01
        definitions=copy.deepcopy((a.config,a.geometry,a.releases))
        for i in range(100):
            a.advance((i+1)*.02)
            with patch.object(SaturnFlight,'_transaction_copy',lambda p:copy.deepcopy(p)):b.advance((i+1)*.02)
        self.assertEqual(a.snapshot(),b.snapshot())
        self.assertEqual(definitions,(a.config,a.geometry,a.releases))
        b.config['provenance']='independent public deepcopy'
        self.assertNotEqual(a.config,b.config)

    def test_extended_static_memo_keeps_event_containers_independent(self):
        from saturn_mission_estimate import configuration as mission_configuration
        c=mission_configuration(aps=True,mixture=True,start_preparation=True,j2_performance=True)['vehicle_config']
        a=SaturnFlight(c);b=copy.deepcopy(a)
        for i in range(20):
            a.advance((i+1)*.02)
            with patch.object(SaturnFlight,'_transaction_copy',lambda p:copy.deepcopy(p)):b.advance((i+1)*.02)
        self.assertEqual(a.snapshot(),b.snapshot())
        copied=a._transaction_copy()
        histories=[(a.release_records,copied.release_records),(a.propulsion.events,copied.propulsion.events),
                   (a.aps.contact_events,copied.aps.contact_events),(a.fcc.switches,copied.fcc.switches),
                   (a.propulsion.start_preparation.events,copied.propulsion.start_preparation.events)]
        for original,other in histories:
            count=len(original);other.append({'test':'new record'});self.assertEqual(len(original),count)
        for name in ('SII','SIVB'):
            copied.propulsion.stages[name]['mixture'].events.append({'test':'new'})
            self.assertEqual(a.propulsion.stages[name]['mixture'].events,[])

    def test_failed_transaction_rolls_back_aps_fuel_and_relay_state(self):
        p=SaturnFlight(configuration());before=p.snapshot()
        advance=SaturnPropulsion.advance
        def fail(plant,*args):
            advance(plant,*args)
            raise ValueError('injected downstream failure')
        with patch.object(SaturnPropulsion,'advance',fail):
            with self.assertRaisesRegex(ValueError,'injected'):p.advance(.02)
        after=p.snapshot();after['fault']=None
        self.assertEqual(before,after)


if __name__=='__main__':unittest.main()
