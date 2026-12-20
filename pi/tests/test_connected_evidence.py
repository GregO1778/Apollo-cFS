import math, unittest
from coast_sensitivity import acceleration,propagate
from release_balance import audit
from connected_event_clock import join
from escape_scan_margin import margin

class EvidenceTests(unittest.TestCase):
    def test_circular(self):
        g=dict(axis_inertial=[0,0,1],reference_radius_m=1,j2=0,j3=0,j4=0)
        self.assertEqual(acceleration([0,2,0],4,g),[0,-1,0])
        end=propagate([0,1,0,0,0,1,0],math.tau,1,g,.01)
        self.assertLess(math.dist(end,[1,0,0,0,1,0]),2e-8)

    def test_release(self):
        def body(x,y):
            return dict(mass_kg=1,position_m=[x,0,0],velocity_m_s=[0,y,0],
                inertia_kg_m2=[[1,0,0],[0,1,0],[0,0,1]],body_rate_rad_s=[0,0,1],body_to_inertial=[1,0,0,0])
        m=dict(retained=body(1,1),released=body(-1,-1),linear_momentum_before=[0]*3,
               external_impulse_n_s=[0]*3,angular_momentum_about_original_com_before=[0,0,4])
        x=dict(name='fixture',mechanics=m)
        self.assertEqual(audit(x)['angular_error_nms'],0)
        m['released']['body_rate_rad_s'][2]=0
        with self.assertRaises(ValueError):audit(x)

    def test_incomplete(self):
        with self.assertRaises(ValueError):join({'passed':True,'events':[]},[],None)

    def test_sign(self):
        s=dict(angles=[175],curves={k:[0,100,[1]] for k in ('CN','CA','Cm')})
        c=dict(diameter_m=1,reference_arm_body_m=[0]*3,low_mach_rows=[[175,-.01,-.01,-.01]])
        e=dict(configuration=dict(whole_vehicle_deployed=c),mass_properties=dict(current=dict(center_body_m=[0]*3)))
        self.assertFalse(margin(e,s)['sign_resolved'])
        c['low_mach_rows'][0][3]=1
        with self.assertRaises(ValueError):margin(e,s)

    def test_missing_then_recovered(self):
        from connected_event_clock import delivery_report
        events=[dict(sequence=i,address=1,stage_mask=0o2000000) for i in (1,2)]
        d=dict(events=2,required_consumers=['a'],delivered_to=['a'],missing_consumers=[],
               missed_events=1,missing_ever=['a'])
        def check():return delivery_report(events,{'SIC/001':d})
        self.assertFalse(check()['complete'])
        self.assertEqual(check()['complete_events'],1)
        d['missed_events']=0
        with self.assertRaises(ValueError):check()
        d['missing_ever']=[]
        self.assertTrue(check()['complete'])
        d['delivered_to']=[]
        with self.assertRaises(ValueError):check()

    def test_reset_strobe_isolates_shared_port(self):
        from saturn_flight_acceptance import boundary
        from iu_command_receiver import reset_strobe
        class Probe:
            command_receiver=True
            seconds=0.
            def __init__(self):
                self.steps=[]
                self.frames=[]
            def advance(self,t):
                self.steps.append(t)
                self.seconds=t
            def consume(self,f):self.frames.append(f)
            def drain_inputs(self):return []
        for port in (0o12,0o16):
            for word in (0,4096,8192,8193):
                frame=dict(cycle=12,address=port,value=word)
                p=Probe()
                boundary(p,[frame],[],24)
                self.assertEqual(p.frames,[frame])
                self.assertEqual(len(p.steps),2 if word&8192 else 1)
                self.assertEqual(p.steps[-1],24*168/2048000)
        with self.assertRaises(ValueError):reset_strobe(dict(address=0o12,value=1<<26))
