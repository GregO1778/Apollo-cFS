import unittest
from ags_atca import AgsAtca,estimate
from lm_control_data import rcs_configuration
from lm_ces_sequence import LmCesSequence
from reference_frames import AttitudeCduLink,advance

class AbortInterfaceTests(unittest.TestCase):
    def test_translation_preserves_ullage_under_attitude_demand(self):
        jets=rcs_configuration([6.3,0,0])['jets']
        for axis in range(3):
            for sign in (-1,1):
                c=estimate();c['translation_control']=True;a=AgsAtca(c)
                contacts=0o77777 & ~(1<<(6+axis*2+(sign<0)))
                words=a.commands(0,[0]*17,[.03,.02,.01],jets,True,0o77777,contacts)
                force=[sum(j['thrust_n']*j['direction_body'][k] for j in jets if words[j['channel']-5]&(1<<(j['bit']-1))) for k in range(3)]
                self.assertGreater(sign*force[axis],0)
                self.assertTrue(all(not(words[j['channel']-5]&(1<<(j['bit']-1))) for j in jets if sign*j['direction_body'][axis]<0))
    def test_opposing_translation_contacts_cancel_and_power_loss_inhibits(self):
        c=estimate();c['translation_control']=True;a=AgsAtca(c);jets=rcs_configuration([6.3,0,0])['jets']
        self.assertEqual(a.commands(0,[0]*17,[0]*3,jets,True,0o77777,0o77777&~0o300),[0,0])
        a.config['powered']=False
        self.assertEqual(a.commands(1,[0]*17,[0]*3,jets,True,0o77777,0o77777&~0o100),[0,0])
    def test_ags_staging_waits_for_positive_engine_on_before_delay(self):
        c=dict(powered=True,abort_delay_s=.04,require_ags_engine_on=True,provenance='Test')
        a=LmCesSequence(c);contact=0o77767
        self.assertFalse(a.update(0,contact,True,False));self.assertFalse(a.abort_latched)
        self.assertFalse(a.update(1,contact,True,True));self.assertTrue(a.abort_latched)
        self.assertFalse(a.update(1.02,contact,True,True))
        self.assertFalse(a.update(1.04,contact,False,True))
        self.assertTrue(a.update(1.06,contact,True,True))
        b=LmCesSequence(c);b.update(0,contact&~0o1000,True,False)
        self.assertTrue(b.abort_latched) # PGNS has its own original staging path.
    def test_clock_continuity_uses_source_instruction_quantum(self):
        from ags_powered_abort import clock_continuity
        start={'LM':2560000,'AGS':30720010};end={'LM':4266667,'AGS':51200070}
        self.assertTrue(clock_continuity(start,end,30,20)['passed'])
        for name in ('LM','AGS'):
            bad=dict(end);bad[name]=0;self.assertFalse(clock_continuity(start,bad,30,20)['passed'])
        bad=dict(end);bad['AGS']=51200107;self.assertFalse(clock_continuity(start,bad,30,20)['passed'])
    def test_fast_cdu_bound_and_counter_acknowledgment(self):
        for value in (True,0,65,1.1):
            with self.assertRaises(ValueError):AttitudeCduLink(value)
        a=AttitudeCduLink(64)
        body=advance([1,0,0,0],[60*a.quantum,0,0],1)
        lm=dict(channel12=0,cdu=[0,0,0]);ags=dict(angle_inputs=[0,0,0])
        self.assertEqual(a.plan(body,[1,0,0,0],lm,ags,.02),[60,0,0])
        a.commit([60,0,0])
        with self.assertRaisesRegex(ValueError,'diverged'):a.plan(body,[1,0,0,0],lm,ags,.04)
        lm['cdu']=[60,0,0];ags['angle_inputs']=[0,240,0]
        self.assertEqual(a.plan(body,[1,0,0,0],lm,ags,.04),[0,0,0])
        body=advance([1,0,0,0],[125*a.quantum,0,0],1)
        with self.assertRaisesRegex(ValueError,'slice limit'):a.plan(body,[1,0,0,0],lm,ags,.06)

if __name__=='__main__':unittest.main()
