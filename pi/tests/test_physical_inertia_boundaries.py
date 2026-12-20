import copy
import unittest
from rigid_body import RigidBody,assembly_inertia
from staging import AttachedStage
from tests.test_rigid_body import fixture,diagonal

class PhysicalInertiaBoundaryTests(unittest.TestCase):
    def test_positive_definite_but_impossible_body_rejected(self):
        with self.assertRaises(ValueError):RigidBody(diagonal(1,1,3),[1,0,0,0],[0,0,0])

    def test_assembly_cannot_hide_impossible_component(self):
        # The sum is realizable, but the first constituent is not.
        for a,b in ((diagonal(1,1,3),diagonal(5,5,5)),(diagonal(5,5,5),diagonal(1,1,3))):
            with self.assertRaises(ValueError):assembly_inertia(10,10,a,b,[0,0,0])

    def test_physical_outflow_cannot_leave_impossible_retained_body(self):
        b=RigidBody(diagonal(100,100,100),[1,0,0,0],[.1,.2,.3]);before=copy.deepcopy(b.__dict__)
        with self.assertRaises(ValueError):b.step_mass_flow(.02,[0,0,0],diagonal(1,1,3))
        self.assertEqual(b.__dict__,before)

    def test_attached_stage_rejects_invalid_geometry_at_configuration(self):
        for key in ('retained_inertia_kg_m2','released_inertia_kg_m2'):
            c=fixture()['attached_stage'];c['rigid_separation'][key]=diagonal(1,1,3)
            with self.assertRaises(ValueError):AttachedStage(c)

    def test_planar_body_and_valid_values_preserved_exactly(self):
        for inertia in (diagonal(1,1,2),[[4,.2,.1],[.2,5,.3],[.1,.3,6]]):
            b=RigidBody(inertia,[1,0,0,0],[0,0,0]);self.assertEqual(b.inertia,inertia)
            b.step_mass_flow(.02,[0,0,0],inertia);self.assertEqual(b.inertia,inertia)

if __name__=='__main__':unittest.main()
