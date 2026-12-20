import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock
from cm_post_docking_departure import execute
class DepartureGuards(unittest.TestCase):
 def fixture(self):
  p=NS(seconds=10.,position=[0.,0.,0.],fault=None,rcs=NS(fuel=100.),sps=NS(command=False))
  t=NS(seconds=10.,position=[5.,0.,0.])
  j=NS(phase='hard_docked',ring_latches=[True]*12,fault=None,release=Mock())
  return Mock(status=lambda:{'dsky':{'program':'00'}}),NS(cm=p,target=t,joint=j,link=NS(fault=None))
 def test_failed_preconditions_do_not_release_or_advance(self):
  for fault in ('clock','sps','latches','fuel','geometry','link'):
   cm,a=self.fixture();advance=Mock()
   if fault=='clock':a.target.seconds=11.
   elif fault=='sps':a.cm.sps.command=True
   elif fault=='latches':a.joint.ring_latches=[]
   elif fault=='fuel':a.cm.rcs.fuel=49.
   elif fault=='geometry':a.target.position=[0.,0.,0.]
   else:a.link.fault='lost acknowledgment'
   with self.subTest(fault=fault),self.assertRaises(ValueError):execute(cm,a,advance)
   a.joint.release.assert_not_called();advance.assert_not_called()
if __name__=='__main__':unittest.main()
