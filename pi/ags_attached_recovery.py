"""Initialized attached-LM retained-core recovery; synthetic engineering bench."""
from ags_retained_recovery import RecoverySession
from ags_powered_abort import configuration
from ags_physical_recovery import resume
from lunar_environment import LunarEnvironment

def execute(bridge=None):
 s=RecoverySession(bridge);initial=s.initialize()
 if not initial['passed']:return dict(passed=False,initialization=initial)
 epoch=s.sequence/50;c=configuration(initial,epoch)
 c['body_rate_rad_s']=[.005,-.004,.003]
 c['initial_state_basis']+='; prescribed small three-axis initial rates for attached recovery, engineering test disturbance'
 plant=LunarEnvironment(c)
 return resume(s,plant,initial,epoch,[],attached_outage=True,qualify_hardware=True)
