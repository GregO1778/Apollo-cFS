"""Retained-core restart and original P27 clock/state reload diagnostic.

Engineering restart at a paused boundary. Does not reconnect a flight vehicle,
claim alignment recovery, or model the electrical power-on transient.
"""
from agc_clock_initialization import apply_clock_increment
from agc_p27 import apply_physical_state
from v47_orbit_reference import propagate

def execute(computer):
 computer.command(dict(command='step',seconds=2))
 for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):computer.command(dict(command='key',key=key))
 before=computer.command(dict(command='state'))
 reset=computer.command(dict(command='retained_reset'))
 computer.command(dict(command='step',seconds=2))
 for key in ('RSET','VERB','3','7','ENTER','0','0','ENTER'):computer.command(dict(command='key',key=key))
 # Explicit 3-second missed mission-time estimate; not CPU execution catch-up.
 clock=apply_clock_increment(computer,300)
 epoch=clock['after']['centiseconds']['clock']/100
 vector=propagate([1847400.,0.,0.,0.,1600.,0.],epoch)
 nav=apply_physical_state(computer,'LM',vector[:3],vector[3:],epoch,'moon')
 final=computer.command(dict(command='state'))
 checks=dict(reset_clock_retained=before['cycles']==reset['cycles'],reset_vector=reset['pc']==0o4000,clock_reloaded=clock['passed'],navigation_words_reloaded=nav['passed'],returned_to_p00=final['dsky']['program']=='00',execution_resumed=final['cycles']>reset['cycles'])
 return dict(passed=all(checks.values()),checks=checks,before=before,reset=reset,clock=clock,navigation=nav,final=final,physical_alignment_recovered=False,flight_controls_reconnected=False,hardware_power_transient_qualified=False)
