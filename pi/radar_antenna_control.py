"""Explicit LGC radar-rate command and resolver interface; no inferred calibration."""
import copy
import math
from reference_frames import vector

class RadarAntennaControl:
    def __init__(self, config):
        keys={"rate_deg_s_per_count","rate_time_constant_s","resolver_sign",
              "resolver_zero_deg","resolver_rate_counts_s","provenance"}
        if not isinstance(config,dict) or set(config)!=keys:
            raise ValueError("Complete LGC radar control calibration required")
        if not isinstance(config["provenance"],str) or not config["provenance"].strip():
            raise ValueError("Radar control provenance required")
        gain=vector(config["rate_deg_s_per_count"],2,"Radar rate gain")
        tau=vector(config["rate_time_constant_s"],2,"Radar rate response")
        zero=vector(config["resolver_zero_deg"],2,"Resolver zero")
        if any(not 0<abs(x)<=10 for x in gain) or any(not 0<x<=60 for x in tau) or any(abs(x)>360 for x in zero):
            raise ValueError("Radar control parameters outside supported envelope")
        if not isinstance(config["resolver_sign"],list) or len(config["resolver_sign"])!=2 or any(type(x)is not int or x not in (-1,1) for x in config["resolver_sign"]):
            raise ValueError("Explicit resolver axis signs required")
        rate=config["resolver_rate_counts_s"]
        if type(rate) not in (int,float) or not math.isfinite(rate) or not 0<rate<=6400:
            raise ValueError("Resolver delivery rate must be positive and at most 6400 counts/s")
        self.config=copy.deepcopy(config);self.state=None;self.auto_track=False
        self.last_feedback=None;self.fraction=0.;self.total=[0,0]

    def bind(self,lm):
        state=lm.get("radar",{}).get("cdu")
        channel=lm.get("channel12")
        if not isinstance(state,dict) or type(channel)is not int or not 0<=channel<=32767:
            raise ValueError("Updated original-engine radar CDU telemetry required")
        for key in ("error_counts","angles"):
            values=state.get(key)
            if not isinstance(values,list) or len(values)!=2 or any(type(x)is not int for x in values):
                raise ValueError("Complete radar CDU axis telemetry required")
        if any(not 0<=x<32768 for x in state["angles"]) or any(abs(x)>2**53 for x in state["error_counts"]):
            raise ValueError("Radar CDU telemetry outside representable range")
        if type(state.get("zero"))is not bool or type(state.get("enabled"))is not bool:
            raise ValueError("Radar CDU control discretes required")
        if state["zero"]!=bool(channel&1) or state["enabled"]!=bool(channel&2):
            raise ValueError("Inconsistent radar CDU control telemetry")
        self.state=copy.deepcopy(state);self.auto_track=bool(channel&0o20000)

    def rates(self):
        if self.state is None:raise ValueError("Bind original LGC radar state before advancing")
        if self.state["zero"] or not self.state["enabled"]:return [0.,0.]
        return [v*g for v,g in zip(self.state["error_counts"],self.config["rate_deg_s_per_count"])]

    def feedback(self,seconds,angles,*,powered=True):
        if type(powered)is not bool:raise ValueError("Explicit resolver supply required")
        angles=vector(angles,2,"Resolver angles")
        if self.state is None:raise ValueError("Bind original LGC radar state before feedback")
        if type(seconds)not in (int,float) or not math.isfinite(seconds) or seconds<0:
            raise ValueError("Finite resolver delivery time required")
        dt=0 if self.last_feedback is None else seconds-self.last_feedback
        if not 0<=dt<=(.02+12/1024000+1e-9):raise ValueError("Resolver feedback requires monotonic steps of at most 20 ms")
        credit=dt*self.config["resolver_rate_counts_s"]+self.fraction
        budget=min(128,math.floor(credit+1e-9))
        fraction=max(0.,credit-math.floor(credit+1e-9))
        wanted=[math.floor((a*s+z)*32768/360+.5)%32768 for a,s,z in zip(
                angles,self.config["resolver_sign"],self.config["resolver_zero_deg"])]
        changes=[]
        for goal,current in zip(wanted,self.state["angles"]):
            delta=(goal-current+16384)%32768-16384
            changes.append(0 if self.state["zero"] or not powered else max(-budget,min(budget,delta)))
        self.last_feedback=seconds;self.fraction=0. if self.state["zero"] or not powered else fraction
        self.total=[a+b for a,b in zip(self.total,changes)]
        return changes

    def snapshot(self):
        return dict(configuration=copy.deepcopy(self.config),state=copy.deepcopy(self.state),
                    auto_track_enabled=self.auto_track,total_resolver_pulses=self.total[:],
                    last_feedback_seconds=self.last_feedback,flight_calibration_verified=False)
