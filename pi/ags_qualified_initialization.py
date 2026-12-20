"""Navigation-qualified FP8 initialization through original P27/P51/V47 and DEDA.

Explicit synthetic high lunar orbit and ideal freefall ASA inputs. No flight
memory writes. Qualification is software behavior, not historical calibration.
"""
import copy
import json
from pathlib import Path
from agc_state_units import decode_arithmetic
from cfs_vehicle import check_barrier
from original_cfs_client import TARGETS
from procedure_schedule import tick
from v47_navigation import procedure,run_native,assess_transfer
from v47_cfs_acceptance import assess_format,signed18
from v47_orbit_reference import assess,propagate

ROOT=Path(__file__).resolve().parent
ASA_CHANNELS=(0o13,0o11,0o12,0o14,0o15,0o16)
MATRIX_ADDRESSES=(0o130,0o131,0o132,0o140,0o141,0o142,0o134,0o135,0o136)


def configuration():
    cfg=json.loads((ROOT/'scenarios/dual-agc-initialization.json').read_text())
    cfg['name']='Synthetic high lunar orbit for FP8 powered-abort qualification'
    for computer in cfg['computers'].values():
        computer['states']['LM']['position_m']=[1847400,0,0]
        computer['states']['CSM']['position_m']=[0,1907400,0]
    return json.dumps(cfg,sort_keys=True).encode()


class Session:
    """Keep initialized computers alive across the navigation/vehicle handoff."""
    def __init__(self,bridge=None):
        self.bridge=bridge;self.computers={};self.sequence=0;self.freefall=True

    def factory(self,name):
        from original_runtime import Computer
        c=Computer(name);self.computers['LM' if name=='Luminary210' else 'AGS']=c
        if name=='FP8':
            raw=c.advance
            def advance(seconds,**kw):
                if abs(seconds-.02)>1e-12:raise ValueError('Shared 20 ms ASA interval required')
                if self.freefall:
                    for ch in ASA_CHANNELS:
                        if c.lib.cpu_port_packet(ch,640):raise ValueError('ASA input rejected')
                return raw(seconds,**kw)
            c.advance=advance
        return c

    def command(self,name,action,address=0,value=0):
        if self.bridge:
            if name=='AGS' and action=='step' and self.freefall:
                for ch in ASA_CHANNELS:self.bridge.command('AGS','ags_packet',ch,640)
            return self.bridge.command(name,action,address,value)
        c=self.computers[name]
        if action=='input':r=c.lib.cpu_input(address,value)
        elif action=='ags_packet':r=c.lib.cpu_port_packet(address,value)
        elif action=='deda_buffer':r=c.lib.cpu_deda(f'{address:03o}{int(value<0)}{abs(value):05d}'.encode())
        else:raise ValueError('Unsupported native hardware action')
        if r:raise ValueError('Hardware input rejected')

    @property
    def states(self):return self.bridge.states
    def wait(self,*args,**kw):return self.bridge.wait(*args,**kw)
    def close(self):pass # The owning isolated runtime closes the bridge.

    def memory(self,address):
        if not 0<=address<=0o777:raise ValueError('FP8 diagnostic address out of range')
        if self.bridge:return self.bridge.command('AGS','memory_read',address)['input_read']
        return self.computers['AGS'].lib.cpu_memory(0,address)

    def advance(self,seconds):
        for _ in range(tick(seconds)):
            self.sequence+=1
            if self.bridge:
                for name in TARGETS:self.command(name,'step',self.sequence,2)
                check_barrier(self.bridge.states,self.sequence)
            else:
                for c in self.computers.values():c.advance(.02,ceil_boundary=True)

    def mode(self,value,raw_expected):
        for contact in (0o757777,0o777777):
            self.command('AGS','input',5,contact);self.advance(1.1)
        self.command('AGS','deda_buffer',0o400,value);self.advance(3)
        actual=self.memory(0o400)
        if actual!=raw_expected:raise ValueError(f'FP8 mode readback {actual} != {raw_expected}')
        return dict(entry=value,actual=actual,seconds=self.sequence/50)

    def initialize(self,initialization_bytes=None, *, body_to_inertial=None):
        source=configuration() if initialization_bytes is None else initialization_bytes
        if not isinstance(source,bytes):raise ValueError("Initialization must be encoded scenario bytes")
        p=procedure(source, body_to_inertial=body_to_inertial)
        if self.bridge:
            from cfs_procedure import run
            report=run(p,bridge_factory=lambda:self,navigation=True)
            report['transfer_assessment']=assess_transfer(report)
        else:report=run_native(p,computer_factory=self.factory)
        self.sequence=tick(p['duration'])
        report['format_assessment']=assess_format(report)
        report['orbit_assessment']=assess(report,source,body_to_inertial=body_to_inertial)
        if not all(report[k]['passed'] for k in ('transfer_assessment','format_assessment')):

            return dict(passed=False,initialization=report)
        modes=[self.mode(30000,49152)]
        self.advance(20)
        modes.append(self.mode(0,0));self.advance(2)
        matrix=[self.memory(a) for a in MATRIX_ADDRESSES]
        epoch=signed18(self.memory(0o377))*2+(self.memory(0o353)&0o377777)/65536
        actual=[signed18(self.memory(a))*64*.3048 for a in range(0o340,0o343)]
        actual += [signed18(self.memory(a))/16*.3048 for a in range(0o360,0o363)]
        initial=json.loads(source)['computers']['LM']['states']['LM']
        y=propagate(initial['position_m']+initial['velocity_m_s'],epoch)
        words=report['final_computers']['LM']['state']['pgns_initialization']['reference_matrix']
        rotation=[[decode_arithmetic(words[6*i+2*j:6*i+2*j+2],2) for j in range(3)] for i in range(3)]
        expected=[sum(rotation[i][j]*y[k+j] for j in range(3)) for k in (0,3) for i in range(3)]
        errors=[a-b for a,b in zip(actual,expected)]
        # Original 512 ft transmitted position and .5 ft/s velocity resolutions.
        # Explicit engineering envelope for omitted lunar harmonics in the independent
        # two-body reference. Original LEMPREC uses OBLATE (J2/J3/J4/J22/C31);
        # this is NOT a claim of one-word precision-gravity accuracy.
        acceleration_bound=.002
        bounds=[512*.3048+.5*acceleration_bound*epoch**2]*3+[.5*.3048+acceleration_bound*epoch]*3
        transfer_reference=report['orbit_assessment'].get('vehicles',{})
        transfer_epoch=report['orbit_assessment'].get('epoch_seconds',0)
        transfer_bounds=[512*.3048+.5*acceleration_bound*transfer_epoch**2]*3+[.5*.3048+acceleration_bound*transfer_epoch]*3
        transfer_bounded=len(transfer_reference)==2 and all(all(abs(e)<=b for e,b in zip(v['error'],transfer_bounds)) for v in transfer_reference.values())
        checks=dict(transfer=report['passed'],bounded_transfer_reference=transfer_bounded,alignment=matrix==[65536,0,0,0,65536,0,0,0,65536],
                    navigation=all(abs(e)<=b for e,b in zip(errors,bounds)))
        return dict(passed=all(checks.values()),checks=checks,initialization=report,modes=modes,
                    matrix=matrix,navigation=dict(epoch=epoch,actual=actual,expected=expected,error=errors,bounds=bounds,omitted_acceleration_bound_m_s2=acceleration_bound,bound_basis='Documented engineering estimate for omitted precision lunar gravity; not flight calibration'),
                    elapsed_seconds=self.sequence/50,configuration=json.loads(source),
                    scope='Synthetic high-orbit initialization and original FP8 alignment; powered abort assessed separately',
                    historical_trajectory_validated=False)
