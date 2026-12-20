"""Original Luminary powered-flight runner over acknowledged cFS commands.

Requires exclusive ownership of a fresh, paused four-computer cFS runtime.
No flight image, program counter or erasable word is written by the host.
Only the LM vehicle is coupled; other original computers share step barriers.
"""
import copy,json,math,sys
from pathlib import Path
from fractions import Fraction
from original_runtime import PROGRAMS,KEYS,decode_dsky
from cfs_vehicle import Bridge,check_barrier
from original_cfs_client import ACTIONS,TARGETS


class CfsLmComputer:
    def __init__(self,bridge,target='LM'):
        if target not in ('CM','LM'):raise ValueError('CM or LM AGC target required')
        self.target=target
        self.bridge=bridge;self.program='Luminary210' if target=='LM' else 'Artemis072';self.kind='agc';self.hz=PROGRAMS[self.program][2]
        self.lib=self;self.wire_capture_enabled=False;self.sequence=0
        check_barrier(bridge.states,0)
        if any(s['cycles'] for s in bridge.states.values()):raise ValueError('Fresh original cFS computers required')

    def status(self):
        packet=self.bridge.states[self.target];s=copy.deepcopy(packet['state'])
        if packet['fault'] or not packet['paused']:raise ValueError('Original cFS LM fault or lost pause')
        s.pop('wire_batch',None);s.pop('wire_batch_empty',None)
        # Match the native adapter: AGC registers are 16-bit bit patterns.
        # cFS transports signed C register values in unsigned 32-bit fields.
        for key in ('a','l','q','eb','fb','pc'):
            if key in s:s[key]&=65535
        s['cycles']=packet['cycles'];s['seconds']=float(Fraction(packet['cycles'],1)/self.hz)
        s['dsky']=decode_dsky(s['relays']);s['sensors']=dict(cdu=s['cdu'])
        s.update(kind='agc',program_name=self.program,loaded=True)
        return s

    def advance(self,seconds,ceil_boundary=False):
        if type(seconds) not in (int,float) or not math.isfinite(seconds) or not 0<seconds<=10:
            raise ValueError('Positive bounded cFS interval required')
        steps=round(seconds/.02)
        if steps<1 or abs(steps*.02-seconds)>1e-8:raise ValueError('cFS powered coupling requires 20 ms intervals')
        for _ in range(steps):
            target=self.sequence+1
            if getattr(self,'parallel_barriers',False):
                from cfs_barrier_batch import step_all
                step_all(self.bridge,target)
            else:
                for name in TARGETS:self.bridge.command(name,'step',target,2)
            check_barrier(self.bridge.states,target);self.sequence=target

    def cpu_cycles(self):return self.bridge.states[self.target]['cycles']
    def cpu_input(self,address,value):self.bridge.command(self.target,'input',address,value);return 0
    def cpu_input_bit(self,address,bit,value):self.bridge.command(self.target,'input_bit',address|(bit<<9),value);return 0
    def cpu_input_read(self,address):return self.bridge.command(self.target,'input_read',address)['input_read']
    def cpu_memory(self,bank,address):
        if type(bank) is not int or type(address) is not int or not 0<=bank<8 or not 0<=address<0o400:
            raise ValueError('Read-only physical erasable address required')
        physical=bank*0o400+address;s=self.bridge.states[self.target]['state']
        # These arrays belong to this same confirmed, paused telemetry sample.
        if 0o32<=physical<=0o34:return s['cdu'][physical-0o32]
        if self.target=='CM':return self.bridge.command(self.target,'memory_read',physical)['input_read']
        init=s['pgns_initialization']
        for start,key in ((0o24,'clock_words'),(0o1706,'tephem_words'),(0o1731,'reference_matrix'),
                          (0o2020,'landing_site_words'),(0o1626,'lm_state_vector'),(0o1554,'csm_state_vector')):
            words=init[key]
            if start<=physical<start+len(words):return words[physical-start]
        return self.bridge.command(self.target,'memory_read',physical)['input_read']
    def cpu_pulse(self,address,kind):self.bridge.command(self.target,'pulse',address,kind);return 0
    def cpu_radar(self,selection,word,good,high):self.bridge.command(self.target,'radar',selection|(good<<3)|(high<<4),word);return 0

    def cpu_radar_resolver(self,address,count):
        if self.target!='LM' or address not in (0o35,0o36) or type(count) is not int or not -128<=count<=128:raise ValueError('Bounded LM radar resolver pulses required')
        self.bridge.command(self.target,'radar_resolver',address,count);return 0

    def command(self,c):
        name=c.get('command')
        if name=='state':return self.status()
        if name=='memory':return dict(value=self.cpu_memory(c.get('bank',0),c.get('address',0)))
        if name=='wire_enable':
            self.bridge.command(self.target,'wire_enable');self.wire_capture_enabled=True
        elif name=='wire_drain':
            if getattr(self,'bulk_wire_capture',False):
                from cfs_wire_capture import drain
                return dict(frames=drain(self.bridge,self.target))
            frames=[]
            for _ in range(8192):
                p=self.bridge.command(self.target,'wire_pop')
                if not p['wire_available']:return dict(frames=frames)
                frames.append(dict(address=p['wire_address'],value=p['wire_value'],cycle=p['wire_cycle'],sequence=p['wire_sequence']))
            raise ValueError('Electrical output drain exceeded bounded capture capacity')
        elif name=='navigation_enable':
            if self.target!='LM':raise ValueError('LM navigation transmitter required')
            self.bridge.command('LM','navigation_enable')
        elif name=='navigation_drain':
            if self.target!='LM':raise ValueError('LM navigation transmitter required')
            frames=[]
            for _ in range(65):
                p=self.bridge.command('LM','navigation_pop')
                if not p['navigation_available']:return dict(frames=frames)
                frames.append(dict(word=p['navigation_word'],cycle=p['navigation_cycle']))
            raise ValueError('Navigation capture exceeds bounded queue')
        elif name=='retained_reset':self.bridge.command(self.target,'retained_reset')
        elif name=='step':self.advance(c.get('seconds',1))
        elif name=='key':
            key=c.get('key')
            if key=='PRO':
                self.cpu_input_bit(0o32,13,0);self.advance(.2);self.cpu_input_bit(0o32,13,1)
            elif key in KEYS:
                self.cpu_input(0o15,KEYS[key]);self.advance(.2);self.cpu_input(0o15,0)
            else:raise ValueError('Known DSKY key required')
            self.advance(.1)
        else:raise ValueError('Unsupported original-flight adapter command')
        return self.status()


def run(phase,output,progress=None):
    import original_runtime
    from lm_powered_acceptance import run_ascent,run_descent,assess_ascent,assess_descent
    bridge=Bridge();old=original_runtime.Computer
    try:
        bridge.wait(lambda:len(bridge.states)==4,timeout=20)
        computer=CfsLmComputer(bridge)
        original_runtime.Computer=lambda program:computer if program=='Luminary210' else (_ for _ in ()).throw(ValueError('LM adapter only'))
        result=(run_ascent if phase=='ascent' else run_descent)(.02,progress)
        result['acceptance']=(assess_ascent if phase=='ascent' else assess_descent)(result)
        result['backend']='Original Luminary in NASA cFS; acknowledged software-bus I/O'
        result['final_cfs_computers']=bridge.states
        result['bridge_diagnostics']=bridge.diagnostics();result['historical_flight_validated']=False
    except Exception as error:
        result=dict(acceptance=dict(passed=False,error_type=type(error).__name__,error=str(error)),
                    final_cfs_computers=bridge.states,bridge_diagnostics=bridge.diagnostics())
    finally:
        original_runtime.Computer=old;bridge.close()
    Path(output).write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    return result

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('phase',choices=('ascent','descent'));p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();result=run(a.phase,a.output,lambda *args:print(*args,flush=True))
    print(json.dumps(result['acceptance']));raise SystemExit(0 if result['acceptance']['passed'] else 1)
