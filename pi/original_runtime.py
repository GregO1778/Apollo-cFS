"""Original Apollo computers, each hosted in an isolated, bounded worker process.

GPL-2.0-or-later. This bench does not connect the demonstration lander to flight I/O.
"""
import atexit
import ctypes
from fractions import Fraction
import json
import hashlib
import math
import multiprocessing
import os
from pathlib import Path
import re
import threading
import tempfile
import time
from original.telemetry import decode as decode_lvdc

ROOT=Path(__file__).resolve().parent/'original'
PROGRAMS={
    'Luminary210':('agc','Luminary210/Luminary210.bin',Fraction(1024000,12)),
    'Artemis072':('agc','Artemis072/Artemis072.bin',Fraction(1024000,12)),
    'FP8':('ags','FP8/FP8.bin',1024000),
    'AS512':('lvdc','AS512/AS512-runtime',Fraction(2048000,168)),
}
from p27_inputs import KEYS
DIGITS={0:' ',21:'0',3:'1',25:'2',27:'3',15:'4',30:'5',28:'6',19:'7',29:'8',31:'9'}
AGS_SIGNALS={'theta':0,'phi':1,'psi':2,'q':0o11,'r':0o12,'p':0o13,'vx':0o14,'vy':0o15,'vz':0o16,'downlink':0o17}

def library_path(kind):
    suffix='.dll' if os.name=='nt' else '.so'
    electrical=ROOT/'bin'/(kind+'-electrical'+suffix)
    if electrical.exists():return electrical
    links=ROOT/'bin'/('agc-links'+suffix)
    if kind=='agc' and links.exists():return links
    navigation=ROOT/'bin'/('agc-navigation'+suffix)
    return navigation if kind=='agc' and navigation.exists() else ROOT/'bin'/(kind+suffix)

def decode_dsky(relays):
    def pair(row):return DIGITS.get((relays[row]>>5)&31,'?')+DIGITS.get(relays[row]&31,'?')
    def sign(plus,minus):return '+' if relays[plus]&1024 else '-' if relays[minus]&1024 else ' '
    return {'program':pair(11),'verb':pair(10),'noun':pair(9),
        'registers':[sign(7,6)+pair(8)[1]+pair(7)+pair(6),
                     sign(5,4)+pair(5)+pair(4)+pair(3)[0],
                     sign(2,1)+pair(3)[1]+pair(2)+pair(1)]}

class Computer:
    """Used only inside a worker: engine globals are never shared between machines."""
    def __init__(self,program):
        self.program=program
        self.kind,self.image,self.hz=PROGRAMS[program]
        self.library=library_path(self.kind)
        self.lib=ctypes.CDLL(str(self.library))
        self.lib.cpu_load.argtypes=[ctypes.c_char_p]
        self.lib.cpu_status.restype=ctypes.c_char_p
        self.lib.cpu_cycles.restype=ctypes.c_ulonglong
        for name in ('cpu_step','cpu_input','cpu_memory'):
            getattr(self.lib,name).restype=ctypes.c_int
        self.lib.cpu_step.argtypes=[ctypes.c_int]
        self.lib.cpu_input.argtypes=[ctypes.c_int,ctypes.c_int]
        self.lib.cpu_memory.argtypes=[ctypes.c_int,ctypes.c_int]
        if hasattr(self.lib,'cpu_wire_pop'):
            self.lib.cpu_wire_pop.argtypes=[ctypes.POINTER(ctypes.c_uint)]*2+[ctypes.POINTER(ctypes.c_ulonglong)]*2
            self.lib.cpu_input_bit.argtypes=[ctypes.c_int]*3
            self.lib.cpu_input_read.argtypes=[ctypes.c_int]
        if self.kind=='ags':
            self.lib.cpu_deda.argtypes=[ctypes.c_char_p]
            self.lib.cpu_port_packet.argtypes=[ctypes.c_int,ctypes.c_int]
            self.lib.cpu_input_port.argtypes=[ctypes.c_int]
        if self.kind=='agc':
            self.lib.cpu_pulse.argtypes=[ctypes.c_int,ctypes.c_int]
            if hasattr(self.lib,'cpu_navigation_pop'):
                self.lib.cpu_navigation_pop.argtypes=[ctypes.POINTER(ctypes.c_uint),ctypes.POINTER(ctypes.c_ulonglong)]
            if hasattr(self.lib,'cpu_radar'):
                self.lib.cpu_radar.argtypes=[ctypes.c_int]*4
                self.lib.cpu_radar.restype=ctypes.c_int
                self.lib.cpu_radar_status.restype=ctypes.c_char_p
        if self.kind=='lvdc':self.lib.cpu_telemetry.restype=ctypes.c_char_p
        self.image_path=str(ROOT/'programs'/self.image).encode()
        if self.lib.cpu_load(self.image_path):raise ValueError('Original program failed to load')
        if self.kind=='agc' and hasattr(self.lib,'cpu_set_vehicle'):self.lib.cpu_set_vehicle(int(program=='Artemis072'))
        self.target=Fraction(0)
        self.revision=0
        self.wire_capture_enabled=False
        self.cdu_ready={axis:Fraction(0) for axis in 'xyz'}

    def advance(self,seconds,ceil_boundary=False):
        if isinstance(seconds,bool) or not isinstance(seconds,(int,float)) or not math.isfinite(seconds) or not 0<seconds<=10:
            raise ValueError('Advance must be greater than zero and at most 10 seconds')
        if hasattr(self.lib,'cpu_core_lost') and self.lib.cpu_core_lost():raise ValueError('Erased core requires explicit restart')
        self.revision+=1
        self.target+=Fraction(str(seconds))*self.hz
        boundary=math.ceil(self.target) if ceil_boundary else math.floor(self.target)
        current=json.loads(self.lib.cpu_status())['cycles']
        while current<boundary:
            count=min(1024000,boundary-current)
            if self.lib.cpu_step(count)<0:raise ValueError('Execution stopped on an emulator fault; inspect status and engine log')
            current=json.loads(self.lib.cpu_status())['cycles']

    def status(self):
        s=json.loads(self.lib.cpu_status())
        if self.kind=='lvdc':s['telemetry']=decode_lvdc(json.loads(self.lib.cpu_telemetry()))
        if self.kind=='agc':
            if hasattr(self.lib,'cpu_radar_status'):s['radar']=json.loads(self.lib.cpu_radar_status())
            s['sensors']={name:[self.lib.cpu_memory(0,base+i) for i in range(3)] for name,base in [('pipa',0o37),('cdu',0o32)]}
            if self.program=='Artemis072':s['optics']=[self.lib.cpu_memory(0,0o35),self.lib.cpu_memory(0,0o36)]
            for key in ('a','l','q','eb','fb','pc'):s[key]&=65535
            s['dsky']=decode_dsky(s['relays'])
            from agc_initialization_profiles import diagnostics
            s['pgns_initialization']=diagnostics(self.program,self.lib.cpu_memory)
        elif self.kind=='ags':
            s['input_ports']=[self.lib.cpu_input_port(i) for i in range(17)]
            # Addresses from the bundled FP8 assembler listing, not generic AGS addresses.
            s['navigation_initialization']={
                'receive_request':self.lib.cpu_memory(0,0o414),
                'initialize_flag':self.lib.cpu_memory(0,0o563),
                'word_count':self.lib.cpu_memory(0,0o562),
                'data_received_flag':self.lib.cpu_memory(0,0o571),
                'buffer':[self.lib.cpu_memory(0,0o240+i) for i in range(16)],
                'epoch_words':[self.lib.cpu_memory(0,a) for a in (*range(0o200,0o203),*range(0o204,0o207),*range(0o420,0o423),*range(0o424,0o427),0o520,0o521,0o524,0o525)],
                'flight_alignment_validated':False}
            s['downlink_ready']=bool(s['input_ports'][4]&0o200000)
            digits=[self.lib.cpu_deda_digit(i) for i in range(9)]
            s['deda_digits']=digits
            s['deda_updates']=self.lib.cpu_deda_count()
            s['deda_address']=''.join(str(x) if x<10 else ' ' for x in digits[:3])
            s['deda_value']=('+' if digits[3]==0 else '-' if digits[3]==1 else ' ')+''.join(str(x) if x<10 else ' ' for x in digits[4:])
        s.update(program_name=self.program,kind=self.kind,seconds=float(s['cycles']/self.hz),loaded=True,
                 environment='Computer bench: spacecraft sensors and vehicle dynamics are not connected')
        return s

    def command(self,c):
        name=c.get('command')
        if hasattr(self.lib,'cpu_core_lost') and self.lib.cpu_core_lost() and name not in ('state','memory','core_restart'):raise ValueError('Erased core requires explicit restart')
        if name in ('core_erase','core_restart'):
            if self.kind not in ('agc','ags') or not hasattr(self.lib,'cpu_core_erase'):raise ValueError('Core restart unsupported')
            result=self.lib.cpu_core_erase() if name=='core_erase' else self.lib.cpu_core_restart(self.image_path)
            if result:raise ValueError('Core operation rejected')
            self.revision+=1
        elif name=='state':pass
        elif name=='retained_reset':
            if self.kind not in ('agc','ags') or not hasattr(self.lib,'cpu_retained_reset'):raise ValueError('Retained reset unsupported')
            if self.lib.cpu_retained_reset():raise ValueError('Retained reset rejected: drain interfaces and leave standby first')
            self.revision+=1
        elif name=='rhc':
            if self.program!='Luminary210':raise ValueError('RHC profile is for the LM')
            from spacecraft_controls import rhc_events
            events=rhc_events(0,c.get('roll',0),c.get('pitch',0),c.get('yaw',0))
            for e in events:
                if e['action']=='input':result=self.lib.cpu_input(e['address'],e['value'])
                else:result=self.lib.cpu_input_bit(e['address']&511,e['address']>>9,e['value'])
                if result:raise ValueError('RHC input rejected')
            self.revision+=1
        elif name=='resolver_enable':
            initial=c.get('initial_bank',2)
            if self.kind!='lvdc' or type(initial) is not int or not 0<=initial<6 or not hasattr(self.lib,'cpu_resolver_enable'):
                raise ValueError('LVDC initial resolver bank required')
            if self.lib.cpu_resolver_enable(initial):raise ValueError('Enable resolver mux once before execution')
        elif name=='resolver_sample':
            bank=c.get('bank');value=c.get('value')
            if self.kind!='lvdc' or type(bank) is not int or not 0<=bank<6 or type(value) is not int or not 0<=value<1<<26 or not hasattr(self.lib,'cpu_resolver_sample'):
                raise ValueError('Valid LVDC resolver bank and word required')
            if self.lib.cpu_resolver_sample(bank,value):raise ValueError('Resolver sample rejected')
        elif name=='interrupt_enable':
            if self.kind!='lvdc' or not hasattr(self.lib,'cpu_interrupt_enable'):
                raise ValueError('LVDC interrupt-line adapter required')
            if self.lib.cpu_interrupt_enable(1):raise ValueError('Enable interrupt lines once before execution')
        elif name=='interrupt_source':
            bit,level=c.get('bit'),c.get('level')
            if self.kind!='lvdc' or type(bit) is not int or not 1<=bit<24 or type(level) is not int or level not in (0,1) or not hasattr(self.lib,'cpu_interrupt_source'):
                raise ValueError('External LVDC interrupt bit and Boolean integer level required')
            if self.lib.cpu_interrupt_source(bit,level):raise ValueError('Interrupt line rejected; enable before execution')
        elif name=='selector_enable':
            powered=c.get('powered_stage_mask')
            if self.kind!='lvdc' or type(powered) is not int or not 0<=powered<(1<<26) or not hasattr(self.lib,'cpu_selector_enable'):raise ValueError('LVDC selector configuration required')
            if self.lib.cpu_selector_enable(powered):raise ValueError('Selector must be enabled once before execution')
        elif name=='selector_drain':
            if self.kind!='lvdc' or not hasattr(self.lib,'cpu_selector_pop'):raise ValueError('LVDC selector unavailable')
            stage=ctypes.c_uint();address=ctypes.c_uint();cycle=ctypes.c_ulonglong();sequence=ctypes.c_ulonglong();events=[]
            while True:
                result=self.lib.cpu_selector_pop(ctypes.byref(stage),ctypes.byref(address),ctypes.byref(cycle),ctypes.byref(sequence))
                if result<0:raise ValueError('Selector fault; restart required')
                if not result:break
                events.append(dict(stage_mask=stage.value,address=address.value&127,complemented=bool(address.value&128),cycle=cycle.value,sequence=sequence.value))
            return dict(events=events)
        elif name=='wire_enable':
            if self.lib.cpu_cycles()!=0:raise ValueError('Capture must be enabled before advancing')
            if self.lib.cpu_wire_enable(1):raise ValueError('Capture already enabled or faulted')
            self.wire_capture_enabled=True
        elif name=='wire_drain':
            frames=[];address=ctypes.c_uint();value=ctypes.c_uint();cycle=ctypes.c_ulonglong();sequence=ctypes.c_ulonglong()
            while True:
                result=self.lib.cpu_wire_pop(ctypes.byref(address),ctypes.byref(value),ctypes.byref(cycle),ctypes.byref(sequence))
                if result<0:raise ValueError('Electrical capture overflow; restart required')
                if not result:break
                frames.append(dict(address=address.value,value=value.value,cycle=cycle.value,sequence=sequence.value))
            return dict(frames=frames)
        elif name in ('input_bit','input_read'):
            port=c.get('channel')
            ports,bits=(17,18) if self.kind=='ags' else (512,26 if self.kind=='lvdc' else 15)
            if type(port)!=int or not 0<=port<ports:raise ValueError('Input channel outside computer range')
            if name=='input_bit':
                bit,level=c.get('bit'),c.get('level')
                if type(bit)!=int or not 0<=bit<bits or type(level)!=int or level not in (0,1) or self.lib.cpu_input_bit(port,bit,level):raise ValueError('Invalid contact')
                self.revision+=1
            value=self.lib.cpu_input_read(port)
            if value<0:raise ValueError('Invalid input channel')
            return dict(channel=port,value=value)
        elif name=='navigation_enable':
            if self.program!='Luminary210' or not hasattr(self.lib,'cpu_navigation_enable'):
                raise ValueError('Build the updated navigation engine first')
            if self.lib.cpu_navigation_enable(1):raise ValueError('Navigation enable failed')
            self.revision+=1
        elif name=='navigation_drain':
            if self.program!='Luminary210' or not hasattr(self.lib,'cpu_navigation_pop'):raise ValueError('Navigation capture unavailable')
            frames=[];word=ctypes.c_uint();cycle=ctypes.c_ulonglong()
            while True:
                result=self.lib.cpu_navigation_pop(ctypes.byref(word),ctypes.byref(cycle))
                if result<0:raise ValueError('Navigation capture overflow')
                if not result:break
                frames.append({'word':word.value,'cycle':cycle.value})
            return {'frames':frames}
        elif name=='deda_buffer':
            digits=c.get('digits')
            if self.kind!='ags' or not isinstance(digits,str) or not re.fullmatch('[0-7]{3}[01][0-9]{5}',digits):
                raise ValueError('AGS buffered DEDA entry requires address, sign and five digits')
            if self.lib.cpu_deda(digits.encode()):raise ValueError('DEDA buffer rejected')
            self.revision+=1
        elif name=='fingerprint':
            # Replay reconstructs private engine globals; this verifies observable
            # state, all addressable memory, and the fractional clock target.
            sizes={'agc':(8,256),'ags':(1,4096),'lvdc':(384,256)}
            banks,words=sizes[self.kind]
            memory=[[self.lib.cpu_memory(b,a) for a in range(words)] for b in range(banks)]
            payload=[self.status(),memory,str(self.target),{k:str(v) for k,v in self.cdu_ready.items()}]
            return {'sha256':hashlib.sha256(json.dumps(payload,sort_keys=True,separators=(',',':')).encode()).hexdigest()}
        elif name=='radar_sample':
            if self.program!='Luminary210':raise ValueError('Radar samples require the LM program')
            if not hasattr(self.lib,'cpu_radar'):raise ValueError('Rebuild original engines to enable radar input')
            select=c.get('selection');word=c.get('word');good=c.get('good',True);high=c.get('high_scale',False)
            if type(select)!=int or select not in (1,2,4,5,6,7) or type(word)!=int or not 0<=word<=0o77777 or type(good)!=bool or type(high)!=bool:
                raise ValueError('Radar requires selection 1/2/4/5/6/7, a 15-bit raw word, and boolean status flags')
            if self.lib.cpu_radar(select,word,int(good),int(high)):raise ValueError('Radar sample rejected')
            self.revision+=1
        elif name=='radar_resolver':
            axis=c.get('axis');counts=c.get('counts')
            if self.program!='Luminary210' or axis not in ('shaft','trunnion') or type(counts)!=int or not -128<=counts<=128:
                raise ValueError('LM resolver requires shaft/trunnion and -128 to 128 pulses')
            if not hasattr(self.lib,'cpu_radar_resolver'):raise ValueError('Rebuild engines for radar resolver input')
            if self.lib.cpu_radar_resolver(0o36 if axis=='shaft' else 0o35,counts):
                raise ValueError('Radar resolver input rejected')
            self.revision+=1
        elif name=='optics':
            axis=c.get('axis');counts=c.get('counts')
            if self.program!='Artemis072' or axis not in ('shaft','trunnion') or type(counts)!=int or not -8<=counts<=8:
                raise ValueError('CM optics require shaft/trunnion and -8 to 8 pulses per input')
            counter=0o36 if axis=='shaft' else 0o35
            for _ in range(abs(counts)):
                if self.lib.cpu_pulse(counter,1 if counts>=0 else 3):raise ValueError('Optical pulse rejected')
            self.revision+=1
        elif name=='sensor':
            if self.kind!='agc':raise ValueError('PIPA and CDU pulses require an AGC program')
            sensor=c.get('sensor');axis=c.get('axis');counts=c.get('counts')
            if sensor not in ('pipa','cdu') or axis not in ('x','y','z') or type(counts)!=int or not -1000<=counts<=1000:
                raise ValueError('Choose PIPA or CDU, axis x/y/z, and -1000 to 1000 pulses')
            rate=c.get('rate','slow')
            if rate not in ('slow','fast') or sensor!='cdu' and rate!='slow':raise ValueError('Fast pulse rate is available only for IMU CDU sensors')
            counter=(0o37 if sensor=='pipa' else 0o32)+'xyz'.index(axis)
            if sensor=='cdu' and counts:
                current=json.loads(self.lib.cpu_status())['cycles']
                if current<self.cdu_ready[axis]:raise ValueError('Advance time before sending another CDU batch on this axis')
                # Keep at most one host batch per axis pending. The upstream FIFO
                # silently drops excessive direction changes; conservative drain
                # time at the selected hardware rate avoids overflowing that FIFO.
                self.cdu_ready[axis]=current+(Fraction(abs(counts),6400 if rate=='fast' else 400)+Fraction(1,100))*self.hz
            self.revision+=1
            pulse=(0 if counts>=0 else 2)+(1 if sensor=='cdu' else 0)+(0o20 if rate=='fast' else 0)
            for _ in range(abs(counts)):
                if self.lib.cpu_pulse(counter,pulse):raise ValueError('Sensor pulse rejected')
        elif name=='step':self.advance(c.get('seconds',1))
        elif name=='synchronize':self.advance(c.get('seconds',1),ceil_boundary=True)
        elif name=='ags_signal':
            signal=c.get('signal');value=c.get('value')
            if self.kind!='ags' or signal not in AGS_SIGNALS or type(value)!=int:
                raise ValueError('Choose an AGS hardware signal and integer value')
            if not (0<=value<=0o777777 if signal=='downlink' else -131072<=value<=131071):
                raise ValueError('Value is outside the 18-bit hardware signal range')
            result=self.lib.cpu_port_packet(AGS_SIGNALS[signal],value&0o777777)
            if result==-2:raise ValueError('AGS downlink register still contains an unread word')
            if result:raise ValueError('AGS hardware signal rejected')
            self.revision+=1
        elif name=='key':
            if self.kind!='agc':raise ValueError('DSKY keys require an AGC program')
            key=c.get('key')
            if key not in KEYS and key!='PRO':raise ValueError('Unknown DSKY key')
            if key=='PRO':
                # PRO is the active-low channel 032 bit 14 input, not a keycode.
                if self.lib.cpu_input_bit(0o32,13,0):raise ValueError('PRO input failed')
                self.advance(.2)
                self.lib.cpu_input_bit(0o32,13,1)
            else:
                self.lib.cpu_input(0o15,KEYS[key]);self.advance(.2)
                self.lib.cpu_input(0o15,0)
            self.advance(.1)
        elif name=='deda':
            if self.kind!='ags':raise ValueError('DEDA requires AGS FP8')
            address=c.get('address','');value=c.get('value')
            if not isinstance(address,str) or not re.fullmatch('[0-7]{3}',address):raise ValueError('DEDA address requires three octal digits')
            digits=address
            if value is not None:
                if not isinstance(value,str) or not re.fullmatch('[+-][0-9]{5}',value):raise ValueError('DEDA data requires a sign and five decimal digits; FP8 applies address-dependent scaling')
                digits+=('0' if value[0]=='+' else '1')+value[1:]
            # CLR pulse, followed by the complete buffered shift-register input.
            self.lib.cpu_input(5,0o757777);self.advance(1.1)
            self.lib.cpu_input(5,0o777777);self.advance(1.1)
            if self.lib.cpu_deda(digits.encode()):raise ValueError('DEDA input rejected')
            self.advance(1.1)
        elif name=='memory':
            bank=c.get('bank',0);address=c.get('address',0)
            if type(bank)!=int or type(address)!=int or not 0<=bank<384 or not 0<=address<4096:raise ValueError('Invalid memory address')
            value=self.lib.cpu_memory(bank,address)
            if value<0:raise ValueError('Address is outside loaded memory')
            return {'bank':bank,'address':address,'value':value,'octal':format(value,'o')}
        elif name=='input':
            channel=c.get('channel');value=c.get('value')
            if type(channel)!=int or type(value)!=int or not 0<=channel<512 or not 0<=value<=0o377777777:raise ValueError('Invalid channel or word')
            if self.lib.cpu_input(channel,value):raise ValueError('Channel or word outside computer range')
            self.revision+=1
        else:raise ValueError('Unknown original-computer command')
        return self.status()

def worker(connection,program):
    # Native libraries write diagnostic text to stdout; retain it without polluting IPC.
    logs=ROOT/'logs';logs.mkdir(exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w', prefix=f'{program}-{os.getpid()}-', suffix='.log', dir=logs, delete=False) as log:
        os.dup2(log.fileno(),1);os.dup2(log.fileno(),2)
        try:
            computer=Computer(program)
            connection.send({'ok':computer.status()})
            while True:
                try:c=connection.recv()
                except EOFError:break
                if c.get('command')=='close':break
                revision=computer.revision
                try:connection.send({'ok':computer.command(c)})
                except (ValueError,TypeError,OverflowError) as exc:connection.send({'error':str(exc),'mutated':computer.revision!=revision})
        except Exception as exc:
            try:connection.send({'error':str(exc)})
            except (BrokenPipeError,EOFError,OSError):pass
        finally:connection.close()

class OriginalSession:
    def __init__(self,checkpoint_path=None):
        self.lock=threading.RLock();self.process=None;self.pipe=None;self.program=None
        self.journal=[];self.replayable=True
        self.checkpoint_path=Path(checkpoint_path) if checkpoint_path else ROOT.parent/'data/original-checkpoint.json'
        atexit.register(self.close)

    def close(self):
        with self.lock:
            if self.process:
                try:self.pipe.send({'command':'close'})
                except (BrokenPipeError,EOFError,OSError):pass
                self.process.join(timeout=1)
                if self.process.is_alive():self.process.terminate();self.process.join(timeout=1)
                # Termination is asynchronous, especially under host I/O load.
                # Allow bounded OS teardown on slower workspaces. Never close a
                # live process handle or claim it was stopped.
                if self.process.is_alive():self.process.kill();self.process.join(timeout=30)
                if self.process.is_alive():
                    raise ValueError(f'Computer worker {self.program} (pid {self.process.pid}) did not stop; shutdown is incomplete')
                self.pipe.close();self.process.close()
                self.process=self.pipe=None;self.program=None

    def receive(self):
        if not self.pipe.poll(10):
            self.close();raise ValueError('Computer worker timed out and was stopped')
        try:result=self.pipe.recv()
        except (EOFError,OSError) as exc:
            self.close();raise ValueError('Computer worker stopped unexpectedly') from exc
        if 'error' in result:
            if result.get('mutated'):self.replayable=False
            raise ValueError(result['error'])
        return result['ok']

    def command(self,c):
        if not isinstance(c,dict):raise ValueError('Command object required')
        with self.lock:
            if c.get('command')=='save_checkpoint':return self.save_checkpoint()
            if c.get('command')=='restore_checkpoint':return self.restore_checkpoint()
            if c.get('command')=='load':
                name=c.get('program')
                if name not in PROGRAMS:raise ValueError('Choose one of the four supplied programs')
                self.close()
                ctx=multiprocessing.get_context('spawn');self.pipe,child=ctx.Pipe()
                self.process=ctx.Process(target=worker,args=(child,name),daemon=True);self.process.start();child.close()
                try:result=self.receive()
                except Exception:self.close();raise
                self.program=name
                self.journal=[];self.replayable=True
                return result
            if not self.process:
                if c.get('command')=='state':return {'loaded':False,'programs':list(PROGRAMS)}
                raise ValueError('Load an original program first')
            try:self.pipe.send(c)
            except (BrokenPipeError,OSError) as exc:
                self.close();raise ValueError('Computer worker is unavailable') from exc
            result=self.receive()
            if c.get('command') in ('core_erase','core_restart','retained_reset','navigation_enable','navigation_drain','wire_enable','wire_drain','selector_enable','selector_drain','interrupt_enable','interrupt_source','resolver_enable','resolver_sample'):self.replayable=False
            if c.get('command') not in ('state','memory','fingerprint','input_read'):
                if len(self.journal)<20000:self.journal.append(json.loads(json.dumps(c)))
                else:self.replayable=False
            return result

    def identity(self):
        kind,image,_=PROGRAMS[self.program]
        paths=[library_path(kind)]
        base=ROOT/'programs'/image
        paths+=([base.with_suffix('.tsv')] if kind=='lvdc' else [base])
        return {str(p.relative_to(ROOT)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}

    def save_checkpoint(self):
        if not self.process:raise ValueError('Load an original program first')
        if not self.replayable:raise ValueError('This run cannot be replayed after an unsuccessful command or the 20,000-command limit. Restart or restore a saved run.')
        document={'version':1,'program':self.program,'identity':self.identity(),'journal':self.journal,
                  'fingerprint':self.command({'command':'fingerprint'})['sha256']}
        data=json.dumps(document,allow_nan=False).encode()
        if len(data)>4*1024*1024:raise ValueError('Checkpoint exceeds 4 MB limit')
        path=self.checkpoint_path;path.parent.mkdir(parents=True,exist_ok=True)
        temporary=path.with_suffix('.tmp');temporary.write_bytes(data);os.replace(temporary,path)
        result=self.command({'command':'state'});result['checkpoint']='Saved replay checkpoint';return result

    def restore_checkpoint(self):
        path=self.checkpoint_path
        if not path.is_file():raise ValueError('No saved original-computer checkpoint')
        if path.stat().st_size>4*1024*1024:raise ValueError('Checkpoint exceeds 4 MB limit')
        try:document=json.loads(path.read_text(encoding='utf-8'))
        except (ValueError,UnicodeError) as exc:raise ValueError('Invalid checkpoint file') from exc
        if not isinstance(document,dict) or document.get('version')!=1 or document.get('program') not in PROGRAMS:
            raise ValueError('Unsupported checkpoint format or program')
        journal=document.get('journal')
        if not isinstance(journal,list) or len(journal)>20000 or any(not isinstance(c,dict) or c.get('command') not in ('step','synchronize','key','deda','deda_buffer','input','sensor','optics','radar_resolver','input_bit','rhc','ags_signal','radar_sample') for c in journal):
            raise ValueError('Invalid checkpoint command history')
        candidate=OriginalSession(path)
        try:
            candidate.command({'command':'load','program':document['program']})
            if candidate.identity()!=document.get('identity'):raise ValueError('Checkpoint engine or flight image differs from this installation')
            deadline=time.monotonic()+30
            for c in journal:
                if time.monotonic()>deadline:raise ValueError('Replay exceeded 30 seconds; current computer retained')
                candidate.command(c)
            if candidate.command({'command':'fingerprint'})['sha256']!=document.get('fingerprint'):
                raise ValueError('Checkpoint replay did not reproduce the saved state; current computer retained')
            result=candidate.command({'command':'state'})
            self.close()
            self.process,self.pipe,self.program=candidate.process,candidate.pipe,candidate.program
            self.journal=candidate.journal;self.replayable=True
            candidate.process=candidate.pipe=None;candidate.program=None
            result['checkpoint']='Restored and verified replay checkpoint'
            return result
        finally:
            candidate.close();atexit.unregister(candidate.close)
