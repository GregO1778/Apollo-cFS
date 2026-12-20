"""Bounded private native guidance-computer adapter: one process per engine-global state."""
import multiprocessing
from original_runtime import PROGRAMS

def _worker(pipe,program):
    from original_runtime import Computer
    try:
        computer=Computer(program);pipe.send(dict(ok=computer.status()))
        while True:
            operation,args,kwargs=pipe.recv()
            if operation=='close':break
            try:
                if operation in ('command','advance'):result=getattr(computer,operation)(*args,**kwargs)
                elif operation=='advance_to_clock':
                    from fractions import Fraction
                    import math
                    numerator,denominator=args
                    if type(numerator) is not int or type(denominator) is not int or denominator<=0:raise ValueError('Exact forward clock required')
                    target=Fraction(numerator,denominator)
                    if not computer.target<=target<=computer.target+10*computer.hz:raise ValueError('Clock catch-up must be forward and at most ten seconds')
                    last=None;count=0
                    while computer.target<target:
                        next_target=min(target,computer.target+computer.hz/50)
                        boundary=math.ceil(next_target)
                        while computer.lib.cpu_cycles()<boundary:
                            if computer.lib.cpu_step(min(1024000,boundary-computer.lib.cpu_cycles()))<0:raise ValueError('Original engine failed during clock catch-up')
                        computer.target=next_target
                        if computer.wire_capture_enabled:
                            frames=computer.command(dict(command='wire_drain'))['frames'];count+=len(frames)
                            if frames:last=frames[-1]
                    computer.revision+=1;result=dict(last_frame=last,output_frames=count)
                elif operation in ('cpu_pulse','cpu_radar','cpu_input','cpu_input_bit','cpu_radar_resolver','cpu_port_packet'):result=getattr(computer.lib,operation)(*args)
                else:raise ValueError('Unsupported private AGC operation')
                pipe.send(dict(ok=result,state=computer.status()))
            except Exception as error:pipe.send(dict(error=str(error)))
    except (EOFError,BrokenPipeError):pass
    except Exception as error:
        try:pipe.send(dict(error=str(error)))
        except (EOFError,BrokenPipeError):pass
    finally:pipe.close()

class IsolatedAgc:
    def __init__(self,program):
        if program not in ('Artemis072','Luminary210','FP8'):raise ValueError('CM/LM AGC or FP8 AGS required')
        self.program=program;self.hz=PROGRAMS[program][2];self.lib=self;self.wire_capture_enabled=False
        self.fault=None;self.state=None
        context=multiprocessing.get_context('spawn');self.pipe,child=context.Pipe()
        self.process=context.Process(target=_worker,args=(child,program),daemon=True)
        self.process.start();child.close()
        try:self.state=self._receive()['ok']
        except Exception:self.close();raise
    def _receive(self):
        if not self.pipe.poll(30):self.fault='Isolated AGC command timed out';raise TimeoutError(self.fault)
        result=self.pipe.recv()
        if 'error' in result:self.fault=result['error'];raise ValueError(self.fault)
        if 'state' in result:self.state=result['state']
        return result
    def _call(self,operation,*args,**kwargs):
        if self.fault:raise ValueError(self.fault)
        try:
            self.pipe.send((operation,args,kwargs));return self._receive()['ok']
        except Exception as error:self.fault=str(error);raise
    def advance(self,seconds,ceil_boundary=False):return self._call('advance',seconds,ceil_boundary=ceil_boundary)
    def advance_to_clock(self,target):return self._call('advance_to_clock',target.numerator,target.denominator)
    def command(self,command):
        result=self._call('command',command)
        if command.get('command')=='wire_enable':self.wire_capture_enabled=True
        return result
    def status(self):
        import copy
        if self.fault:raise ValueError(self.fault)
        return copy.deepcopy(self.state)
    def cpu_memory(self,bank,address):
        # Diagnostic only: the original transport exposes no memory writer.
        if type(bank) is not int or type(address) is not int or not 0<=bank<8 or not 0<=address<256:raise ValueError('AGC erasable bank/address required')
        if self.program=='FP8':raise ValueError('AGC erasable diagnostics require a CM or LM')
        return self.command(dict(command='memory',bank=bank,address=address))['value']
    def cpu_cycles(self):return self.state['cycles']
    def cpu_pulse(self,*args):return self._call('cpu_pulse',*args)
    def cpu_radar(self,*args):return self._call('cpu_radar',*args)
    def cpu_input(self,*args):return self._call('cpu_input',*args)
    def cpu_input_bit(self,*args):return self._call('cpu_input_bit',*args)
    def cpu_radar_resolver(self,*args):return self._call('cpu_radar_resolver',*args)
    def cpu_port_packet(self,*args):return self._call('cpu_port_packet',*args)
    def close(self):
        if not getattr(self,'process',None):return
        try:self.pipe.send(('close',(),{}))
        except (EOFError,BrokenPipeError,OSError):pass
        self.process.join(2)
        if self.process.is_alive():self.process.terminate();self.process.join(2)
        self.pipe.close();self.process=None
