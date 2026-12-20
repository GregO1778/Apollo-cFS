"""AS-512 ladder-command interface, upstream of the analog flight controller.

MINOR_LOOP ML719/729/739 converts negative commands using O000001
(runtime 256). GFP_DATA_PACK P.CPL defines 180/.06 ladder bits per pi rad.
These are attitude-error commands, NOT engine gimbal positions.
"""
import math

PORTS={0o152:'roll',0o146:'pitch',0o156:'yaw'}
CLAMP_PORT=0o172
CONTROL_PORTS=set(PORTS)|{CLAMP_PORT}


def decode(word):
    if type(word) is not int or not 0<=word<=0x1ff:
        raise ValueError('Nine-bit LVDA ladder command required')
    count=word&0xff
    if word&0x100:count=-count
    return math.radians(.06*count)


class AttitudeCommands:
    def __init__(self):
        self.sequence=0;self.cycle=-1;self.fault=None
        self.clamped=False;self.clamp_cycle=None;self.clamp_count=0
        self.channels={axis:dict(received=False,word=None,radians=None,cycle=None,writes=0)
                       for axis in PORTS.values()}

    def consume(self,frame):
        """Receive the entire ordered wire stream; reject missing frames."""
        if self.fault:raise ValueError('Ladder interface fault latched: '+self.fault)
        try:
            if not isinstance(frame,dict) or any(type(frame.get(k)) is not int for k in ('sequence','cycle','address','value')):
                raise ValueError('Integer output frame fields required')
            if frame['sequence']!=self.sequence+1 or frame['cycle']<max(0,self.cycle):
                raise ValueError('Missing or reversed LVDC output frame')
            if not 0<=frame['address']<=0o777 or not 0<=frame['value']<(1<<26):
                raise ValueError('LVDC output exceeds physical word/port width')
            port=frame['address']&0o177 # PIO source-selection bits do not change the LVDA destination.
            axis=PORTS.get(port)
            angle=decode(frame['value']) if axis else None
            if axis and self.clamped:
                raise ValueError('Ladder write after PIO172 clamp: physical release behavior is not implemented')
        except ValueError as error:
            self.fault=str(error);raise
        if port==CLAMP_PORT:
            # AS-512 EVENTS_PROCESSOR L.E50 explicitly clamps all ladders to
            # zero before its one-instruction halt. The accumulator is not a
            # ladder angle. We model the three controlled axes; no guessed
            # release/reset circuit or analog transient is introduced.
            self.clamped=True;self.clamp_cycle=frame['cycle'];self.clamp_count+=1
            for channel in self.channels.values():
                channel.update(received=True,word=0,radians=0.,cycle=frame['cycle'])
        elif axis:
            self.channels[axis]=dict(received=True,word=frame['value'],radians=angle,
                                     cycle=frame['cycle'],writes=self.channels[axis]['writes']+1)
        self.sequence=frame['sequence'];self.cycle=frame['cycle']
        return 'clamp' if port==CLAMP_PORT else axis

    def snapshot(self):
        return dict(sequence=self.sequence,cycle=self.cycle,fault=self.fault,
                    clamped=self.clamped,clamp_cycle=self.clamp_cycle,clamp_count=self.clamp_count,
                    channels={k:dict(v) for k,v in self.channels.items()},
                    scope='Digital attitude-error command interface; analog FCC, actuators and vehicle feedback are separate',
                    flight_control_closed_loop_verified=False)
