"""Dashboard adapter for the cFS OSAL UDP bridge (same machine only)."""
import binascii
import socket
import struct
import time
from protocol import decode, HEADER

class CfsFlight:
    def __init__(self, command_port=8060, telemetry_port=5012):
        self.socket=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.socket.bind(('127.0.0.1',telemetry_port));self.socket.settimeout(5)
        self.destination=('127.0.0.1',command_port)
        self.sequence=int(time.time()*1000)&0xffffffff;self.state=None;self.last_time=0;self.last_sequence=None
        try:self.receive()
        except Exception:self.socket.close();raise
        self.socket.setblocking(False)

    def receive(self):
        data,source=self.socket.recvfrom(9000)
        if source!=self.destination:raise ValueError('Telemetry source does not match cFS bridge')
        kind,seq,s=decode(data)
        if kind!=2:raise ValueError('Expected state telemetry')
        if self.last_sequence is not None and not 0<((seq-self.last_sequence)&0xffffffff)<0x80000000:return
        self.state=s;self.last_sequence=seq;self.last_time=time.monotonic()

    def snapshot(self):
        for _ in range(32):
            try:self.receive()
            except BlockingIOError:break
        if self.state is None:raise RuntimeError('No telemetry from cFS')
        result=dict(self.state)
        result['link_stale']=time.monotonic()-self.last_time>2
        return result

    def command(self,name,a=0,b=0,text='-'):
        if name not in {'descent','demo_step','mission','demo_fault','start','pause','reset','program','target','radar','imu','jet','tmr','handoff','abort','key','deda','save','restore','landmark'}:
            raise ValueError('Unknown cFS command')
        payload=f'{name} {a:.12g} {b:.12g} {text}'.encode('ascii')
        if any(ch.isspace() for ch in text) or len(payload)>95:raise ValueError('Invalid command text')
        self.sequence=(self.sequence+1)&0xffffffff
        packet=HEADER.pack(b'\xab\xcd',1,3,self.sequence,len(payload))+payload
        packet+=struct.pack('!H',binascii.crc_hqx(packet[2:],0xffff))
        self.socket.sendto(packet,self.destination)

    def key(self,key):self.command('key',text=key)
    def deda(self,address,value):
        if len(address)!=3 or any(x not in '01234567' for x in address) or len(value)!=6 or value[0] not in '+-' or any(x not in '01234567' for x in value[1:]):
            raise ValueError('Invalid DEDA octal address or fraction')
        self.command('deda',int(address,8),text=value)
    def checkpoint(self,path):self.command('save')
    def restore(self,path):self.command('restore')
    def close(self):self.socket.close()
