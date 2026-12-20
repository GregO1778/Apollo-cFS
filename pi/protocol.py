"""Explicit wire protocol, independent of compiler padding and cFE headers.

AB CD | version:u8 | type:u8 | sequence:u32 BE | length:u16 BE | JSON UTF-8 | CRC16 BE
CRC-16/CCITT-FALSE covers version through payload, excluding sync and CRC.
Types: 1 command, 2 state. Maximum JSON payload: 8192 bytes.
"""
import binascii
import json
import struct

HEADER=struct.Struct('!2sBBIH')
MAX_PAYLOAD=8192

def encode(kind,sequence,value):
    payload=json.dumps(value,separators=(',',':'),allow_nan=False).encode('utf-8')
    if kind not in (1,2) or len(payload)>MAX_PAYLOAD:
        raise ValueError('Invalid packet type or payload length')
    packet=HEADER.pack(b'\xab\xcd',1,kind,sequence&0xffffffff,len(payload))+payload
    return packet+struct.pack('!H',binascii.crc_hqx(packet[2:],0xffff))

def decode(packet):
    if len(packet)<12: raise ValueError('Truncated packet')
    sync,version,kind,seq,length=HEADER.unpack(packet[:10])
    if sync!=b'\xab\xcd' or version!=1 or kind not in (1,2) or length>MAX_PAYLOAD or len(packet)!=12+length:
        raise ValueError('Invalid packet header or length')
    if binascii.crc_hqx(packet[2:-2],0xffff)!=struct.unpack('!H',packet[-2:])[0]:
        raise ValueError('CRC mismatch')
    value=json.loads(packet[10:-2],parse_constant=lambda _: (_ for _ in ()).throw(ValueError('Non-finite JSON')))
    if not isinstance(value,dict): raise ValueError('Object payload required')
    return kind,seq,value

class StreamDecoder:
    """Incremental serial stream parser; rejects corruption and resumes at next sync."""
    def __init__(self): self.buffer=bytearray(); self.errors=0
    def feed(self,data):
        self.buffer.extend(data); out=[]
        while True:
            start=self.buffer.find(b'\xab\xcd')
            if start<0:
                self.buffer[:]=self.buffer[-1:] if self.buffer.endswith(b'\xab') else b''
                break
            del self.buffer[:start]
            if len(self.buffer)<10: break
            _,v,k,_,n=HEADER.unpack(self.buffer[:10])
            if n>MAX_PAYLOAD or v!=1 or k not in (1,2):
                self.errors+=1;del self.buffer[0];continue
            if len(self.buffer)<n+12: break
            try: out.append(decode(bytes(self.buffer[:n+12])))
            except (ValueError,UnicodeError): self.errors+=1;del self.buffer[0];continue
            del self.buffer[:n+12]
        return out
