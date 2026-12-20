"""Python host for the same C algorithms built into the cFS applications."""
import ctypes as C
import hashlib
import json
import os
from pathlib import Path
import struct
import zlib

ROOT = Path(__file__).resolve().parent

def load_library():
    path = ROOT/'bin'/('apollo.dll' if os.name == 'nt' else 'libapollo.so')
    if not path.exists():
        from build import build
        build()
    lib = C.CDLL(str(path))
    signatures = {
        'apollo_size': ([], C.c_size_t), 'apollo_init': ([C.c_void_p], None),
        'apollo_tick': ([C.c_void_p], None), 'apollo_json': ([C.c_void_p], C.c_char_p),
        'apollo_valid': ([C.c_void_p], C.c_int),
        'apollo_command': ([C.c_void_p, C.c_char_p, C.c_double, C.c_double], C.c_int),
        'apollo_key': ([C.c_void_p, C.c_char_p], C.c_int),
        'apollo_deda': ([C.c_void_p, C.c_char_p, C.c_char_p], C.c_int),
        'agc_decode': ([C.c_uint16], C.c_int), 'agc_encode': ([C.c_int, C.POINTER(C.c_uint16)], C.c_int),
        'agc_add': ([C.c_uint16, C.c_uint16], C.c_uint16),
        'lvdc_vote': ([C.c_uint32,C.c_uint32,C.c_uint32,C.POINTER(C.c_uint16)], C.c_uint32),
        'ags_encode': ([C.c_double], C.c_uint32), 'ags_decode': ([C.c_uint32], C.c_double),
        'ags_parse': ([C.c_char_p,C.c_char_p,C.POINTER(C.c_uint16),C.POINTER(C.c_double)], C.c_int),
        'apollo_crc': ([C.c_char_p,C.c_size_t],C.c_uint16),
        'dsky_format': ([C.c_double,C.c_void_p],C.c_int),
        'apollo_pulses': ([C.c_void_p,C.c_uint32,C.POINTER(C.c_int),C.c_double], C.c_int),
    }
    for name,(args,ret) in signatures.items():
        fn=getattr(lib,name); fn.argtypes=args; fn.restype=ret
    return lib

LIB = load_library()

class Flight:
    def __init__(self):
        self.memory = C.create_string_buffer(LIB.apollo_size())
        LIB.apollo_init(self.memory)

    def snapshot(self):
        return json.loads(LIB.apollo_json(self.memory))

    def tick(self, count=1):
        for _ in range(count):
            LIB.apollo_tick(self.memory)

    def command(self, name, a=0, b=0):
        if not LIB.apollo_command(self.memory,name.encode('ascii'),a,b):
            raise ValueError('Command rejected: invalid value or unavailable in the current flight phase.')

    def key(self, key):
        if not LIB.apollo_key(self.memory,key.encode('ascii')):
            raise ValueError('DSKY operator error. Use CLR, then V37 ENTER 63 ENTER or V16 N68 ENTER.')

    def deda(self, address, value):
        if not LIB.apollo_deda(self.memory,address.encode('ascii'),value.encode('ascii')):
            raise ValueError('DEDA requires a three-digit octal address and a sign plus five octal digits.')

    def checkpoint(self, path):
        # ABI fingerprint prevents loading state into a different core build.
        fingerprint=hashlib.sha256((ROOT/'core/apollo.h').read_bytes()+(ROOT/'core/apollo.c').read_bytes()+(ROOT/'core/mission_state.h').read_bytes()+(ROOT/'core/mission_dynamics.h').read_bytes()).digest()
        data=b'APOLLO01'+fingerprint+self.memory.raw
        packet=data+struct.pack('!I',zlib.crc32(data))
        temp=path.with_suffix('.tmp'); temp.write_bytes(packet); temp.replace(path)

    def restore(self, path):
        data=path.read_bytes()
        fingerprint=hashlib.sha256((ROOT/'core/apollo.h').read_bytes()+(ROOT/'core/apollo.c').read_bytes()+(ROOT/'core/mission_state.h').read_bytes()+(ROOT/'core/mission_dynamics.h').read_bytes()).digest()
        if len(data)!=44+len(self.memory) or data[:8]!=b'APOLLO01' or data[8:40]!=fingerprint or zlib.crc32(data[:-4])!=struct.unpack('!I',data[-4:])[0]:
            raise ValueError('Checkpoint is corrupt or belongs to a different core build.')
        candidate=C.create_string_buffer(data[40:-4],len(self.memory))
        if not LIB.apollo_valid(candidate):
            raise ValueError('Checkpoint contains invalid flight state.')
        C.memmove(self.memory,candidate,len(self.memory))
