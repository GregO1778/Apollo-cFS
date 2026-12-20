"""Local Linux cFS original-engine command/telemetry client. GPL-2.0-or-later."""
import argparse
import json
import socket
import struct
TARGETS=['LM','CM','AGS','LVDC']
ACTIONS={'pause':0,'resume':1,'input':2,'pulse':3,'ags_packet':4,'radar':5,'step':6,'pipa_batch':7,'navigation_enable':8,'navigation_pop':9,'deda_buffer':10,'optics_batch':11,'wire_enable':12,'wire_pop':13,'input_bit':14,'input_read':15,'deda_read':16,'deda_enter':17,'selector_enable':19,'selector_pop':20,'radar_resolver':21,'memory_read':22,'interrupt_source':23,'interrupt_enable':24,'resolver_enable':25,'resolver_sample':26,'cdu_batch':27,'wire_batch':28,'retained_reset':29,'core_erase':30,'core_restart':31}

def encode_radar(selection,word,good=True,high_scale=False):
    if type(selection)!=int or selection not in (1,2,4,5,6,7) or type(word)!=int or not 0<=word<=32767 or type(good)!=bool or type(high_scale)!=bool:
        raise ValueError('Invalid radar sample')
    return encode('LM','radar',selection|(int(good)<<3)|(int(high_scale)<<4),word)

def encode(target,action,address=0,value=0):
    if target not in TARGETS or action not in ACTIONS:raise ValueError('Unknown target or action')
    return struct.pack('!4sBBHii',b'APO2',TARGETS.index(target),ACTIONS[action],0,address,value)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('computer',choices=TARGETS);p.add_argument('action',choices=[*ACTIONS,'watch'])
    p.add_argument('address',nargs='?',default='0',help='Octal channel, counter or AGS packet type')
    p.add_argument('value',nargs='?',default='0',help='Octal raw word or pulse type')
    p.add_argument('--samples',type=int,default=10)
    args=p.parse_args()
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.settimeout(3)
        if args.action=='watch':
            sock.bind(('127.0.0.1',5013));count=0
            while count<args.samples:
                state=json.loads(sock.recv(8192))
                if state.get('computer')==args.computer:print(json.dumps(state));count+=1
        else:
            sock.sendto(encode(args.computer,args.action,int(args.address,8),int(args.value,8)),('127.0.0.1',8052))
            print(sock.recv(1024).decode())
            print('This acknowledges bus queuing only. Use watch to verify resulting state; commands are not retried.')

if __name__=='__main__':main()
