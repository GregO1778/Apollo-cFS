"""PGNS 18-bit receiver delivery; unread words are dropped, never deferred."""
from collections import deque
from fractions import Fraction
import math

class NavigationLink:
    def __init__(self):
        self.pending=deque();self.last_cycle=-1
        self.transmitted=self.accepted=self.blocked=0
        self.last_delivery=None;self.fault=None

    def transmit(self, word, cycle):
        if self.fault:raise ValueError(self.fault)
        if type(word)!=int or not 0<=word<=0o777777 or type(cycle)!=int or cycle<0 or cycle<self.last_cycle:
            raise ValueError('Invalid or out-of-order AGC transmission')
        if len(self.pending)>=64:raise ValueError('Navigation delivery queue overflow')
        self.last_cycle=cycle
        # The pinned engine starts its 20 ms downlink interval at pair completion.
        self.pending.append((Fraction(cycle*12,1024000)+Fraction(1,50),word))
        self.transmitted+=1

    def deliver(self, now, receiver):
        if self.fault:raise ValueError(self.fault)
        if type(now) not in (int,float,Fraction) or (type(now) is float and not math.isfinite(now)):
            raise ValueError('Finite simulation delivery time required')
        now=Fraction(str(now)) if type(now) is float else Fraction(now)
        if now<0 or (self.last_delivery is not None and now<self.last_delivery):
            raise ValueError('Navigation delivery time must be nonnegative and monotonic')
        if not callable(receiver):raise ValueError('Navigation receiver must be callable')
        self.last_delivery=now
        events=[]
        while self.pending and self.pending[0][0]<=now:
            due,word=self.pending[0]
            try:
                result=receiver(word)
                if type(result) is not int or result not in (0,-2):
                    raise ValueError('AGS navigation receiver returned an invalid acknowledgement')
            except Exception as error:
                # The receiver may already have accepted the word before failing.
                # Retain it for diagnostics, but never retry an uncertain delivery.
                self.fault='Navigation delivery uncertain; restart the coupled session: '+str(error)
                raise ValueError(self.fault) from error
            self.pending.popleft()
            self.accepted+=result==0;self.blocked+=result==-2
            events.append({'due_seconds':float(due),'delivered_seconds':float(now),
                           'word':word,'accepted':result==0})
        return events

    def snapshot(self):
        state=dict(transmitted=self.transmitted,accepted=self.accepted,
                    blocked_while_unread=self.blocked,pending=len(self.pending))
        if self.fault:state['fault']=self.fault
        return state
