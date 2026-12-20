"""Exact cycle-to-barrier checks and empirical TIME2 sampling lag."""
from collections import Counter

class PacketClock:
    def __init__(self):
        self.last = None
        self.lags = []
        self.gaps = Counter()
        self.slack = []

    def observe(self,barrier,cycle,words):
        if type(barrier)!=int or type(cycle)!=int or cycle<=0 or len(words)!=200:
            raise ValueError('Expected one complete normal list')
        high,low=words[100:102]
        if not (0<=high<16384 and 0<=low<16384):
            raise ValueError('Expected nonnegative TIME2 and TIME1')
        cs=high*16384+low
        slack=barrier*20480-cycle*12
        lag=cycle*12-cs*10240
        if not 0<=slack<20480 or lag<0:
            raise ValueError('List clock outside 20 ms barrier or future TIME2')
        if self.last is not None:
            b,c,t=self.last
            if barrier<=b or cycle<=c or cs<=t:
                raise ValueError('Nonmonotonic list time')
            self.gaps[cs-t]+=1
        self.last=(barrier,cycle,cs)
        self.lags.append(lag)
        self.slack.append(slack)

    def report(self):
        return dict(lists=len(self.lags),ticks_per_second=1024000,
                    end_minus_time2_ticks=[min(self.lags),max(self.lags)],
                    barrier_minus_end_ticks=[min(self.slack),max(self.slack)],
                    intervals_cs=dict(self.gaps),absolute_epoch_verified=False)
