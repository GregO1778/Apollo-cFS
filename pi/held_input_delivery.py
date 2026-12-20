"""Suppress repeated writes only to explicitly held external sample registers."""
class HeldInputs:
    def __init__(self,enabled=False):
        if type(enabled) is not bool:raise ValueError('Boolean input suppression required')
        self.enabled=enabled;self.previous={};self.writes=0;self.skipped=0
    def deliver(self,values,input_word,resolver_sample):
        for item in values:
            kind='bank' if 'bank' in item else 'port';address=item[kind];value=item['value'];key=(kind,address)
            if self.enabled and key in self.previous and self.previous[key]==value:
                self.skipped+=1;continue
            if kind=='bank':
                if resolver_sample is None:raise ValueError('Resolver sample transport required')
                resolver_sample(address,value)
            else:input_word(address,value)
            # A failed or unacknowledged write never advances this cache.
            self.previous[key]=value;self.writes+=1
