"""Physical crew contacts during an explicitly isolated attached-LM outage.

Guidance output relays are isolated and propulsion is independently inhibited.
CES/EDS and supply transfer remain separate powered hardware. No CPU input,
register, time or memory is changed by this physical-side contract.
"""
def contacts(value):
 if not isinstance(value,dict) or set(value)!={'channel30','channel32','input31'} or any(type(v) is not int or not 0<=v<=0o77777 for v in value.values()):raise ValueError('Fresh complete physical crew contacts required for attached outage')
 return dict(value)
