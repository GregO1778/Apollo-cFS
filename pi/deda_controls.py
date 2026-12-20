"""Buffered FP8 DEDA requests using the original serial input interface."""
import re

def request(operation,address=None,value=None):
    if operation not in ('read','enter','clear','hold'):
        raise ValueError('Choose DEDA read, enter, clear or hold')
    if operation in ('clear','hold'):
        if address is not None or value is not None:
            raise ValueError('Clear and Hold do not take an address or value')
        return None
    if not isinstance(address,str) or not re.fullmatch('[0-7]{3}',address):
        raise ValueError('DEDA address requires three octal digits')
    if operation=='read':
        if value is not None:raise ValueError('Read out does not take a value')
        return 'deda_read',int(address,8),0
    if not isinstance(value,str) or not re.fullmatch('[+-][0-9]{5}',value):
        raise ValueError('DEDA value requires a sign and five digits')
    return 'deda_enter',int(address,8),int(value[1:])+(100000 if value[0]=='-' else 0)

def display(state):
    digits=state.get('deda_digits',[])
    if not state.get('deda_updates') or len(digits)!=9:
        return dict(address='   ',value='      ',available=False)
    numeral=lambda x:str(x) if type(x)==int and 0<=x<=9 else ' '
    return dict(address=''.join(map(numeral,digits[:3])),
                value=('+' if digits[3]==0 else '-' if digits[3]==1 else ' ')+''.join(map(numeral,digits[4:])),available=True)
