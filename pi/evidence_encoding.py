"""Finite, lossless model values at the persisted JSON boundary.

Tuples become JSON arrays and integer mapping keys become strings. Reject
key collisions and nonfinite numbers; do not round or discard any value.
"""
import math

def value(item):
    if isinstance(item,dict):
        result={}
        for key,entry in item.items():
            if type(key) not in (str,int):raise ValueError('String or integer evidence key required')
            name=str(key)
            if name in result:raise ValueError('Evidence keys collide after JSON encoding')
            result[name]=value(entry)
        return result
    if isinstance(item,(list,tuple)):return [value(entry) for entry in item]
    if type(item) is float:
        if not math.isfinite(item):raise ValueError('Finite evidence number required')
        return item
    if item is None or type(item) in (str,int,bool):return item
    raise ValueError('Unsupported evidence value')
