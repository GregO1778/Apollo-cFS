"""Fast graph copy for plain physical-model state, with deepcopy fallback.

Preserves aliases and cycles. Only project-owned plain Python objects use the
fast path; custom copy/reduction hooks and slot-bearing types retain deepcopy.
"""
import copy,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parent
_ATOMIC={type(None),bool,int,float,str,bytes,complex}
_PLAIN={}
def _plain(cls):
 if cls not in _PLAIN:
  module=sys.modules.get(cls.__module__);path=getattr(module,'__file__',None)
  _PLAIN[cls]=bool(path and Path(path).resolve().parent==ROOT and not any('__slots__' in c.__dict__ or '__deepcopy__' in c.__dict__ or '__reduce__' in c.__dict__ or '__reduce_ex__' in c.__dict__ for c in cls.__mro__ if c is not object))
 return _PLAIN[cls]
def clone(value,memo):
 cls=type(value)
 if cls in _ATOMIC:return value
 identity=id(value)
 if identity in memo:return memo[identity]
 if cls is list:
  result=[];memo[identity]=result;result.extend(clone(x,memo) for x in value);return result
 if cls is dict:
  result={};memo[identity]=result
  for k,v in value.items():result[clone(k,memo)]=clone(v,memo)
  return result
 if hasattr(value,'__dict__') and _plain(cls):
  result=object.__new__(cls);memo[identity]=result;result.__dict__=clone(value.__dict__,memo);return result
 return copy.deepcopy(value,memo)
