"""Trusted, same-build lunar bench state. No dynamic imports from saved data."""
import random,math
from fractions import Fraction
from collections import deque
from navigation_link import NavigationLink
from cdu_zero_link import CduZeroLink
from reference_frames import AttitudeCduLink,AccelerometerCalibration
from lunar_environment import LunarEnvironment,PulseMeter
from radar_electronics import RadarElectronics
from flight_radar import FlightRadar
from rigid_body import RigidBody
from antenna_acquisition import AntennaAcquisition
from gravity_field import GravityField
from reference_surface import ReferenceSurface
from staging import AttachedStage,ReleasedStage

TYPES={c.__name__:c for c in (NavigationLink,CduZeroLink,AttitudeCduLink,AccelerometerCalibration,
    LunarEnvironment,PulseMeter,RadarElectronics,FlightRadar,RigidBody,AntennaAcquisition,GravityField,AttachedStage,ReleasedStage,ReferenceSurface)}
KEYS=('vehicle','vehicle_started_at','link','zero','attitude')


def encode(obj):
    seen={}
    retained=[]
    def walk(x):
        if x is None or type(x) in (bool,int,str):return x
        if type(x) is float and math.isfinite(x):return ['float',x.hex()]
        if type(x) is Fraction:return ['fraction',x.numerator,x.denominator]
        if id(x) in seen:return ['ref',seen[id(x)]]
        retained.append(x)
        index=len(seen)
        seen[id(x)]=index
        if type(x) is random.Random:return ['rng',index,walk(x.getstate())]
        if type(x) is dict:return ['dict',index,[[walk(k),walk(v)] for k,v in x.items()]]
        if type(x) in (list,tuple,deque):
            return [type(x).__name__,index,[walk(v) for v in x],getattr(x,'maxlen',None)]
        if type(x) not in TYPES.values():raise ValueError('Unsupported type '+str(type(x)))
        return [type(x).__name__,index,walk(vars(x))]
    return walk(obj)


def decode(data):
    refs={}
    def read(x):
        if x is None or type(x) in (bool,int,str):return x
        tag,i=x[:2]
        if tag=='float':return float.fromhex(i)
        if tag=='fraction':return Fraction(i,x[2])
        if tag=='ref':return refs[i]
        if i in refs:raise ValueError('Duplicate state object')
        if tag=='dict':
            refs[i]=out={}
            for k,v in x[2]:
                key=read(k)
                out[key]=read(v)
        elif tag in ('list','tuple','deque'):
            items=[read(v) for v in x[2]]
            out=deque(items,maxlen=x[3]) if tag=='deque' else tuple(items) if tag=='tuple' else items
        elif tag=='rng':
            out=random.Random(0)
            out.setstate(read(x[2]))
        elif tag in TYPES:
            refs[i]=out=object.__new__(TYPES[tag])
            out.__dict__=read(x[2])
        else:raise ValueError('Unknown state type')
        refs[i]=out
        return out
    result=read(data)
    if encode(result)!=data:raise ValueError('Noncanonical state')
    return result


