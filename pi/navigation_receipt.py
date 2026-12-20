"""Replay instruction-boundary FP8 receive/consume observations into evidence.

These records describe the observed completion BIT, not an invented full flag
word. Original execution and its receiver buffer are never changed.
"""
import copy

def append_receipt(history,state,source,*,after_cycle=0):
 receipt=state.get('navigation_receipt')
 if not receipt or not receipt['count']:return
 cycle=receipt['received_cycle']
 if cycle<=after_cycle:return
 if not any(r.get('receipt_cycle')==cycle and r.get('receipt_event')=='received' for r in history):
  history.append(dict(at=cycle/1024000,receipt_cycle=cycle,receipt_event='received',observation='FP8 instruction-boundary completion bit',receiver=dict(word_count=16,data_received_flag=0o400000,buffer=receipt['buffer'][:]),source=copy.deepcopy(source)))
 if receipt['consumed_cycle'] and not any(r.get('receipt_cycle')==cycle and r.get('receipt_event')=='consumed' for r in history):
  history.append(dict(at=receipt['consumed_cycle']/1024000,receipt_cycle=cycle,receipt_event='consumed',observation='FP8 instruction-boundary completion bit clear',receiver=dict(word_count=16,data_received_flag=0),source=copy.deepcopy(source)))
