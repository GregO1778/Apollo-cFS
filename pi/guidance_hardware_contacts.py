"""Conservative ATCA contact availability for the retained recovery envelope."""
def healthy(config):
 try:
  if config.get('mode_fault','none')!='none':return False
  faults=config.get('output_faults',{})
  if not isinstance(faults,dict) or set(faults)-{'stuck_on','stuck_off'}:return False
  return all(isinstance(mask,list) and len(mask)==2 and all(type(word) is int and word==0 for word in mask) for mask in faults.values())
 except (AttributeError,TypeError):return False
