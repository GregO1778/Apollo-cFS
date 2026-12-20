"""Crew-interface handshake for original V47; never enter data without its prompt."""
def enter(session,read):
 attempts=[]
 for attempt in range(2):
  if attempt:
   for key in ('RSET','VERB','3','4','ENTER'):session.key(key)
  for key in ('KEY REL','VERB','4','7','ENTER'):session.key(key)
  observations=[]
  for _ in range(250):
   d=read();
   if not observations or observations[-1]['display']!=d:observations.append(dict(sequence=session.sequence,display=d))
   if d['verb']=='06' and d['noun']=='16':
    attempts.append(observations);return dict(passed=True,attempts=attempts,prompt=d,sequence=session.sequence)
   session.advance(.02)
  attempts.append(observations)
 raise ValueError('Original V47 prompt unavailable: '+str(attempts))

def readback(session,read,registers):
 for _ in range(250):
  d=read()
  if d['verb']=='06' and d['noun']=='16' and d['registers']==registers:return d
  session.advance(.02)
 raise ValueError('Original V47 clock entry not verified: '+str(d))
