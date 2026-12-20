"""Hardware-key schedules for original Luminary P27 loads; no memory writes."""

KEYS={'VERB':17,'RSET':18,'KEY REL':25,'+':26,'-':27,'ENTER':28,'CLR':30,'NOUN':31,'0':16,**{str(i):i for i in range(1,10)}}

def block_keys(address, words, commit=True):
    if type(address) is not int or not 0o100 <= address < 0o4000:
        raise ValueError('P27 destination must be erasable memory outside CPU registers')
    if not isinstance(words,list) or not 1<=len(words)<=18:
        raise ValueError('P27 contiguous updates need 1 to 18 words')
    if any(type(w) is not int or not 0<=w<=0o77777 for w in words):
        raise ValueError('P27 words must be 15-bit integers')
    if address//0o400 != (address+len(words)-1)//0o400:
        raise ValueError('P27 update cannot cross an erasable bank')
    text='V71E'+format(len(words)+2,'o')+'E'+format(address,'05o')+'E'
    text+=''.join(format(w,'05o')+'E' for w in words)
    text+='V33E' if commit else 'V34E'
    return [{'V':'VERB','E':'ENTER'}.get(c,c) for c in text]


def physical_procedure(encoded,vehicle):
    if vehicle not in ('LM','CSM'):raise ValueError('Choose LM or CSM vector inside Luminary')
    if encoded['sphere'] not in ('moon','earth'):raise ValueError('Choose moon or earth sphere')
    if len(encoded['words'])!=14:raise ValueError('Fourteen encoded words required')
    identifier=2 if encoded['sphere']=='moon' else 1
    if vehicle=='LM':identifier=0o77777-identifier
    keys=['RSET','VERB','3','7','ENTER','0','0','ENTER']+block_keys(0o1501,[identifier]+encoded['words'])
    codes={'VERB':17,'ENTER':28,'RSET':18,'0':16,**{str(i):i for i in range(1,10)}}
    events=[]
    for i,key in enumerate(keys):
        for offset,value in ((0,codes[key]),(10,0)):
            events.append(dict(at=(100+i*15+offset)/50,computer='LM',action='input',address=0o15,value=value))
    end=(100+len(keys)*15+50)/50
    field='lm_state_vector' if vehicle=='LM' else 'csm_state_vector'
    checks=[dict(at=end,computer='LM',path=['state','pgns_initialization',field,i],equals=w)
            for i,w in enumerate(encoded['words'])]
    checks.extend(dict(at=end,computer='LM',path=['state','pgns_initialization',field],equals=0)
                  for field in ('update_request','reference_matrix_valid'))
    return dict(name=f'Physical-unit {vehicle} vector into Luminary P27; mission validity unestablished',
                duration=end,events=events,checks=checks)

