"""AS-512 source-labelled telemetry. GPL-2.0-or-later.

TELD is documentation in the supplied flight listing. Keep multiple scales and
aliases visible; selecting a flight-phase-dependent scale requires more context.
"""
from functools import lru_cache
from pathlib import Path
import re
import csv
import io

SOURCE=Path(__file__).parent/'programs/AS512/GFP_DATA_PACK.lvdc'

@lru_cache(maxsize=1)
def definitions():
    result={}; current=None
    for number,line in enumerate(SOURCE.read_text().splitlines(),1):
        match=re.match(r'\s*TELD\s+(\S+),([0-7]+),([0-7]+)\s+[0-7]+\s+[0-7]+\s+(.*)',line)
        if match:
            name,mode,channel,tail=match.groups(); fields=tail.split()
            scales=[]
            if fields and re.fullmatch(r'-?\d+(?:/-?\d+)?',fields[0]):
                scales=[int(x) for x in fields.pop(0).split('/')]
            elif fields and fields[0]=='OCT':fields.pop(0)
            key=(int(mode,8)<<9)|int(channel,8)
            current={'name':name,'scales':scales,'units':' '.join(fields),'description':'','source_line':number}
            result.setdefault(key,[]).append(current)
        elif current and line.startswith('*          ') and line[11:].strip():
            current['description']+=' '+line[11:].strip()
        else:current=None
    return result

def signed_word(word):
    word &= 0o377777777
    # LVDC uses 26-bit two's complement (upstream runOneInstruction.c,
    # convertDataWordToNative and TMI). AGC one's complement does not apply.
    return word-(1<<26) if word & (1<<25) else word

def decode(samples):
    rows=[]
    for key,word,cycle,count in samples:
        # Sector dumps reuse these addresses; they are not named scalar values.
        if key==0o4470 or (0o4474<=key<=0o4570 and key&3==0):continue
        for entry in definitions().get(key,[]):
            rows.append({**entry,'description':entry['description'].strip(),
                'channel':format(key,'04o'),'raw':format(word & 0o377777777,'09o'),
                'seconds':cycle*168/2048000,'samples':count,
                'values':[{'scale':b,'value':signed_word(word)*2.0**(b-25)} for b in entry['scales']]})
    return rows

def to_csv(rows):
    output=io.StringIO(newline='');writer=csv.writer(output)
    writer.writerow(['variable','description','mode_pio_octal','raw_octal','computer_seconds','writes','binary_scale','value','units','source_file','source_line'])
    for row in rows:
        for value in row['values'] or [{'scale':'','value':''}]:
            writer.writerow([row['name'],row['description'],row['channel'],row['raw'],row['seconds'],row['samples'],value['scale'],value['value'],row['units'],SOURCE.name,row['source_line']])
    return output.getvalue().encode('utf-8')
