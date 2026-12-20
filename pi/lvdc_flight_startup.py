"""Modern preflight driver for unchanged AS-512 normal-flight initialization.

The existing selector bench uses nonrepeatable flight simulation. Normal flight
also requires preflight GMT and M.LA00's azimuth calculation; bypassing it makes
original M.LA01 issue status 033 and halt at LA12. This driver uses original
M.LA00, then original E.GP0. It is not an RCA-110A electrical reconstruction.
"""
import hashlib
import math
from pathlib import Path
from original.lvdc_image import read_tsv, write_tsv
from saturn_sequence_acceptance import write_profile, FOLDER


def _cds(module,sector):
    return (((sector<<4)|(module<<1)|1)<<5)|0o16


def _hop(module,sector,syllable,address,data_module,data_sector):
    return ((module>>1)|((module&1)<<25)|(sector<<2)|(syllable<<6)
            |(address<<7)|(data_module<<17)|(data_sector<<20))


def write_flight_profile(path,preflight_gmt_seconds,preflight_roll_degrees=None):
    path=Path(path)
    if path.exists():raise ValueError('Use a new normal-flight profile path')
    if type(preflight_gmt_seconds) not in (int,float) or not math.isfinite(preflight_gmt_seconds):
        raise ValueError('Explicit finite preflight GMT required')
    # Source P.TLO and P.TDS1; bounded here also by the original preflight/GRR
    # agreement test. This profile starts GRR immediately after M.LA00.
    if not 10304.57<=preflight_gmt_seconds<=10304.57+13131.74:
        raise ValueError('Preflight GMT outside the archived launch window')
    roll_words=None
    if preflight_roll_degrees is not None:
        if type(preflight_roll_degrees) not in (int,float) or not math.isfinite(preflight_roll_degrees) or not -90<=preflight_roll_degrees<90:
            raise ValueError('Preflight roll must be finite and in the original first/fourth-quadrant range [-90,90)')
        from lvda_resolvers import ideal_count,pack
        counts=[ideal_count(preflight_roll_degrees,backup=mode) for mode in (False,True)]
        roll_words=[pack(count,count) for count in counts]
    base=write_profile(path)
    memory=read_tsv(path);archive=read_tsv(FOLDER/'LVDC-AS512.tsv')
    # All new instructions/data are in otherwise empty modern startup space.
    # CLA UTC; CDS 0/16; STO D.PGMT; CLA UTC; HOP M.LA00;
    # supply the returned azimuth as the ground D.FRAZ load; normal/Cape
    # FMDI via D.KBSG+D.KB15; HOP original flight executive E.GP0.
    words=[(0o200<<5)|0o17,_cds(0,0o16),(0o371<<5)|0o13,
           _cds(0,0),(0o200<<5)|0o17,(0o201<<5),
           _cds(0,0o16),(0o370<<5)|0o13,_cds(2,0o17),
           (0o216<<5)|0o17,(0o236<<5)|0o7,(0o24<<5)|0o13,
           _cds(0,0),(0o202<<5)]
    # PHASE_INITIALIZATION IN03 expects preflight fine/backup roll readings
    # in V.TP02/V.TP03 (0/16/2/376,377). Store those through new bootstrap
    # instructions, preserving archived words, instead of assuming zero roll.
    if roll_words is not None:
        symbols={row[0]:tuple(int(x,8) for x in row[1:]) for line in (FOLDER/'yaASM.sym').read_text().splitlines() if len(row:=line.split())==5}
        if symbols.get('V.TP02')!=(0,0o16,2,0o376) or symbols.get('V.TP03')!=(0,0o16,2,0o377):
            raise ValueError('Original preflight resolver destinations differ')
        words=[(0o203<<5)|0o17,_cds(0,0o16),(0o376<<5)|0o13,_cds(0,0),
               (0o204<<5)|0o17,_cds(0,0o16),(0o377<<5)|0o13,_cds(0,0)]+words
    additions={}
    for module in (0,1):
        additions.update({(module,0,0,i):word for i,word in enumerate(words)})
        additions[module,0,2,0o200]=round(preflight_gmt_seconds*256)
        additions[module,0,2,0o201]=_hop(0,0o11,0,0o12,2,0o17)
        additions[module,0,2,0o202]=_hop(0,0o10,0,0,2,0o17)
        if roll_words is not None:
            additions[module,0,2,0o203]=roll_words[0]
            additions[module,0,2,0o204]=roll_words[1]
    for module,sector,syllable,address in additions:
        if any((module,sector,s,address) in archive for s in range(3)):
            raise ValueError('Normal-flight bootstrap overlaps archive')
    # IN006 copies the ground-loaded D.FRAZ over D.VFAZ. M.LA00's
    # preflight return supplies that load; leaving the archived test datum
    # there silently replaces the correctly computed mission azimuth.
    symbols={row[0]:tuple(int(x,8) for x in row[1:]) for line in (FOLDER/'yaASM.sym').read_text().splitlines() if len(row:=line.split())==5}
    if symbols.get('D.FRAZ')!=(0,0o16,2,0o370):
        raise ValueError('Original ground azimuth destination differs')
    # Fail closed on different original entry points/constants.
    if memory.get((0,0o11,0,0o12))!=0o17773 or memory.get((2,0o17,2,0o216))!=(1<<25):
        raise ValueError('Original preflight entry/constants differ')
    memory.update(additions)
    write_tsv(path,memory)
    check=read_tsv(path)
    if any(check.get(k)!=v for k,v in archive.items()):raise ValueError('Archive preservation failed')
    result=dict(archived_words=len(archive),preserved_archived_words=len(archive),
                image_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                preflight_gmt_seconds=preflight_gmt_seconds,
                encoded_preflight_gmt_seconds=additions[0,0,2,0o200]/256,
                mode='normal flight via original M.LA00 preflight and E.GP0',
                simulated_grr_at_startup=True,rca110a_electrical_interface_verified=False,
                ground_firing_azimuth_source='Original M.LA00 preflight return loaded into D.FRAZ before IN006',
                flight_qualified=False,added_zeroed_telemetry_words=base['added_zeroed_telemetry_words'])

    if roll_words is not None:
        result['preflight_roll']=dict(angle_degrees=preflight_roll_degrees,fine_word=roll_words[0],backup_word=roll_words[1],
            source='PHASE_INITIALIZATION IN03; ideal quantization of configured initial mount',physical_conversion_verified=False)
    return result
