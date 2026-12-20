"""Source-address inventory; recording a selector is never physical coverage.

The optional execution file limits the report to observed original commands.
Owners describe implemented consumers, not flight qualification or proof that an
optional component was configured in a particular flight.
"""
from saturn_downlink import ANTENNA_COMMANDS
from iu_restart_alert import COMMANDS as RESTART_ALERT
from saturn_fcc_power import COMMANDS as FCC_POWER
from sivb_passivation import COMMANDS as PASSIVATION
from sivb_point_level import COMMANDS as POINT_LEVEL
from sivb_repressurization import COMMANDS as REPRESS
from sivb_tank_vents import COMMANDS as TANK_VENTS
from sivb_services import COMMANDS as SERVICES
from cm_saturn_control import COMMANDS as CM_CONTROL
from sii_tank_feed import COMMANDS as TANK_FEED
from sii_control_routing import COMMANDS as SII_CONTROL
from saturn_eds_rates import COMMANDS as EDS_RATES
from saturn_spacecraft_indications import COMMANDS as INDICATIONS
from iu_cooling import COMMANDS as COOLING
from saturn_telemetry_calibration import COMMANDS as CALIBRATION
from sivb_hydraulics import COMMANDS as SIVB_HYDRAULICS
from sii_pogo import COMMANDS as POGO
from sivb_solid_ullage import COMMANDS as SOLID
from sii_hydraulics import COMMANDS as HYDRAULICS
from sic_fuel_pressure import COMMANDS as FUEL_PRESSURE
from sic_engine_cant import COMMANDS as SIC_CANT
import argparse,hashlib,json,re
from pathlib import Path
from saturn_fcc_selectors import SWITCH_POINTS
from sic_cutoff_protection import COMMANDS as SIC_PROTECTION
from sii_engine_relays import COMMANDS as SII_RELAYS
from sivb_engine_relays import COMMANDS as ENGINE_RELAYS
from sivb_lox_pressure import COMMANDS as LOX_PRESSURE
from saturn_mixture import COMMANDS as MIXTURE,SIVB_COMMANDS,SIVB_POWER_COMMANDS
from sivb_continuous_vent import COMMANDS as VENT
from sivb_start_preparation import COMMANDS as PREP, EXTRA_COMMANDS as PREP_EXTRA
from saturn_ullage import COMMANDS as ULLAGE
from saturn_jettison import COMMANDS as JETTISON

OWNERS={}
def own(stage,addresses,owner):
    for address in addresses:
        key=stage+'/'+format(address,'03o')
        if key not in OWNERS:OWNERS[key]=owner
        elif owner not in OWNERS[key]:OWNERS[key]+='; '+owner
own('SIC',(0o77,0o21,0o23,0o15,0o143,0o156,0o157,0o122),'saturn_propulsion')
own('SII',(0o34,0o7,0o157,0o63,0o104,0o142,0o136,0o77,0o2,0o163,0o42),'saturn_propulsion')
own('SIVB',(0o23,0o115,0o54),'saturn_propulsion')
for stage,address in SIC_PROTECTION:own(stage,(address,),'sic_cutoff_protection (optional; cutoff path only)')
own('SII',(0o75,0o55,0o122,0o126),'sii_feed_isolation (optional; feed isolation/start limiter only)')
own('SIVB',SIVB_POWER_COMMANDS,'saturn_mixture (optional pu_power; estimated fail-in-place response)')
own('SIVB',SIVB_HYDRAULICS,'sivb_hydraulics (optional)')
own('SII',POGO,'sii_pogo (optional)')
own('SIVB',SOLID,'sivb_solid_ullage (optional)')
own('SII',HYDRAULICS,'sii_hydraulics (optional)')
own('SIC',FUEL_PRESSURE,'sic_fuel_pressure (optional)')
own('SIVB',PREP_EXTRA,'sivb_start_preparation (optional physical tank; finite recharge/vent, chilldown and restart interlock estimates)')
own('SIVB',PASSIVATION,'sivb_passivation (optional finite gas/liquid discharge and reaction impulse; engineering estimates)')
own('SIVB',POINT_LEVEL,'sivb_point_level (optional armed physical inventory sensor and estimated cutoff delay)')
own('SIVB',REPRESS,'sivb_repressurization (optional finite burner and shared pressurant; engineering estimates)')
own('SIVB',TANK_VENTS,'sivb_tank_vents (optional finite shared gas and actuator model; engineering estimates)')
own('SIVB',SERVICES,'sivb_services (optional; estimated finite purge and thermal conditioning)')
own('IU',(0o26,),'iu_command_receiver (optional powered decoded-word receiver, original LVDA input and reset boundary; RF decoder separate)')
own('IU',(0o112,),'saturn_downlink (optional CCS-only subcarrier; does not inhibit separate PCM carrier or command receiver)')
own('IU',ANTENNA_COMMANDS,'saturn_downlink (optional antenna switch and explicit EIRP; ideal pointing, not mechanics qualification)')
own('IU',RESTART_ALERT,'iu_restart_alert (optional explicit estimated contact and lamp circuit)')
own('IU',FCC_POWER,'saturn_fcc_power (optional explicit topology; estimated unpowered response)')
own('IU',CM_CONTROL,'cm_saturn_control (optional; physical source selection and PIO057 DIN9 return)')
own('SII',TANK_FEED,'sii_tank_feed (optional; estimated finite tank/feed thermodynamics)')
own('IU',SII_CONTROL,'sii_control_routing (optional; estimated redundant FCC routing)')
own('IU',SIC_CANT,'sic_engine_cant (optional; cant path only)')
own('SII',SII_RELAYS,'sii_engine_relays (optional)')
own('SIVB',ENGINE_RELAYS,'sivb_engine_relays (optional)')
own('SIVB',LOX_PRESSURE,'sivb_lox_pressure (optional)')
own('IU',(0o163,),'saturn_propulsion')
own('IU',SWITCH_POINTS,'saturn_fcc_selectors (explicit bank required)')
own('IU',EDS_RATES,'saturn_eds_rates (optional; distributor contacts; optional powered escape firing/release/motor)')
own('IU',(0o177,),'saturn_qball (optional; estimated transducer, flight calibration open)')
own('IU',INDICATIONS,'saturn_spacecraft_indications (optional; connector contacts and optional powered CM panel)')
own('IU',COOLING,'iu_cooling (optional; estimated finite-water thermal model)')
for stage,address in CALIBRATION:own(stage,(address,),'saturn_telemetry_calibration (optional; local mux and optional finite RF transport)')
own('IU',(0o43,0o4,0o115,0o24),'saturn_aps (optional)')
for stage,addresses,owner in (('SII',MIXTURE,'saturn_mixture'),('SIVB',SIVB_COMMANDS,'saturn_mixture'),('SIVB',VENT,'sivb_continuous_vent'),('SIVB',PREP,'sivb_start_preparation'),('SIVB',ULLAGE,'saturn_ullage'),('SIVB',JETTISON,'saturn_jettison')):own(stage,addresses,owner+' (optional)')

def inventory(source,events=None):
    source=Path(source);lines=source.read_text().splitlines();rows={}
    observed=None
    if events is not None:
        masks={0o2000000:'SIC',0o4000000:'SII',0o10000000:'SIVB',0o40000000:'IU'}
        observed={masks[e['stage_mask']]+'/'+format(e['address'],'03o') for e in events}
    for i,line in enumerate(lines):
        m=re.search(r'\bSS1?\s+(SIC|SII|SIVB|IU),([0-7]{3}),\S+\s*(.*)',line)
        if not m:continue
        key=m[1]+'/'+m[2]
        if observed is not None and key not in observed:continue
        text=m[3].strip()
        if not re.search('[A-Za-z]',text):
            comments=[]
            for previous in reversed(lines[max(0,i-5):i]):
                if previous.startswith('*'):comments.append(previous[1:].strip())
                elif previous.strip():break
            text=' '.join(reversed(comments))
        row=rows.setdefault(key,dict(address=key,consumer=OWNERS.get(key),physical_consumer_implemented=key in OWNERS,source_sites=[]))
        row['source_sites'].append(dict(line=i+1,description=text,statement=line.strip()))
    # IU000 here is the storage template used by P.GNSS, not an emitted
    # hardware function. Do not exempt an actual observed IU000 event.
    for key,row in rows.items():
        template=(key=='IU/000' and observed is None and all(re.match(r'D\.VGSS\s+SS1\s+IU,000,0\.0,V\.GSSB\b',site['statement']) for site in row['source_sites']))
        row['source_template_only']=template
        row['disposition']='generalized_selector_storage_template' if template else 'implemented_consumer' if row['physical_consumer_implemented'] else 'unimplemented'
        if template:row['classification_basis']='DIGITAL_COMMAND_SYSTEM DS410 stores decoded stage/address in V.GSSB before U.SSRQ P.GNSS; GFP executive macro requires callers to replace this syllable. No physical IU000 function is credited.'
    absent=sorted(observed-set(rows)) if observed else []
    return dict(source=str(source),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
        selectors=list(rows.values()),missing_source_addresses=absent,
        counts=dict(total=len(rows),implemented_consumer=sum(r['physical_consumer_implemented'] for r in rows.values()),unimplemented_consumer=sum(not r['physical_consumer_implemented'] for r in rows.values()),source_templates=sum(r['source_template_only'] for r in rows.values()),unresolved=sum(not r['physical_consumer_implemented'] and not r['source_template_only'] for r in rows.values())),
        package2_complete=False,limitation='Address ownership audit only; optional component availability, physical adequacy and continuous flight are separate acceptance gates')

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--source',type=Path,default=Path('original/programs/AS512/GFP_DATA_PACK.lvdc'));p.add_argument('--execution',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();events=json.loads(a.execution.read_text())['events'] if a.execution else None;r=inventory(a.source,events)
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r['counts']))
