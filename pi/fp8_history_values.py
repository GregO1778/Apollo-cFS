"""Supplementary FP8 engineering values. Preserve raw declarations unchanged."""
SOURCE='f8dced0968105d5f9caa5db8e9fe37b2776bbd5350e7a51eb4c915e12cc464cd'
# FP8 DVS and GYCOM (2484-2521), EXIT23/VD1X and vector declarations.
GROUPS=[
    ('DVX DVY DVZ',1,'m/s',.3048),('VD1X VD1Y VD1Z',13,'m/s',.3048),
    ('DAX DAY DAZ',-6,'rad',1),
    ('RX RY RZ',23,'m',.3048),('RCX RCY RCZ',23,'m',.3048),
    ('VX VY VZ',13,'m/s',.3048),('VCX VCY VCZ',13,'m/s',.3048),
    ('A11T A12T A13T',1,'dimensionless',1),('A33T A31T A32T',1,'dimensionless',1),
    ('A11BD A12BD A13BD',1,'dimensionless',1),
    ('H RF QLTELE',23,'m',.3048),('HDOT VG VF',13,'m/s',.3048),
    ('TBO',9,'s',1),('TA0 TIG',18,'s',1)]


# FP8 364, 386, 4142-49 and 4445-53. Sampled separately, never
# combine the components as though they were one atomic timestamp.
COMPONENTS = {'TA1':'absolute time high component','TA2':'absolute time low component',
              'Q1DEDA':'transfer pericynthion altitude or CDH altitude difference'}
# Both writes to DELH and the Q1 minus landing radius calculation are B23.
GROUPS.extend([('TA1',18,'s',1), ('TA2',1,'s',1), ('Q1DEDA',23,'m',.3048)])


class Engineering:
    def __init__(self,decoder):
        if decoder.identity!=SOURCE:
            raise ValueError('FP8 engineering map requires reviewed listing')
        fields={v['name']:v for v in decoder.fields.values()}
        self.map={}
        for group,b,units,factor in GROUPS:
            names=group.split()
            for name in names:
                field=fields[name]
                anchor=names[0] if field['binary_scale'] is None else name
                if fields[anchor]['binary_scale']!=b:
                    raise ValueError('FP8 vector scale mismatch')
                self.map[name]=(anchor,units,factor*2.**(b-17))
        self.breaks=[]
        self.previous=None
        self.discontinuities=0
        self.complete_lists=0
        self.partial=0
        self.decoded=0
        self.unknown={}
        self.edges=dict(engine_on=0,engine_off=0)
        self.conflicts=0

    def enrich(self,event):
        if event['kind']=='output_discretes':
            self.conflicts+=int(event['engine_contact_conflict'])
            if not event['initial_observation'] and not event['engine_contact_conflict']:
                edges=[k for k in self.edges if event['changes'].get(k)]
                for k in edges:self.edges[k]+=1
                event['assertion_edges']=edges
        if event['kind']!='telemetry_field':return
        identifier=event['identification']['identifier']
        if self.previous is not None and identifier!=self.previous%50+1:
            self.discontinuities+=1
            if len(self.breaks)<64:
                self.breaks.append(dict(previous=self.previous,received=identifier,
                  id_cycle=event['identification']['cycle'],data_cycle=event['cycle'],
                  sequence=event['sequence'],classification='restart candidate' if identifier==1 else 'out of order or missing'))
            self.partial=0
        self.previous=identifier
        if identifier==1:self.partial=1
        elif self.partial:self.partial+=1
        if self.partial==50:
            self.complete_lists+=1
            self.partial=0
        name=event['field']['name']
        if name in COMPONENTS:
            event['component'] = COMPONENTS[name]
        if name == 'QL':
            event['unresolved_reason'] = 'QL shares storage with EONS10. Writer evidence required.'
        if name == 'DISC1C':
            # FP8 2683-2693 shifts bit 11 into the sign position. A set sign means off.
            event['ascent_engine_on_contact'] = not bool(event['raw_word'] & (1 << 11))
        if name not in self.map:
            from fp8_digital_history import interpret
            digital = interpret(name,event['raw_word'])
            if digital is not None:
                event['digital_interpretation'] = digital
            self.unknown[name]=self.unknown.get(name,0)+1
            return
        anchor,units,factor=self.map[name]
        event.update(physical_units_known=True,engineering_value=event['signed_raw']*factor,
                     engineering_units=units,engineering_scale_anchor=anchor,
                     engineering_per_count=factor)
        self.decoded+=1

    def report(self):
        return dict(first_breaks=self.breaks,identifier_discontinuities=self.discontinuities,complete_lists=self.complete_lists,partial_words=self.partial,mapped_fields=len(self.map),decoded=self.decoded,unknown_fields=self.unknown,
                    assertion_edges=self.edges,conflicts=self.conflicts,
                    scope='FP8 output contacts only. No inference of thrust or physical cutoff.')
