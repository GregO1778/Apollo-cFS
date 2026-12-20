"""Index observed wire transitions without inferring physical actuation."""
from collections import Counter
from fp8_list_audit import ListAudit


class EventIndex:
    def __init__(self):
        self.lists = ListAudit()
        self.last = {}
        self.counts = Counter()
        self.kinds = Counter()
        self.samples = []

    def consume(self, computer, event, frame, barrier):
        kind = event['kind']
        self.kinds[computer + '/' + kind] += 1
        values = {}
        if computer in ('CM', 'LM'):
            values['list_id'] = event['id_octal']
        elif computer == 'AGS':
            self.lists.consume(event)
            if kind == 'output_discretes':
                for name in ('engine_on', 'engine_off', 'test_mode_failure'):
                    values[name] = event['asserted'][name]
                values['engine_contact_conflict'] = event['engine_contact_conflict']
            if 'ascent_engine_on_contact' in event:
                values['ascent_engine_on_contact'] = event['ascent_engine_on_contact']
        elif computer == 'LVDC':
            if kind == 'telemetry_mode':
                values['mode'] = event['mode']
            elif kind == 'hardware_command':
                values['command_' + str(event['hardware_address'])] = event['raw_word']
        observed = []
        for name, value in values.items():
            key = computer + '/' + name
            if key in self.last and self.last[key] == value:
                continue
            initial = key not in self.last
            item = dict(signal=key, initial=initial, previous=self.last.get(key),
                        value=value, barrier=barrier, sequence=frame['sequence'], cycle=frame['cycle'])
            self.last[key] = value
            self.counts[key] += int(not initial)
            observed.append(item)
            if len(self.samples) < 64:
                self.samples.append(item)
        return observed

    def report(self, statuses):
        lists = self.lists.report()
        if lists['samples'] != statuses['AGS']['telemetry_fields']:
            raise ValueError('AGS sample reconciliation failed')
        gaps = {}
        for name in ('CM','LM'):
            s = statuses[name]
            gaps[name] = {key:s[key] for key in
                          ('aborted_lists','orphan_words','discarded_words','pending_words')}
        gaps['AGS'] = {key:statuses['AGS'][key] for key in
                       ('orphan_data','overwritten_ids','pending_id','unclassified')}
        return dict(fp8_lists=lists, framing=gaps, event_counts=dict(self.kinds),
                    transitions=dict(self.counts), first_observations_and_changes=self.samples,
                    scope='Full changes retained in event stream. Initial states are observations. '
                          'Incomplete lists alone cannot establish transport loss or a physical event.')
