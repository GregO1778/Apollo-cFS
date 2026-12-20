"""Account for every decoded FP8 sample, including partial lists at both boundaries."""
class ListAudit:
    def __init__(self):
        self.current = None
        self.fragments = []
        self.complete = self.samples = 0
        self.last_cycle = self.last_sequence = -1

    def consume(self, event):
        if event['kind'] != 'telemetry_field':
            return
        ident = event['identification']['identifier']
        cycle, seq = event['cycle'], event['sequence']
        if type(ident) is not int or not 1 <= ident <= 50:
            raise ValueError('FP8 identifier out of bounds')
        if seq <= self.last_sequence or cycle < self.last_cycle:
            raise ValueError('Nonchronological FP8 record')
        self.last_cycle, self.last_sequence = cycle, seq
        if self.current and ident != self.current['last'] + 1:
            self.fragments.append(dict(self.current, reason='restart candidate' if ident == 1 else 'discontinuity'))
            self.current = None
        if self.current is None:
            self.current = dict(first=ident, first_cycle=cycle, first_sequence=seq, count=0)
        self.current.update(last=ident, last_cycle=cycle, last_sequence=seq, count=self.current['count']+1)
        self.samples += 1
        if ident == 50:
            if self.current['count'] == 50:
                self.complete += 1
            else:
                self.fragments.append(dict(self.current, reason='partial suffix'))
            self.current = None

    def report(self):
        parts = self.fragments.copy()
        if self.current:
            parts.append(dict(self.current, reason='capture end'))
        partial = sum(p['count'] for p in parts)
        if self.complete * 50 + partial != self.samples:
            raise ValueError('Unaccounted FP8 samples')
        return dict(samples=self.samples, complete_lists=self.complete, partial_samples=partial,
                    fragments=parts, inferred_loss=None)
