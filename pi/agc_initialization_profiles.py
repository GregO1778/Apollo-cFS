"""Pinned image addresses from each program's assembled MAIN.agc.symtab.

These are read-only diagnostic / P27 destination addresses, not a memory-write
interface. Linear erasable addresses are divided into banks of octal 400.
"""
PROFILES = {
    'Luminary210': dict(computer='LM', matrix=0o1731, flag=0o77,
                        request=0o1501, LM=0o1626, CSM=0o1554),
    'Artemis072': dict(computer='CM', matrix=0o1733, flag=0o77,
                       request=0o1501, LM=0o1626, CSM=0o1554),
}


def profile(program):
    if program not in PROFILES:
        raise ValueError('Initialization supports pinned Luminary210 and Artemis072 only')
    return PROFILES[program]


def diagnostics(program, read):
    p = profile(program)
    def words(address, count):
        return [read(a // 0o400, a % 0o400) for a in range(address, address + count)]
    return dict(reference_matrix_valid=int(bool(words(p['flag'], 1)[0] & 0o10000)),
                reference_matrix=words(p['matrix'], 18),
                update_request=words(p['request'], 1)[0],
                lm_state_vector=words(p['LM'], 14),
                csm_state_vector=words(p['CSM'], 14),
                ags_transfer_words=words(0o2171,14) if program=='Luminary210' else [],
                clock_words=words(0o24,2),
                tephem_words=words(0o1706,3),
                earth_orientation_words=words(0o1711,6 if program=='Artemis072' else 4),
                libration_words=words(0o2011 if program=='Artemis072' else 0o2012,6),
                landing_site_words=words(0o2025 if program=='Artemis072' else 0o2020,6),
                planetary_correction_words=words(0o1700,6) if program=='Luminary210' else [],
                flight_alignment_validated=False)
