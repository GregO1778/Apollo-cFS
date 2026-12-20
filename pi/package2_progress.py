"""Fixed-row closure reporting; no invented credit for partially qualified work."""
IDS = ('P2-SAT-POWER', 'P2-LM-ON', 'P2-SAT-OTHER', 'P2-LM-CES',
       'P2-AGS', 'P2-CM', 'P2-CONTINUITY')


def summarize(rows):
    if not isinstance(rows, list) or len(rows) != len(IDS):
        raise ValueError('All seven fixed Package 2 rows are required')
    if any(not isinstance(row, dict) or set(row) != {'id', 'status', 'remaining'}
           for row in rows):
        raise ValueError('Each row requires id, status and remaining scope')
    if len({row['id'] for row in rows}) != len(IDS) or set(row['id'] for row in rows) != set(IDS):
        raise ValueError('Fixed IDs must appear exactly once')
    for row in rows:
        if row['status'] not in ('PASS', 'PARTIAL', 'OPEN'):
            raise ValueError('Explicit fixed-row status required')
        if not isinstance(row['remaining'], str) or not row['remaining'].strip():
            raise ValueError('Remaining scope or accepted-scope statement required')
    counts = {status: sum(row['status'] == status for row in rows)
              for status in ('PASS', 'PARTIAL', 'OPEN')}
    return {'closed_rows': counts['PASS'], 'total_rows': len(IDS),
            'closed_row_percent': round(100 * counts['PASS'] / len(IDS), 1),
            'partial_rows': counts['PARTIAL'], 'open_rows': counts['OPEN'],
            'package_complete': counts['PASS'] == len(IDS),
            'effort_completion_percent': None,
            'percentage_basis': 'Equal fixed-row closure only; partial rows receive no closure credit. This is not effort or flight-calibration percentage.',
            'rows': [dict(next(row for row in rows if row['id'] == key)) for key in IDS]}
