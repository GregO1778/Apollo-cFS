"""Run or independently recheck original FP8 surface-mode engineering qualification.

This is a synthetic landed fixture, not historical mission/hardware qualification.
For live cFS use the project's isolated diagnostic network wrapper.
"""
import argparse,gzip,hashlib,json
from pathlib import Path
from ags_surface_evidence import review


def canonical_digest(flight):
    record=dict(flight);initial=dict(record['initial'])
    # Native and cFS startup reports have different transport layouts. Every
    # subsequent physical/original result and all initialization conclusions stay.
    initial.pop('initialization');record['initial']=initial
    record.pop('micro_sha256')  # gzip headers differ; decompressed bytes checked below.
    return hashlib.sha256(json.dumps(record,sort_keys=True,separators=(',',':')).encode()).hexdigest()


def summarize(flight,micro_path):
    audit=review(flight,micro_path);digest=hashlib.sha256()
    with gzip.open(micro_path,'rb') as stream:
        for chunk in iter(lambda:stream.read(1048576),b''):digest.update(chunk)
    actual=digest.hexdigest();content_valid=actual==flight['micro_content_sha256']
    return dict(passed=audit['passed'] and content_valid,audit=audit,
                micro_content_verified=content_valid,micro_content_sha256=actual,
                canonical_sha256=canonical_digest(flight))


def saved(directory):
    directory=Path(directory)
    return summarize(json.loads((directory/'surface.json').read_text()),directory/'surface-micro.jsonl.gz')


def compare(native,cfs,transport):
    exact=(native['canonical_sha256']==cfs['canonical_sha256'] and
           native['micro_content_sha256']==cfs['micro_content_sha256'])
    d=transport.get('diagnostics',{})
    commands=d.get('commands_sent')
    healthy=(transport.get('passed') is True and transport.get('runtime_unchanged') is True
             and transport.get('build_modules_unchanged') is True and type(commands) is int
             and commands>0 and commands==d.get('commands_confirmed')
             and d.get('recent_failures')==[])
    return dict(passed=native['passed'] and cfs['passed'] and exact and healthy,
                exact=exact,transport_passed=healthy,native=native,cfs=cfs,
                diagnostics=d,historical_qualification=False)


def run(output,*,runtime=None,build=None,native_reference=None,cfs_reference=None,transport_report=None):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    if cfs_reference is not None:
        if native_reference is None or transport_report is None or runtime is not None or build is not None:
            raise ValueError('Saved comparison needs native, cFS and transport evidence only')
        result=compare(saved(native_reference),saved(cfs_reference),json.loads(Path(transport_report).read_text()))
    else:
        if (runtime is None)!=(build is None):raise ValueError('Provide both cFS runtime and build')
        from ags_surface_calibration import execute
        def flight(bridge,name):
            destination=output/name;record=execute(destination,bridge)
            result=summarize(record,destination/'surface-micro.jsonl.gz')
            (destination/'audit-result.json').write_text(json.dumps(result,indent=2))
            return result
        native=saved(native_reference) if native_reference else flight(None,'native')
        if not native['passed']:raise ValueError('Native surface qualification failed')
        if runtime is None:result=dict(passed=True,native=native,historical_qualification=False)
        else:
            from run_lm_reference_clock_cfs_acceptance import run as cfs_run
            transport=cfs_run(runtime,output/'cfs-runtime',initializer=lambda c:flight(c.bridge,'cfs'),
                              result_name='surface',build=build,prepare=False)
            if 'surface' not in transport:
                result=dict(passed=False,error=transport.get('error'),native=native,diagnostics=transport.get('diagnostics'))
            else:result=compare(native,transport['surface'],transport)
    (output/'summary.json').write_text(json.dumps(result,indent=2));return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('output','runtime','build','native-reference','cfs-reference','transport-report'):
        parser.add_argument('--'+name,required=name=='output')
    args=vars(parser.parse_args());result=run(**args)
    print(json.dumps(result,indent=2));return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
