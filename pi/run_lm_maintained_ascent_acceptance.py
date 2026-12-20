"""Run original Luminary P12 with the explicitly selected maintained-ON APS model."""
import argparse
import json
import sys
from pathlib import Path
import lm_control_data


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime',type=Path,required=True)
    parser.add_argument('--build',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--native-only',action='store_true',help='Regenerate native evidence without repeating an unchanged cFS execution')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    original=lm_control_data.ascent_engine_configuration
    def configured(control='pgns'):
        config=original(control)
        config['command_acquisition']='maintained_on'
        config['provenance']+='; maintained ON from LM handbook figure 2.1-19; authority-reset policy is an engineering estimate'
        return config
    lm_control_data.ascent_engine_configuration=configured
    try:
        from lm_powered_acceptance import run_ascent,assess_ascent
        native=run_ascent(.02,lambda *args:None)
        native['acceptance']=assess_ascent(native)
        (args.output/'native.json').write_text(json.dumps(native,indent=2)+'\n')
        print('NATIVE',native['acceptance'],flush=True)
        if not native['acceptance']['passed']:return 1
        if args.native_only:return 0
        import c1_cfs_powered_runner
        sys.argv=['c1_cfs_powered_runner.py','ascent','--runtime',str(args.runtime),'--build',str(args.build),'--output',str(args.output/'cfs')]
        return c1_cfs_powered_runner.main()
    finally:
        lm_control_data.ascent_engine_configuration=original

if __name__=='__main__':raise SystemExit(main())
