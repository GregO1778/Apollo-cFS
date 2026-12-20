"""Read-only original yaw-resolver failure operands during the pad bench."""
import argparse,json
from pathlib import Path
from unittest.mock import patch
from original_runtime import Computer
from original.telemetry import signed_word
from saturn_navigation_acceptance import native

WORDS={'failure_count':(0o16,0o113),'zero_test':(0o16,0o30),'attitude_error':(0o16,0o33),
       'failure_limit':(0o16,0o15),'coarse_angle':(0o16,0o53),'converter_count':(0o16,0o56),
       'previous_count':(0o16,0o64),'scale':(0o16,0o67),
       'measured_angle':(0o17,0o137),'commanded_angle':(0o17,0o134)}


def diagnose(vehicle_config=None,navigation_config=None):
    observations=[];previous=None;status=Computer.status
    def inspect(computer):
        nonlocal previous
        result=status(computer)
        if computer.kind=='lvdc' and result['cycles']!=previous:
            previous=result['cycles'];seconds=previous*168/2048000
            if 17<=seconds<=20:
                values={name:computer.lib.cpu_memory(2*48+sector*3+2,address) for name,(sector,address) in WORDS.items()}
                observations.append(dict(cycle=previous,seconds=seconds,words=values,
                    signed_words={name:signed_word(value) for name,value in values.items()},
                    resolver_operands=result['as512_navigation']['resolver_operands']))
        return result
    root=Path(__file__).resolve().parent
    with patch.object(Computer,'status',inspect):
        try:
            native(1500,vehicle_config if vehicle_config is not None else json.loads((root/'scenarios/saturn-pad-bench.json').read_text()),
                   navigation_config if navigation_config is not None else json.loads((root/'scenarios/saturn-sampled-backup-navigation.json').read_text()),19963.04,detailed_sampling=True)
        except ValueError as error:
            if not str(error).startswith('Original DO4/DO6 guidance-failure'):raise
            return dict(flight_execution_passed=False,error=str(error),observations=observations,
                        context=error.validation_context)
    raise ValueError('Expected original guidance failure did not occur')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);parser.add_argument('--vehicle-config',type=Path);parser.add_argument('--navigation-config',type=Path);args=parser.parse_args()
    result=diagnose(json.loads(args.vehicle_config.read_text()) if args.vehicle_config else None,json.loads(args.navigation_config.read_text()) if args.navigation_config else None);args.output.write_text(json.dumps(result,indent=2)+'\n')
    last=None
    for row in result['observations']:
        key=(row['words']['failure_count'],tuple(row['resolver_operands']))
        if key!=last:print(json.dumps(row));last=key
