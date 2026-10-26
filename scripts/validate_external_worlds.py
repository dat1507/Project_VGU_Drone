"""Historical external-SDF suite (includes retired duplicate Sparse).

Active three-world suite: scripts/research_benchmark.py; see
THREE_WORLD_SIMULATION_GUIDE_VI.md. Preserve historical reproduction commands.
Execute isolated GUI demonstrations; preserve each command/log/result.

No fallback, tolerance override, algorithm change or PX4 parameter change is
used. A nonzero flight result remains a failure and the suite continues with
the other independent tests. Use a fresh output root/label for any retry.
"""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def command(scenario,algorithm,mode,output):
    args=[sys.executable,'-m','pso_flight_demo','demo','--world',
          str(ROOT/'worlds/external_validated'/scenario['world']),
          '--start',*map(str,scenario['start']),'--goal',*map(str,scenario['goal']),
          '--algorithms',algorithm,'--path','raw','--jitter',str(scenario['jitter']),
          '--seed','42','--mode',mode,'--gui','--screenshots','--show-paths','both',
          '--show-waypoints','--waypoint-indices','--show-actual-track',
          '--preview-seconds','3','--final-hold','2','--output',str(output)]
    if scenario.get('bounds'):args+=['--bounds',*map(str,scenario['bounds'])]
    if mode=='replay':args+=['--show-variants','--speed','4','--hold','0']
    else:args+=['--px4-timeout','150']
    return args


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase',choices=['replay','px4','regression-after'],required=True)
    parser.add_argument('--output-root',type=Path,required=True)
    parser.add_argument('--label',default='')
    args=parser.parse_args()
    root=args.output_root.resolve();root.mkdir(parents=True,exist_ok=True)
    scenarios=json.loads((ROOT/'worlds/external_validated/scenarios.json').read_text())
    cases=[]
    if args.phase=='regression-after':
        cases=[('known_good',dict(world='../../simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf',
            start=[-6,-4,3.2],goal=[6,4,3.2],jitter=.4),'both','replay')]
    else:
        for world in ['obstacle','sparse']:
            for algorithm in ['standard','enhanced','both']:
                cases.append((world+'_easy',scenarios[world+'_easy'],algorithm,args.phase))
            if args.phase=='replay':cases.append((world+'_avoidance',scenarios[world+'_avoidance'],'both','replay'))
    prefix=args.phase+('_'+args.label if args.label else '')
    suite=root/(prefix+'_suite.json')
    if suite.exists():raise FileExistsError('Use a new --label; preserving existing suite evidence: '+str(suite))
    records=[]
    for name,scenario,algorithm,mode in cases:
        tag=f'{prefix}_{name}_{algorithm}';out=root/tag
        if out.exists():raise FileExistsError('Output already exists: '+str(out))
        argv=command(scenario,algorithm,mode,out)
        if args.phase=='regression-after':
            # Match the user's original known-good command's timing options.
            argv=[sys.executable,'-m','pso_flight_demo','demo','--world',str(ROOT/'simulation_checks/task2_x500_uri/sparse_world.x500_test.sdf'),
                '--start','-6','-4','3.2','--goal','6','4','3.2','--algorithms','both','--path','raw',
                '--jitter','.4','--seed','42','--mode','replay','--gui','--screenshots','--show-variants','--waypoint-indices','--output',str(out)]
        log=root/(tag+'.log')
        print('START',tag,flush=True)
        with log.open('x') as file:result=subprocess.run(argv,cwd=ROOT,stdout=file,stderr=subprocess.STDOUT)
        summary=json.loads((out/'summary.json').read_text()) if (out/'summary.json').exists() else None
        record=dict(test=tag,command=argv,exit_code=result.returncode,
                    status='PASS' if result.returncode==0 and summary and summary['success'] else 'FAIL',
                    output=str(out),log=str(log),summary=summary)
        records.append(record);suite.write_text(json.dumps(records,indent=2)+'\n')
        print(record['status'],tag,'log='+str(log),flush=True)
    return 0 if all(r['status']=='PASS' for r in records) else 2


if __name__=='__main__':raise SystemExit(main())
