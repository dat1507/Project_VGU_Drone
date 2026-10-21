"""Inspect a saved run's owned processes; --stop sends SIGINT only to verified groups."""
import argparse
import json
import os
from pathlib import Path
import signal
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from pso_flight_demo.process_ownership import matches


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--stop',action='store_true',help='Stop only matching PID/start-time/UID/group/partition identities')
    args=parser.parse_args(argv)
    registries=list(args.run.rglob('processes.json'))
    if not registries:
        print('No process registry found. Do not guess PIDs or use pkill.');return 1
    matched=0
    for file in registries:
        data=json.loads(file.read_text())
        for entry in data['processes']:
            if matches(entry,data['partition']):
                matched+=1
                print(f"OWNED pid={entry['pid']} role={entry['role']} registry={file}")
                if args.stop:os.killpg(entry['pgid'],signal.SIGINT)
    print(f'{matched} matching owned processes; '+('SIGINT sent' if args.stop else 'inspection only'))
    return 0


if __name__=='__main__':raise SystemExit(main())
