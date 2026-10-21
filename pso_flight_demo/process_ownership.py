"""Linux process identity checks for cleanup of a saved application's own run."""
import os
from pathlib import Path


def identity(pid):
    proc = Path('/proc')/str(pid)
    # comm may contain spaces; starttime is field 22, after the final ')'.
    stat = (proc/'stat').read_text().rsplit(')', 1)[1].split()
    return dict(pid=pid, pgid=os.getpgid(pid), uid=proc.stat().st_uid,
                start_ticks=stat[19], state=stat[0])


def matches(entry, partition):
    try:
        current=identity(entry['pid'])
        if not (partition.startswith('pso_') and current['uid']==os.getuid()==entry['uid']
                and current['start_ticks']==entry['start_ticks']
                and current['pgid']==entry['pgid']==entry['pid']):return False
        environment=(Path('/proc')/str(entry['pid'])/'environ').read_bytes().split(b'\0')
        return ('GZ_PARTITION='+partition).encode() in environment
    except (OSError,KeyError,ValueError):return False
