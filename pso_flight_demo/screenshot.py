"""Capture only the XWayland Gazebo window, avoiding private desktop content."""
import os
import re
import subprocess
import sys
from pathlib import Path


def capture(path, owner_pid=None):
    code = '''import sys
from PyQt5.QtWidgets import QApplication
app=QApplication([])
image=app.primaryScreen().grabWindow(int(sys.argv[1],16))
if image.isNull() or not image.save(sys.argv[2]):raise RuntimeError('Window capture failed')
'''
    listing=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True,timeout=3,check=True).stdout
    candidates=re.findall(r'(0x[0-9a-f]+) "(?:Gazebo|Gazebo Sim)[^"\\n]*"',listing)
    if owner_pid is not None:
        def owned(window):
            result=subprocess.run(['xprop','-id',window,'_NET_WM_PID'],capture_output=True,text=True,timeout=3)
            match=re.search(r'=\s*(\d+)',result.stdout)
            pid=int(match.group(1)) if match else 0
            for _ in range(32):
                if pid==owner_pid:return True
                try:
                    # Fields after ')' start at state (3), then parent PID (4).
                    pid=int(Path(f'/proc/{pid}/stat').read_text().rsplit(')',1)[1].split()[1])
                except (OSError,ValueError,IndexError):return False
                if pid<=1:return False
            return False
        candidates=[window for window in candidates if owned(window)]
        # Mutter owns the decorated frame. Its verified child belongs to our
        # GUI, but grabbing that GL client alone returns black on XWayland.
        # Capture only its enclosing Gazebo frame, never the root desktop.
        framed=[]
        for window in candidates:
            tree=subprocess.run(['xwininfo','-id',window,'-tree'],capture_output=True,text=True,timeout=3,check=True).stdout
            parent=re.search(r'Parent window id:\s*(0x[0-9a-f]+)',tree)
            root=re.search(r'Root window id:\s*(0x[0-9a-f]+)',tree)
            if parent and root and parent[1]!=root[1] and re.search(
                    re.escape(parent[1])+r' "(?:Gazebo|Gazebo Sim)[^"\n]*"',listing):
                framed.append(parent[1])
            else:framed.append(window)
        candidates=framed
    if not candidates:raise RuntimeError('No Gazebo X11 window found')
    subprocess.run([sys.executable,'-c',code,candidates[0],str(path)],env=dict(os.environ,QT_QPA_PLATFORM='xcb'),check=True,timeout=5)
    from PIL import Image,ImageStat
    with Image.open(path) as saved:
        if max(ImageStat.Stat(saved.convert('RGB')).stddev)<2:
            raise RuntimeError('Gazebo screenshot is blank; ensure its window is visible on the current desktop')
