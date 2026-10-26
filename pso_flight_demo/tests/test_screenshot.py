"""XWayland frame ownership and rejection of blank image evidence."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from PIL import Image,ImageDraw
from pso_flight_demo.screenshot import capture


class ScreenshotTests(unittest.TestCase):
    def test_own_client_selects_its_gazebo_frame_and_never_root(self):
        listing='0x111 "Gazebo Sim": ("mutter-x11-frames")\n  0x222 "Gazebo Sim": ("gz-sim-gui")\n'
        grabbed=[]
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'screen.png'
            def run(args,**kwargs):
                if args[:3]==['xwininfo','-root','-tree']:return SimpleNamespace(stdout=listing)
                if args[0]=='xprop':return SimpleNamespace(stdout='_NET_WM_PID = '+('1234' if args[2]=='0x222' else '1'))
                if args[0]=='xwininfo':return SimpleNamespace(stdout='Root window id: 0x999\nParent window id: 0x111\n')
                grabbed.append(args[-2])
                bitmap=Image.new('RGB',(20,20));ImageDraw.Draw(bitmap).rectangle((0,0,10,10),fill='red');bitmap.save(path)
                return SimpleNamespace(returncode=0)
            with patch('pso_flight_demo.screenshot.subprocess.run',side_effect=run):capture(path,owner_pid=1234)
            self.assertEqual(grabbed,['0x111'])

    def test_black_capture_cannot_be_reported_as_gui_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'black.png'
            def run(args,**kwargs):
                if args[0]=='xwininfo':return SimpleNamespace(stdout='0x111 "Gazebo Sim":')
                Image.new('RGB',(20,20)).save(path);return SimpleNamespace(returncode=0)
            with patch('pso_flight_demo.screenshot.subprocess.run',side_effect=run),self.assertRaisesRegex(RuntimeError,'blank'):
                capture(path)


if __name__=='__main__':unittest.main()
