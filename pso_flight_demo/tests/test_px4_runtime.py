"""Regression for the user's virtualenv failure, preflight and explicit failures."""
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from pso_flight_demo.px4_runtime import runtime_environment,worker_command,inspect_runtime
from pso_flight_demo.process_ownership import identity,matches


class RuntimeTests(unittest.TestCase):
    def test_activated_venv_does_not_select_the_offboard_interpreter(self):
        parent=dict(os.environ,VIRTUAL_ENV='/tmp/example_venv',
                    PATH='/tmp/example_venv/bin:/usr/local/bin:/usr/bin:/bin',
                    PYTHONPATH='/tmp/example_venv/lib/python3.12/site-packages:/usr/lib/python3/dist-packages:/tmp/custom_ros_lib')
        original=dict(parent)
        runtime=runtime_environment(parent)
        python,env,_,_=runtime
        self.assertIn(python,worker_command(runtime,'config file.json'))
        self.assertNotIn('/tmp/example_venv',env['PATH'])
        self.assertNotIn('VIRTUAL_ENV',env)
        self.assertNotIn('/usr/lib/python3/dist-packages',env.get('PYTHONPATH',''))
        self.assertIn('/tmp/custom_ros_lib',env['PYTHONPATH'])
        self.assertEqual(parent,original)
        actual=subprocess.check_output([python,'-c','import sys;print(sys.prefix)'],env=env,text=True).strip()
        self.assertNotEqual(actual,'/tmp/example_venv')

    def test_missing_runtime_fails_before_gazebo_or_px4_start(self):
        from pso_flight_demo.px4_adapter import execute
        with tempfile.TemporaryDirectory() as temp, \
             patch('pso_flight_demo.px4_adapter.inspect_runtime',return_value=dict(ready=False,error="No module named 'pymavlink'")), \
             patch('pso_flight_demo.px4_adapter.GazeboSession') as gazebo:
            out=Path(temp)/'flight'
            with self.assertRaisesRegex(RuntimeError,'pymavlink'):
                execute(SimpleNamespace(allow_collisions=False),SimpleNamespace(floor_z=0),None,{},out)
            gazebo.assert_not_called()
            self.assertFalse(json.loads((out/'runtime.json').read_text())['ready'])

    def test_failed_execution_is_visible_and_returns_nonzero(self):
        from pso_flight_demo.e2e import main
        route=dict(algorithm='standard',selected_path='raw',feasible=True,execution=dict(mode=None,success=False),
                   raw=dict(length_m=1.,safety_inflated_collision=False),
                   smoothed=dict(length_m=1.,safety_inflated_collision=False),
                   selected_waypoints=[[0,0,2],[1,0,2]],planning_time_s=.01,fitness=1.)
        with tempfile.TemporaryDirectory() as temp, \
             patch('pso_flight_demo.e2e.plan',return_value=(None,None,[route])), \
             patch('pso_flight_demo.e2e.doctor',return_value={}), \
             patch('pso_flight_demo.px4_adapter.execute',side_effect=RuntimeError('Missing pymavlink in child')):
            stream=io.StringIO();out=Path(temp)/'output'
            with redirect_stdout(stream):
                result=main(['demo','--world','unused.sdf','--start','0','0','2','--goal','1','0','2',
                             '--algorithms','standard','--mode','px4','--output',str(out)])
            self.assertEqual(result,2)
            self.assertIn('FAIL mode=px4',stream.getvalue())
            self.assertIn('Missing pymavlink',stream.getvalue())
            self.assertFalse(json.loads((out/'summary.json').read_text())['success'])

    def test_missing_python_is_reported_by_doctor_probe(self):
        with patch.dict(os.environ,PSO_PX4_PYTHON='/tmp/nonexistent_pso_python'):
            result=inspect_runtime()
        self.assertFalse(result['ready']);self.assertIn('FileNotFoundError',result['error'])

    @unittest.skipUnless(Path('/opt/ros/jazzy/setup.bash').exists(),'Requires installed ROS workspace')
    def test_actual_ros_worker_loads_dependencies_while_planner_venv_is_active(self):
        root=Path(__file__).resolve().parents[2]
        with patch.dict(os.environ,VIRTUAL_ENV=str(root/'.venv'),
                        PATH=str(root/'.venv/bin')+os.pathsep+os.environ['PATH'],
                        PYTHONPATH='/usr/lib/python3/dist-packages'+os.pathsep+os.environ.get('PYTHONPATH','')):
            result=inspect_runtime()
        self.assertTrue(result['ready'],result)
        self.assertNotEqual(result['prefix'],str(root/'.venv'))
        self.assertIn('pymavlink.mavutil',result['modules'])
        self.assertIn('px4_msgs.msg',result['modules'])
        self.assertNotIn('ModuleNotFoundError',result['stderr'])


class OwnershipTests(unittest.TestCase):
    def test_saved_identity_cannot_match_reused_pid_or_another_partition(self):
        part='pso_cleanup_regression'
        process=subprocess.Popen(['/usr/bin/sleep','10'],env=dict(os.environ,GZ_PARTITION=part),start_new_session=True)
        try:
            entry=identity(process.pid)
            self.assertTrue(matches(entry,part))
            self.assertFalse(matches(entry,'pso_unrelated'))
            self.assertFalse(matches(dict(entry,start_ticks='0'),part))
            self.assertFalse(matches(dict(entry,pgid=0),part))
        finally:
            process.terminate();process.wait(timeout=3)
        self.assertFalse(matches(entry,part))


if __name__=='__main__':unittest.main()
