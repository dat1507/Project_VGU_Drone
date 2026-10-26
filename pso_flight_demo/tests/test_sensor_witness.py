"""Sensor witness is subscriber-only and refuses missing/frozen streams."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from pso_flight_demo.sensor_witness import SensorWitness


class FakeNode:
    def __init__(self,silent='',frozen=False):self.silent=silent;self.frozen=frozen;self.removed=[]
    def subscribe(self,cls,topic,callback):
        if self.silent not in topic or not self.silent:
            for i in range(2):
                msg=cls();msg.header.stamp.sec=1 if self.frozen else i+1;callback(msg)
        return True
    def unsubscribe(self,topic):self.removed.append(topic)


class SensorWitnessTests(unittest.TestCase):
    def test_all_four_advancing_streams_are_required_and_unsubscribed(self):
        with tempfile.TemporaryDirectory() as directory:
            node=FakeNode();sim=SimpleNamespace(name='world',output=Path(directory),node=node)
            witness=SensorWitness(sim);report=witness.wait(timeout=0)
            self.assertEqual(len(report),4)
            self.assertTrue(json.loads((Path(directory)/'sensor_preflight.json').read_text())['ready'])
            witness.close();self.assertEqual(len(node.removed),4)

    def test_missing_barometer_fails_without_any_command_interface(self):
        with tempfile.TemporaryDirectory() as directory:
            sim=SimpleNamespace(name='world',output=Path(directory),node=FakeNode(silent='air_pressure'))
            witness=SensorWitness(sim)
            with self.assertRaisesRegex(RuntimeError,'before PX4 launch'):
                witness.wait(timeout=0)
            self.assertEqual(json.loads((Path(directory)/'sensor_preflight.json').read_text())['missing'],['barometer'])
            witness.close()

    def test_frozen_stamps_do_not_establish_readiness(self):
        with tempfile.TemporaryDirectory() as directory:
            witness=SensorWitness(SimpleNamespace(name='world',output=Path(directory),node=FakeNode(frozen=True)))
            with self.assertRaises(RuntimeError):witness.wait(timeout=0)
            witness.close()


if __name__=='__main__':unittest.main()
