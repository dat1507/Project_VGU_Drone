"""Read-only sensor subscribers for the installed PX4 gz_bridge x500 contract.

Keep streams subscribed before PX4 attaches; fail before launching PX4 if any
required Gazebo sensor is silent. No publishers, parameter writes or commands.
Topic suffixes match local PX4 src/modules/simulation/gz_bridge/GZBridge.cpp.
"""
import json
import threading
import time


class SensorWitness:
    def __init__(self,sim,model='pso_x500',streams=None):
        """``streams``: optional [(name, full topic, message class)]; default is the PX4 x500 set."""
        from gz.msgs10.imu_pb2 import IMU
        from gz.msgs10.magnetometer_pb2 import Magnetometer
        from gz.msgs10.fluid_pressure_pb2 import FluidPressure
        from gz.msgs10.navsat_pb2 import NavSat
        self.sim=sim;self.lock=threading.Lock();self.samples={};self.topics=[]
        base=f'/world/{sim.name}/model/{model}/link/base_link/sensor/'
        specs=[('imu','imu_sensor/imu',IMU),('magnetometer','magnetometer_sensor/magnetometer',Magnetometer),
               ('barometer','air_pressure_sensor/air_pressure',FluidPressure),('gps','navsat_sensor/navsat',NavSat)]
        specs=[(name,base+suffix,cls) for name,suffix,cls in specs] if streams is None else list(streams)
        for name,topic,cls in specs:
            self.samples[name]=dict(topic=topic,message=cls.DESCRIPTOR.full_name,count=0,first_stamp=None,last_stamp=None)
            def receive(msg,key=name):
                stamp=msg.header.stamp.sec+msg.header.stamp.nsec*1e-9
                with self.lock:
                    entry=self.samples[key];entry['count']+=1
                    if entry['first_stamp'] is None:entry['first_stamp']=stamp
                    entry['last_stamp']=stamp;entry['last_wall']=time.monotonic()
            if not sim.node.subscribe(cls,topic,receive):
                self.close();raise RuntimeError('Cannot subscribe to required Gazebo sensor: '+topic)
            self.topics.append(topic)

    def wait(self,timeout=15.):
        deadline=time.monotonic()+timeout
        while True:
            now=time.monotonic()
            with self.lock:report={k:dict(v) for k,v in self.samples.items()}
            missing=[k for k,v in report.items() if v['count']<2 or v['last_stamp']<=v['first_stamp'] or now-v.get('last_wall',0)>1.]
            ready=not missing
            if ready or now>=deadline:
                (self.sim.output/'sensor_preflight.json').write_text(json.dumps(dict(ready=ready,missing=missing,streams=report),indent=2))
                if missing:raise RuntimeError(f'Gazebo sensor preflight failed before PX4 launch: {missing}; inspect sensor_preflight.json')
                print('Gazebo sensor preflight PASS: advancing '+', '.join(report),flush=True)
                return report
            time.sleep(.05)

    def close(self):
        for topic in self.topics:self.sim.node.unsubscribe(topic)
        self.topics.clear()
