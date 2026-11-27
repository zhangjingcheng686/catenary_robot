"""Run on RDK with ROS sourced. PTY only; never opens a physical UART."""
import json
import math
import os
import pty
import select
import signal
import struct
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from jcw_h7_interfaces.msg import H7Target
from jcw_link_v2.h7_protocol import Parser, encode


def run(enabled, initial_pose=False):
    master, slave = pty.openpty()
    path = os.ttyname(slave)
    assert path.startswith('/dev/pts/')
    log = tempfile.TemporaryFile(mode='w+')
    process = subprocess.Popen([sys.executable, '-c',
        'from jcw_link_v2.h7_bridge_node import main; main()', '--ros-args',
        '-p', 'port:='+path, '-p', 'enable_targets:='+str(enabled).lower(),
        '-p', 'initial_pose_test:='+str(initial_pose).lower()],
        stdout=log, stderr=subprocess.STDOUT)
    observer = Node('h7_pty_verifier')
    received = dict(status=None, feedback=None, joints=None)
    for topic, cls, key in (('/h7/status',String,'status'),('/h7/feedback',String,'feedback'),
                            ('/h7/joint_states',JointState,'joints')):
        observer.create_subscription(cls,topic,
            lambda msg,key=key: received.__setitem__(key,msg if key=='joints' else json.loads(msg.data)),10)
    publisher = observer.create_publisher(H7Target,'/h7/target',1)
    parser = Parser()
    session = 0
    commands = []
    sequence = 0
    permitted_references = set()
    initial_pose_times = []
    last_send = 0
    target_sent = invalid_sent = mode_sent = False
    mode = 1
    start = time.monotonic()
    try:
        while time.monotonic()-start < 7:
            assert process.poll() is None, 'bridge exited early'
            now = time.monotonic()
            if select.select([master],[],[],.003)[0]:
                for cmd, seq, p in parser.feed(os.read(master,4096)):
                    commands.append(cmd)
                    if cmd==4:
                        assert len(p)==8 and p[0]==2
                        session=struct.unpack_from('<I',p,4)[0]
                        os.write(master,encode(0x84,seq,struct.pack('<4B3I',2,1,mode,1,session,7,1000)))
                    elif cmd==3:
                        os.write(master,encode(0x83,seq,struct.pack('<I',1000)))
                    elif cmd==1:
                        assert (enabled or initial_pose) and len(p)==56
                        assert struct.unpack_from('<II',p,4)==(session,7)
                        values = struct.unpack_from('<9f', p, 20)
                        if initial_pose:
                            assert struct.unpack_from('<I', p, 16)[0] in permitted_references
                            expected = (90, -90, 0, 0, 0, 60, 90, 0, 0)
                            assert all(math.isclose(value, math.radians(angle), abs_tol=1e-6)
                                       for value, angle in zip(values, expected))
                            initial_pose_times.append(now - start)
                        else:
                            assert values == (0.,) * 9
            elapsed = now - start
            motor_status = 1
            if initial_pose:
                mode = 0 if elapsed < 1.5 else 2 if elapsed >= 6 else 1
                motor_status = 0 if 1.5 <= elapsed < 2.5 else 1
            if now-last_send >= .02 and not (initial_pose and 4 <= elapsed < 5):
                last_send=now
                payload=bytearray(148)
                struct.pack_into('<4B5I',payload,0,2,7+(16 if session else 0),mode,1,
                                 int((now-start)*1000),sequence,0,session,7)
                payload[30]=255
                for i in range(9):
                    struct.pack_into('<ffHBB',payload,40+12*i,i*.1,.05,0,motor_status,1)
                if initial_pose and mode == 1 and motor_status == 1:
                    permitted_references.add(sequence)
                os.write(master,encode(2,sequence,payload))
                sequence+=1
            rclpy.spin_once(observer,timeout_sec=0)
            status,f=received['status'],received['feedback']
            if f and status and status['session_confirmed'] and now-start>2:
                msg=H7Target()
                msg.header.stamp=observer.get_clock().now().to_msg()
                msg.header.frame_id='h7_motor_coordinates'
                msg.session_id=f['session_id']; msg.control_epoch=f['control_epoch']
                msg.reference_sequence=f['feedback_sequence']
                msg.generated_time_ms=int(now*1000)&0xffffffff
                msg.targets=[0.]*9
                if not target_sent:
                    publisher.publish(msg); target_sent=True
                elif enabled and 1 in commands and not invalid_sent:
                    msg.targets[3]=2.
                    publisher.publish(msg); invalid_sent=True
                elif enabled and invalid_sent and now-start>4:
                    mode=2
                    if now-start>5 and not mode_sent:
                        publisher.publish(msg); mode_sent=True
        assert received['joints'] is not None
        assert len(received['joints'].position)==9 and not received['joints'].velocity
        assert received['feedback']['session_valid']
        assert received['status']['heartbeat_rtt_ms'] is not None
        assert 3 in commands and 4 in commands
        if initial_pose:
            assert len(initial_pose_times) >= 20
            assert all(2.5 <= t <= 4.2 or 5 <= t <= 6.15 for t in initial_pose_times)
            assert received['status']['initial_pose_test']
            assert received['status']['readiness'] == 'MODE_OR_RC'
        elif enabled:
            assert commands.count(1)==1, commands
            assert received['status']['targets_rejected']>=2
        else:
            assert 1 not in commands and received['status']['targets_rejected']>=1
        print(f'ROS PTY PASS enable_targets={enabled}, initial_pose_test={initial_pose}; '
              f'target frames={commands.count(1)}; feedback received')
    finally:
        process.send_signal(signal.SIGINT)
        try: process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill(); process.wait()
        observer.destroy_node()
        os.close(master); os.close(slave)
        log.seek(0)
        if process.returncode not in (0,-signal.SIGINT):
            print(log.read())
        log.close()


if __name__=='__main__':
    rclpy.init()
    try:
        run(False)
        run(True)
        run(False, initial_pose=True)
    finally:
        rclpy.shutdown()
