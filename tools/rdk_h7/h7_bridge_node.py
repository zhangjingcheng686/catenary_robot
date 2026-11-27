"""Real H7 binary UART bridge. No motor commands unless explicitly enabled."""
import json
import math
import time
from .h7_core import H7Link, NAMES

# Base the test on MotorControl.c's init_angles, with R2 set to 60 degrees.
# L3-C, L4-S, R4-C and R5-S receive zero torque (N·m).
INITIAL_POSE_TARGET = (math.pi / 2, -math.pi / 2, 0.0, 0.0,
                       0.0, math.pi / 3, math.pi / 2, 0.0, 0.0)
INITIAL_POSE_PERIOD_S = 0.05


def main(args=None):
    import rclpy
    import serial
    from rclpy.node import Node
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from jcw_h7_interfaces.msg import H7Target

    class Bridge(Node):
        def __init__(self):
            super().__init__('h7_bridge')
            self.path = self.declare_parameter('port', '').value
            self.baud = self.declare_parameter('baud', 115200).value
            enable_targets = self.declare_parameter('enable_targets', False).value
            self.initial_pose_test = self.declare_parameter('initial_pose_test', False).value
            self.enabled = enable_targets or self.initial_pose_test
            if not self.path:
                raise ValueError('set port:=/dev/ttyUSB0 or the actual wired UART')
            self.port = None
            self.link = H7Link(self.enabled)
            self.last_open = self.last_diagnostic = float('-inf')
            self.last_initial_pose = float('-inf')
            self.last_target_stamp = None
            self.last_rejection = ''
            self.io_error = ''
            self.rx_bytes = self.tx_bytes = 0
            self.state_pub = self.create_publisher(JointState, '/h7/joint_states', 1)
            self.feedback_pub = self.create_publisher(String, '/h7/feedback', 1)
            self.status_pub = self.create_publisher(String, '/h7/status', 1)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            if not self.initial_pose_test:
                self.create_subscription(H7Target, '/h7/target', self.target, qos)
            self.create_timer(.005, self.poll)
            self.get_logger().info(
                f'H7 UART {self.path} {self.baud} 8N1; '
                f'enable_targets={self.enabled}, initial_pose_test={self.initial_pose_test}')

        def disconnect(self, exc):
            self.io_error = str(exc)
            if self.port is not None:
                self.port.close()
            self.port = None
            self.link = H7Link(self.enabled)
            self.last_target_stamp = None
            self.get_logger().error('UART closed: ' + self.io_error)

        def send(self, frame):
            if self.port is None:
                raise OSError('UART not connected')
            if self.port.write(frame) != len(frame):
                raise OSError('partial UART write; reconnect required')
            self.tx_bytes += len(frame)

        def target(self, msg):
            try:
                if not self.enabled:
                    raise ValueError('enable_targets=false')
                if msg.header.frame_id != 'h7_motor_coordinates':
                    raise ValueError('frame_id must be h7_motor_coordinates; calibrate upstream')
                stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
                age = self.get_clock().now().nanoseconds - stamp
                if stamp <= 0 or age < -20000000 or age > 100000000:
                    raise ValueError('ROS target stamp must be fresh (<=100ms, future tolerance 20ms)')
                if self.last_target_stamp is not None and stamp <= self.last_target_stamp:
                    raise ValueError('duplicate or backwards ROS target stamp')
                # Never retain a target to retry after reconnect/mode change.
                self.last_target_stamp = stamp
                values = list(msg.targets)
                now = time.monotonic()
                generation_age = ((int(now*1000) & 0xffffffff) - msg.generated_time_ms) & 0xffffffff
                if generation_age > 100:
                    raise ValueError('generated_time_ms must use this RDK monotonic clock and be <=100ms old')
                self.send(self.link.target(values, now, msg.generated_time_ms,
                                          msg.session_id, msg.control_epoch, msg.reference_sequence))
                self.last_rejection = ''
            except (ValueError, OverflowError) as exc:
                self.link.rejected_targets += 1
                self.last_rejection = str(exc)
            except (OSError, serial.SerialException) as exc:
                self.disconnect(exc)

        def send_initial_pose(self, now):
            if now - self.last_initial_pose < INITIAL_POSE_PERIOD_S:
                return
            if self.link.ready_reason(now) != 'READY':
                return
            feedback = self.link.feedback
            try:
                frame = self.link.target(INITIAL_POSE_TARGET, now, int(now * 1000) & 0xffffffff,
                                         feedback['session_id'], feedback['control_epoch'],
                                         feedback['feedback_sequence'])
            except ValueError as exc:
                self.link.rejected_targets += 1
                self.last_rejection = str(exc)
                return
            self.send(frame)
            self.last_initial_pose = now
            self.last_rejection = ''

        def poll(self):
            now = time.monotonic()
            try:
                if self.port is None and now - self.last_open >= 1:
                    self.last_open = now
                    self.port = serial.Serial(self.path, self.baud, timeout=0, write_timeout=.02,
                                              exclusive=True, rtscts=False, dsrdtr=False)
                    self.io_error = ''
                if self.port is not None:
                    # Consume RX before selecting a reference or scheduling requests.
                    data = self.port.read(min(self.port.in_waiting, 2048))
                    self.rx_bytes += len(data)
                    for f in self.link.feed(data, now):
                        out = String()
                        out.data = json.dumps(f, allow_nan=False)
                        self.feedback_pub.publish(out)
                        joints = JointState()
                        joints.header.stamp = self.get_clock().now().to_msg()
                        joints.header.frame_id = 'h7_motor_coordinates'
                        joints.name = list(NAMES)
                        joints.position = [m['position_rad'] if m['valid'] else math.nan for m in f['motors']]
                        joints.effort = [m['torque_nm'] if m['valid'] else math.nan for m in f['motors']]
                        # No velocity is reported by H7. Do not fabricate zeros.
                        self.state_pub.publish(joints)
                    for frame in self.link.tick(now):
                        self.send(frame)
                    if self.initial_pose_test:
                        self.send_initial_pose(now)
            except (OSError, serial.SerialException) as exc:
                self.disconnect(exc)
            if now - self.last_diagnostic >= .5:
                self.last_diagnostic = now
                status = dict(port=self.path, connected=self.port is not None,
                    enable_targets=self.enabled, session_id=self.link.session_id,
                    initial_pose_test=self.initial_pose_test,
                    rx_bytes=self.rx_bytes, tx_bytes=self.tx_bytes,
                    session_confirmed=self.link.confirmed, readiness=self.link.ready_reason(now),
                    feedback_age_ms=None if self.link.feedback_at is None else int(1000*(now-self.link.feedback_at)),
                    heartbeat_rtt_ms=self.link.rtt_ms, targets_sent=self.link.sent_targets,
                    targets_rejected=self.link.rejected_targets, last_target_rejection=self.last_rejection,
                    crc_errors=self.link.parser.crc_errors, format_errors=self.link.parser.format_errors,
                    payload_errors=self.link.bad_frames, io_error=self.io_error,
                    timestamp='ROS header is receive time; H7 and RDK clocks are not synchronized')
                out = String()
                out.data = json.dumps(status, allow_nan=False)
                self.status_pub.publish(out)

    rclpy.init(args=args)
    node = None
    try:
        node = Bridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if node.port is not None:
                node.port.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
