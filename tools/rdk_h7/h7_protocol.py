"""H7 link probe: receive feedback and send heartbeats; never send motor targets.

Requires pyserial only when --port is used. Codec functions use the standard library.
"""
import argparse
import json
import math
import struct
import time
import zlib

HEADER = b'\xa5\x5a'
TAIL = b'\r\n'
MAX_PAYLOAD = 256
MOTOR_NAMES = ('L1', 'L2', 'L3-C', 'L4-S', 'R1', 'R2', 'R3', 'R4-C', 'R5-S')


def encode(command, sequence, payload=b''):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError('payload exceeds 256 bytes')
    prefix = HEADER + struct.pack('<BHH', command, sequence & 0xffff, len(payload)) + payload
    return prefix + struct.pack('<I', zlib.crc32(prefix)) + TAIL


class Parser:
    def __init__(self):
        self.buffer = bytearray()
        self.last_byte = 0.0
        self.crc_errors = 0
        self.format_errors = 0
        self.partial_timeouts = 0

    def _parse(self):
        frames = []
        while self.buffer:
            if self.buffer[0] != HEADER[0] or (len(self.buffer) >= 2 and self.buffer[:2] != HEADER):
                del self.buffer[0]
                continue
            if len(self.buffer) < 7:
                break
            command, sequence, size = struct.unpack_from('<BHH', self.buffer, 2)
            if size > MAX_PAYLOAD:
                self.format_errors += 1
                del self.buffer[0]
                continue
            total = size + 13
            if len(self.buffer) < total:
                break
            if self.buffer[total - 2:total] != TAIL:
                self.format_errors += 1
                del self.buffer[0]
                continue
            if struct.unpack_from('<I', self.buffer, 7 + size)[0] != zlib.crc32(self.buffer[:7 + size]):
                self.crc_errors += 1
                del self.buffer[0]
                continue
            frames.append((command, sequence, bytes(self.buffer[7:7 + size])))
            del self.buffer[:total]
        return frames

    def feed(self, data, now=None):
        now = time.monotonic() if now is None else now
        frames = []
        if self.buffer and now - self.last_byte > 0.1:
            self.partial_timeouts += 1
            while self.buffer:
                del self.buffer[0]
                frames.extend(self._parse())
        # Limit retained memory even when fed a large, noisy read.
        for byte in data:
            self.buffer.append(byte)
            self.last_byte = now
            frames.extend(self._parse())
        return frames


def encode_session(sequence, session_id, compact=False):
    if not 0 < session_id <= 0xffffffff:
        raise ValueError('session ID must be nonzero uint32')
    return encode(0x04, sequence, struct.pack('<BB2xI', 2, int(compact), session_id))


def encode_target(sequence, session_id, control_epoch, generated_ms, reference_sequence, targets):
    if len(targets) != 9 or not all(math.isfinite(value) for value in targets):
        raise ValueError('nine finite targets are required')
    payload = struct.pack('<B3x4I9f', 2, session_id, control_epoch, generated_ms & 0xffffffff,
                          reference_sequence, *targets)
    return encode(0x01, sequence, payload)


def decode_feedback(payload):
    if len(payload) not in (143, 148, 149) or payload[0] != 2:
        raise ValueError('unsupported feedback schema; new firmware requires schema 2')
    compact = len(payload) == 143
    if compact:
        version, flags = payload[:2]
        mode = (flags >> 5) & 3
        rc = (flags >> 7) if flags & 2 else 255
        uptime, snapshot_seq, snapshot_age, session_id, epoch = struct.unpack_from('<5I', payload, 2)
        observed_seq, applied_seq, result_flags, reason, rejected_motor = struct.unpack_from('<HH3B', payload, 22)
        generated_ms, claw_state = struct.unpack_from('<IB', payload, 29)
        target_status = command_age = link_rejection = None
        motor_offset = 34
    else:
        version, flags, mode, rc, uptime, snapshot_seq, snapshot_age, session_id, epoch = struct.unpack_from('<4B5I', payload)
        observed_seq, applied_seq, result_flags, reason, rejected_motor, target_status = struct.unpack_from('<HH4B', payload, 24)
        generated_ms, command_age, link_rejection, claw_state = struct.unpack_from('<IHBB', payload, 32)
        motor_offset = 40
    claw_clamped = None
    jaw_state = None
    if mode == 1 and rc == 1 and (flags & 0x12) == 0x12 and (claw_state & 0x20):
        claw_clamped = {'left': claw_state & 1, 'right': (claw_state >> 1) & 1}
        if len(payload) != 148:
            labels = ('UNKNOWN', 'OPENING', 'OPEN', 'CLOSING', 'CLOSED', 'FAULT', 'UNKNOWN', 'UNKNOWN')
            jaw_state = {'left': labels[payload[-1] & 7], 'right': labels[(payload[-1] >> 3) & 7]}
    motors = []
    for index, name in enumerate(MOTOR_NAMES):
        position, torque, age, state, valid = struct.unpack_from('<ffHBB', payload, motor_offset + 12 * index)
        usable = bool(valid) and math.isfinite(position) and math.isfinite(torque)
        motors.append({'name': name, 'position_rad': position if usable else None,
                       'torque_nm': torque if usable else None, 'age_ms': age,
                       'status': state, 'valid': usable})
    return {'schema': version, 'mode': {0: 'HOME', 1: 'RL', 2: 'TEACH'}.get(mode, 'UNKNOWN'),
            'rc': None if rc == 255 else bool(rc), 'uptime_ms': uptime,
            'feedback_sequence': snapshot_seq, 'snapshot_age_ms': snapshot_age,
            'session_id': session_id, 'session_valid': bool(flags & 16), 'control_epoch': epoch,
            'rl_execution_connected': bool(flags & 4),
            'observed_target_sequence': observed_seq if flags & 8 else None,
            'adopted_target_sequence': applied_seq if result_flags & 2 else None,
            'control_received_target': bool(result_flags & 1), 'control_reason': reason,
            'rejected_motor': rejected_motor, 'target_status': target_status,
            'target_generated_ms': generated_ms, 'command_age_ms': command_age,
            'link_rejection': link_rejection, 'claw_clamped': claw_clamped, 'jaw_state': jaw_state,
            'compact_feedback': compact, 'compact_feedback_supported': compact or bool(flags & 0x20),
            'motors': motors}


class FeedbackSequenceTracker:
    """Count gaps in 0x02 frames; rebase on a backwards H7 clock."""
    def __init__(self):
        self.last_sequence = self.last_uptime = None
        self.forward_frames = self.missing = self.duplicate_or_old = self.baseline_resets = 0

    def observe(self, sequence, uptime):
        if self.last_uptime is not None and ((uptime - self.last_uptime) & 0xffffffff) >= 0x80000000:
            self.baseline_resets += 1
            self.last_sequence = None
        if self.last_sequence is not None:
            delta = (sequence - self.last_sequence) & 0xffff
            if delta == 0 or delta >= 0x8000:
                self.duplicate_or_old += 1
                return
            self.missing += delta - 1
        self.forward_frames += 1
        self.last_sequence, self.last_uptime = sequence, uptime


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--port', required=True, help='actual serial device, e.g. COM8 or /dev/ttyUSB0')
    cli.add_argument('--baud', type=int, default=115200)
    cli.add_argument('--duration', type=float, default=10.0)
    args = cli.parse_args()
    if args.duration <= 0:
        cli.error('--duration must be positive')
    try:
        import serial
    except ImportError:
        cli.error('pyserial is required: python -m pip install pyserial')
    parser = Parser()
    feedback_tracker = FeedbackSequenceTracker()
    start = time.monotonic()
    next_heartbeat = next_print = start
    sequence = received = replies = rejected_replies = 0
    pending = {}
    # UART defaults are 8N1, no RTS/CTS; opening a real port is explicit via --port.
    with serial.Serial(args.port, args.baud, timeout=0.01, write_timeout=0.2) as port:
        while time.monotonic() - start < args.duration:
            now = time.monotonic()
            if now >= next_heartbeat:
                port.write(encode(0x03, sequence))
                pending[sequence] = now
                sequence = (sequence + 1) & 0xffff
                next_heartbeat = now + 0.1
            pending = {seq: sent for seq, sent in pending.items() if now - sent <= 0.5}
            for command, seq, payload in parser.feed(port.read(512)):
                if command == 0x83 and len(payload) == 4:
                    if seq in pending:
                        replies += 1
                        del pending[seq]
                    else:
                        rejected_replies += 1
                elif command == 0x02:
                    feedback = decode_feedback(payload)
                    feedback_tracker.observe(seq, feedback['uptime_ms'])
                    received += 1
                    if now >= next_print:
                        print(json.dumps(feedback, ensure_ascii=False, allow_nan=False), flush=True)
                        next_print = now + 1.0
    print(json.dumps({'feedback_frames': received, 'matched_heartbeat_replies': replies,
                      'estimated_missing_feedback': feedback_tracker.missing,
                      'duplicate_or_old_feedback': feedback_tracker.duplicate_or_old,
                      'feedback_baseline_resets': feedback_tracker.baseline_resets,
                      'unexpected_heartbeat_replies': rejected_replies,
                      'crc_errors': parser.crc_errors, 'format_errors': parser.format_errors,
                      'partial_timeouts': parser.partial_timeouts,
                      'motor_targets_sent': 0}))


if __name__ == '__main__':
    main()
