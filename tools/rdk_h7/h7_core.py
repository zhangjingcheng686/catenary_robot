"""H7 wire session and admission rules, independent of ROS and serial I/O."""
import math
import secrets
import struct
from .h7_protocol import Parser, encode, encode_session, encode_target, decode_feedback

NAMES = ('L1', 'L2', 'L3-C', 'L4-S', 'R1', 'R2', 'R3', 'R4-C', 'R5-S')
JOINTS = (0, 1, 4, 5, 6)
TOOLS = (2, 3, 7, 8)
# The command fields and the firmware's pi boundary both use float32.
WRIST_POSITION_LIMIT_RAD = struct.unpack('<f', struct.pack('<f', math.pi))[0]


class H7Link:
    def __init__(self, allow_targets=False):
        self.allow_targets = allow_targets
        self.parser = Parser()
        self.session_id = secrets.randbelow(0xffffffff) + 1
        self.confirmed = False
        self.feedback = None
        self.feedback_at = None
        self.sequence = 0
        self.target_sequence = 0
        self.pending = {}
        self.last_hello = self.last_heartbeat = float('-inf')
        self.compact_hello = None
        self.compact_confirmed = False
        self.rtt_ms = None
        self.rejected_targets = self.sent_targets = self.bad_frames = 0
        self.history = []

    def _request(self, cmd, now, compact=False):
        seq = self.sequence
        self.sequence = (seq + 1) & 0xffff
        self.pending[(cmd | 0x80, seq)] = now
        if cmd == 4:
            self.compact_hello = seq if compact else None
            return encode_session(seq, self.session_id, compact=compact)
        return encode(cmd, seq)

    def tick(self, now):
        self.pending = {k: v for k, v in self.pending.items() if now - v <= .5}
        if self.feedback_at is not None and now - self.feedback_at > .5:
            self.confirmed = False
            self.compact_confirmed = False
        out = []
        upgrade = (self.confirmed and not self.compact_confirmed and self.feedback is not None
                   and self.feedback['session_id'] == self.session_id
                   and self.feedback['session_valid'] and self.feedback['compact_feedback_supported'])
        if (not self.confirmed or upgrade) and now - self.last_hello >= .25:
            out.append(self._request(4, now, compact=upgrade))
            self.last_hello = now
        if now - self.last_heartbeat >= .1:
            out.append(self._request(3, now))
            self.last_heartbeat = now
        return out

    def feed(self, data, now):
        updates = []
        for cmd, seq, payload in self.parser.feed(data, now):
            try:
                if cmd == 2:
                    f = decode_feedback(payload)
                    f['have_snapshot'] = bool(payload[1] & 1)
                    f['control_fresh'] = bool(payload[1] & 2)
                    # A reboot/backwards local clock requires a fresh session.
                    if self.feedback is not None and ((f['uptime_ms'] - self.feedback['uptime_ms']) & 0xffffffff) >= 0x80000000:
                        self.session_id = secrets.randbelow(0xffffffff) + 1
                        self.confirmed = False
                        self.pending.clear()
                    if not f['session_valid'] or f['session_id'] != self.session_id:
                        self.confirmed = False
                        self.compact_confirmed = False
                    self.feedback, self.feedback_at = f, now
                    self.history.append((f, now))
                    self.history = self.history[-32:]
                    updates.append(f)
                elif cmd == 0x84 and len(payload) == 16 and (cmd, seq) in self.pending:
                    version, valid, mode, rc, sid, epoch, uptime = struct.unpack('<4B3I', payload)
                    if version == 2 and valid == 1 and sid == self.session_id:
                        self.confirmed = True
                        if seq == self.compact_hello:
                            self.compact_confirmed = True
                        self.pending.pop((cmd, seq))
                elif cmd == 0x83 and len(payload) == 4 and (cmd, seq) in self.pending:
                    self.rtt_ms = 1000 * (now - self.pending.pop((cmd, seq)))
            except (ValueError, struct.error):
                self.bad_frames += 1
        return updates

    def ready_reason(self, now):
        f = self.feedback
        if not self.confirmed or f is None or not f['session_valid'] or f['session_id'] != self.session_id:
            return 'SESSION'
        elapsed = 1000 * (now - self.feedback_at)
        if elapsed < 0 or elapsed > 100 or not f['control_fresh']:
            return 'FEEDBACK_OLD'
        if f['mode'] != 'RL' or not f['control_epoch'] or f['rc'] is not True:
            return 'MODE_OR_RC'
        if not f['rl_execution_connected'] or not f['have_snapshot'] or f['snapshot_age_ms'] + elapsed > 100:
            return 'SNAPSHOT'
        for m in f['motors']:
            if not m['valid'] or m['status'] != 1 or m['age_ms'] + elapsed > 100:
                return 'MOTOR_FEEDBACK'
        return 'READY'

    def target(self, values, now, generated_ms, session_id, epoch, reference_sequence):
        if not self.allow_targets:
            raise ValueError('target output disabled by enable_targets parameter')
        reason = self.ready_reason(now)
        if reason != 'READY':
            raise ValueError(reason)
        if session_id != self.session_id or epoch != self.feedback['control_epoch']:
            raise ValueError('target belongs to an old session or control epoch')
        reference = next(((f, at) for f, at in reversed(self.history)
                          if f['feedback_sequence'] == reference_sequence and
                          f['control_epoch'] == epoch and f['mode'] == 'RL'), None)
        if reference is None:
            raise ValueError('unknown reference snapshot')
        f, at = reference
        if (now-at)*1000 + f['snapshot_age_ms'] > 100 or any(
                not m['valid'] or m['status'] != 1 or m['age_ms']+(now-at)*1000 > 100
                for m in f['motors']):
            raise ValueError('reference snapshot is stale or invalid')
        if len(values) != 9 or not all(math.isfinite(v) for v in values):
            raise ValueError('nine finite targets required')
        for i in JOINTS:
            wrist = NAMES[i] in ('L2', 'R3')
            limit = WRIST_POSITION_LIMIT_RAD if wrist else math.radians(120)
            if abs(values[i]) > limit:
                raise ValueError(f'{NAMES[i]} position outside +/-{180 if wrist else 120} deg')
        for i in (2, 7):
            if values[i] not in (-1.0, 0.0, 1.0):
                raise ValueError(f'{NAMES[i]} requires -1, 0 or +1 for opening, stop or closing')
            if values[i] != 0.0 and self.feedback.get('claw_clamped') is None:
                raise ValueError('H7 firmware does not report RL claw confirmation')
        for i, limit in ((3, 1.5), (8, 1.5)):
            if abs(values[i]) > limit:
                raise ValueError(f'{NAMES[i]} torque outside +/-{limit} Nm')
        frame = encode_target(self.target_sequence, self.session_id, epoch,
                              generated_ms, reference_sequence, values)
        self.target_sequence = (self.target_sequence + 1) & 0xffff
        self.sent_targets += 1
        return frame


def extract_target(names, position, effort):
    """Named arrays prevent accidental reuse of the old simulation ordering."""
    if len(names) != 9 or len(set(names)) != 9 or set(names) != set(NAMES):
        raise ValueError('name must contain each physical motor name exactly once')
    if len(position) != 9 or len(effort) != 9:
        raise ValueError('position and effort must both have nine elements')
    indexes = {name: i for i, name in enumerate(names)}
    values = [float((position if i in JOINTS else effort)[indexes[name]])
              for i, name in enumerate(NAMES)]
    if not all(math.isfinite(v) for v in values):
        raise ValueError('nonfinite target')
    return values
