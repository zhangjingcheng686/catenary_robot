"""Offline checks only: no real serial device or motor commands."""
import math
import struct
import unittest
from .h7_core import H7Link, NAMES, extract_target
from .h7_protocol import Parser, decode_feedback, encode, encode_session, encode_target


def feedback(sid, epoch=1, mode=1, status=1, seq=10, uptime=1000, claw_state=0x20):
    p = bytearray(148)
    struct.pack_into('<4B5I', p, 0, 2, 23, mode, 1, uptime, seq, 0, sid, epoch)
    p[30] = 255
    p[39] = claw_state
    for i in range(9):
        struct.pack_into('<ffHBB', p, 40+12*i, .1*i, .05, 0, status, 1)
    return encode(2, 1, p)


def ready(enabled=True):
    link = H7Link(enabled)
    requests = link.tick(1)
    hello = Parser().feed(requests[0], 1)[0]
    ack = encode(0x84, hello[1], struct.pack('<4B3I', 2, 1, 1, 1, link.session_id, 1, 1000))
    link.feed(ack + feedback(link.session_id), 1)
    assert link.confirmed
    return link


class Tests(unittest.TestCase):
    def test_compact_negotiation_preserves_legacy_session(self):
        link = ready()
        self.assertFalse(any(cmd == 4 for cmd, _, _ in Parser().feed(b''.join(link.tick(1.25)), 1.25)))

        _, _, legacy = Parser().feed(feedback(link.session_id), 1)[0]
        advertised = bytearray(legacy)
        advertised[1] |= 0x20
        link.feed(encode(2, 1, advertised), 1.26)
        upgrade = Parser().feed(b''.join(link.tick(1.26)), 1.26)
        [(_, seq, payload)] = [entry for entry in upgrade if entry[0] == 4]
        self.assertEqual(payload, struct.pack('<BB2xI', 2, 1, link.session_id))
        ack = encode(0x84, seq, struct.pack('<4B3I', 2, 1, 1, 1, link.session_id, 1, 1000))
        link.feed(ack, 1.27)
        self.assertTrue(link.confirmed and link.compact_confirmed)
        self.assertFalse(any(cmd == 4 for cmd, _, _ in Parser().feed(b''.join(link.tick(1.52)), 1.52)))

    def test_claw_confirmation_with_legacy_and_stale_feedback(self):
        _, _, payload = Parser().feed(feedback(123, claw_state=0x21), 1)[0]
        self.assertEqual(decode_feedback(payload)['claw_clamped'], {'left': 1, 'right': 0})
        self.assertIsNone(decode_feedback(payload)['jaw_state'])
        extended = payload + bytes([4 | (2 << 3)])
        self.assertEqual(decode_feedback(extended)['jaw_state'], {'left': 'CLOSED', 'right': 'OPEN'})
        right = bytearray(payload)
        right[39] = 0x22
        self.assertEqual(decode_feedback(right)['claw_clamped'], {'left': 0, 'right': 1})
        stale = bytearray(payload)
        stale[1] &= ~2
        self.assertIsNone(decode_feedback(stale)['claw_clamped'])
        no_session = bytearray(payload)
        no_session[1] &= ~16
        self.assertIsNone(decode_feedback(no_session)['claw_clamped'])
        for mode, flag in ((1, 0), (1, 0x41), (1, 0x9C), (0, 0x21), (2, 0x21)):
            _, _, data = Parser().feed(feedback(123, mode=mode, claw_state=flag), 1)[0]
            self.assertIsNone(decode_feedback(data)['claw_clamped'])

    def test_claw_requests_require_compatible_firmware(self):
        link = ready()
        link.feed(feedback(link.session_id, claw_state=0), 1.005)
        values = [0.0] * 9
        values[2] = 1.0
        with self.assertRaisesRegex(ValueError, 'H7 firmware'):
            link.target(values, 1.01, 1010, link.session_id, 1, 10)
        self.assertEqual(link.sent_targets, 0)
        values[2] = 0.0
        link.target(values, 1.01, 1010, link.session_id, 1, 10)

    def test_golden(self):
        self.assertEqual(encode(3, 1).hex(), 'a55a03010000009315f6da0d0a')
        self.assertEqual(encode_session(1, 123).hex(), 'a55a0401000800020000007b000000a224fa610d0a')

    def test_stream_crc_and_timeout(self):
        good = encode(3, 1)
        p = Parser()
        self.assertEqual(p.feed(good[:3], 1), [])
        self.assertEqual(p.feed(good[3:]+good, 1.01), [(3, 1, b''), (3, 1, b'')])
        bad = bytearray(good); bad[7] ^= 1
        self.assertEqual(p.feed(b'noise'+bad+good, 1.02), [(3, 1, b'')])
        self.assertEqual(p.crc_errors, 1)
        p.feed(good[:5], 2)
        self.assertEqual(p.feed(good, 2.2), [(3, 1, b'')])

    def test_heartbeat_echo(self):
        link = H7Link()
        heartbeat = Parser().feed(link.tick(1)[1], 1)[0]
        link.feed(encode(0x83, heartbeat[1], struct.pack('<I', 1)), 1.01)
        self.assertAlmostEqual(link.rtt_ms, 10)
        self.assertFalse(link.confirmed)

    def test_default_blocks_target(self):
        link = ready(False)
        with self.assertRaises(ValueError):
            link.target([0]*9, 1.01, 1010, link.session_id, 1, 10)
        self.assertEqual(link.sent_targets, 0)

    def test_target_wire_and_wrap(self):
        link = ready()
        values = [.1,.2,1.,.5,.3,.4,.5,-1.,-.5]
        link.target_sequence = 65535
        for seq in (65535, 0):
            raw = link.target(values, 1.01, 1010, link.session_id, 1, 10)
            frame = Parser().feed(raw, 1)[0]
            self.assertEqual(frame[:2], (1, seq))
            self.assertEqual(len(raw), 69)
            self.assertEqual(raw, encode_target(seq, link.session_id, 1, 1010, 10, values))

    def test_reject_cases(self):
        for case in ('old', 'mode', 'epoch', 'session', 'reference', 'invalid_ref', 'disabled', 'nan', 'position', 'claw', 'screw'):
            with self.subTest(case=case):
                link = ready()
                values = [0.]*9
                now, sid, epoch, ref = 1.01, link.session_id, 1, 10
                if case=='old': now=1.2
                if case=='mode': link.feed(feedback(sid, mode=2), 1.005)
                if case=='epoch': epoch=2
                if case=='session': sid^=1
                if case=='reference': ref=11
                if case=='invalid_ref':
                    link.history[0][0]['motors'][0]['valid']=False
                if case=='disabled': link.feed(feedback(sid,status=0), 1.005)
                if case=='nan': values[0]=math.nan
                if case=='position': values[4]=math.pi
                if case=='claw': values[2]=13
                if case=='screw': values[3]=2
                with self.assertRaises(ValueError):
                    link.target(values,now,1010,sid,epoch,ref)

    def test_wrist_position_limits(self):
        limit = struct.unpack('<f', struct.pack('<f', math.pi))[0]
        for index in (1, 6):
            for sign in (-1, 1):
                with self.subTest(motor=NAMES[index], sign=sign):
                    link = ready()
                    values = [0.0] * 9
                    values[index] = sign * limit
                    link.target(values, 1.01, 1010, link.session_id, 1, 10)
                    values[index] = sign * math.radians(180.01)
                    with self.assertRaisesRegex(ValueError, r'outside \+/-180 deg'):
                        link.target(values, 1.01, 1010, link.session_id, 1, 10)

    def test_session_expire_and_reboot(self):
        link=ready()
        self.assertTrue(any(Parser().feed(x,2)[0][0]==4 for x in link.tick(2)))
        link=ready(); old=link.session_id
        link.feed(feedback(old,uptime=1),1.1)
        self.assertFalse(link.confirmed)
        self.assertNotEqual(link.session_id,old)

    def test_motor_order(self):
        values=extract_target(list(reversed(NAMES)),list(range(9)),list(range(10,19)))
        self.assertEqual(values,[8,7,16,15,4,3,2,11,10])
        with self.assertRaises(ValueError): extract_target(['x']*9,[0]*9,[0]*9)


if __name__ == '__main__':
    unittest.main()
