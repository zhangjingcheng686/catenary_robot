"""Offline checks only: no real serial device or motor commands."""
import math
import struct
import unittest
from .h7_core import H7Link, NAMES, extract_target
from .h7_protocol import Parser, encode, encode_session, encode_target


def feedback(sid, epoch=1, mode=1, status=1, seq=10, uptime=1000):
    p = bytearray(148)
    struct.pack_into('<4B5I', p, 0, 2, 23, mode, 1, uptime, seq, 0, sid, epoch)
    p[30] = 255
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
