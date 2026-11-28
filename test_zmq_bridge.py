from binascii import crc_hqx
import struct
import unittest

from zmq_bridge import (
    FRAME,
    HEADER,
    LOG,
    REORDER_NS,
    SESSION,
    SESSION_READY,
    FrameReorder,
    TerminalStatus,
    UsbStream,
)


def encode_record(kind, bus, boot, sequence, timestamp, body=b''):
    raw = HEADER.pack(1, kind, bus, 0, boot, sequence, timestamp) + body
    raw += struct.pack('<H', crc_hqx(raw, 0xffff))
    blocks = raw.split(b'\0')
    return b'\0' + b''.join(bytes([len(block) + 1]) + block for block in blocks) + b'\0'


class FrameReorderTest(unittest.TestCase):
    def test_each_frame_waits_and_equal_timestamps_are_forwarded(self):
        reorder = FrameReorder()
        first = (1_000_000, 0, 0x101, b'a')
        tied = (1_000_000, 1, 0x102, b'b')
        newer = (41_000_000, 1, 0x103, b'c')
        reorder.push(first, 0)
        reorder.push(tied, 1)
        reorder.push(newer, 1)

        self.assertEqual(list(reorder.ready(REORDER_NS - 1)), [])
        self.assertEqual(list(reorder.ready(REORDER_NS)), [first])
        self.assertEqual(list(reorder.ready(REORDER_NS + 1)), [(1_000_001, *tied[1:]), newer])
        self.assertEqual(reorder.late_dropped, 0)

    def test_late_frame_is_dropped_without_creating_a_usb_sequence_gap(self):
        stream = UsbStream()
        reorder = FrameReorder()

        def receive(seq, timestamp, arrival):
            reorder.push(stream.accept((FRAME, 0, 1, seq, timestamp, (0x101, b'a'))), arrival)
            return list(reorder.ready(arrival + REORDER_NS))

        self.assertEqual(receive(1, 10_000, 0), [(10_000_000, 0, 0x101, b'a')])
        self.assertEqual(receive(2, 9_995, 2 * REORDER_NS), [])
        self.assertEqual(receive(3, 10_001, 4 * REORDER_NS), [(10_001_000, 0, 0x101, b'a')])
        self.assertEqual(reorder.late_dropped, 1)
        self.assertEqual(stream.gaps, [0, 0])
        status = TerminalStatus(stream, reorder, enabled=False)
        self.assertIn('Late Frames Dropped: 1', status._metric_groups()[-1])


class UsbStreamUpgradeTest(unittest.TestCase):
    def test_plain_text_before_session_ready_does_not_count_as_invalid(self):
        stream = UsbStream()
        logs = []
        plain = b'I (123) main: DashKit firmware starting...\r\n' * 10
        ready = encode_record(SESSION, 0, 0x12345678, 0, stream.session_id, bytes([SESSION_READY]))
        log_record = encode_record(LOG, 0, 0x12345678, 0, 500, b'I (500) main: ready\n')
        frame_record = encode_record(FRAME, 0, 0x12345678, 1, 1000, struct.pack('<IB', 0x123, 2) + b'\xaa\xbb')

        frames = list(stream.feed(plain + ready + log_record + frame_record, logs.append))
        self.assertTrue(stream.session_ready)
        self.assertEqual(stream.invalid, 0)
        self.assertEqual(logs, ['I (500) main: ready\n'])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][1:], (0, 0x123, b'\xaa\xbb'))

        # Corrupt data after the session is active still increments invalid.
        list(stream.feed(b'not-a-valid-frame\0', logs.append))
        self.assertEqual(stream.invalid, 1)


if __name__ == '__main__':
    unittest.main()
