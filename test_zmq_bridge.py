from binascii import crc_hqx
import struct
import unittest

from zmq_bridge import (
    FRAME,
    HEADER,
    IDLE_FLUSH_NS,
    LOG,
    REORDER_NS,
    SESSION,
    SESSION_READY,
    FrameReorder,
    TerminalStatus,
    UsbStream,
    read_usb_chunk,
)


def encode_record(kind, bus, boot, sequence, timestamp, body=b''):
    raw = HEADER.pack(1, kind, bus, 0, boot, sequence, timestamp) + body
    raw += struct.pack('<H', crc_hqx(raw, 0xffff))
    blocks = raw.split(b'\0')
    return b'\0' + b''.join(bytes([len(block) + 1]) + block for block in blocks) + b'\0'


class FrameReorderTest(unittest.TestCase):
    def test_watermark_reorders_and_equal_timestamps_are_forwarded(self):
        reorder = FrameReorder()
        first = (1_000_000, 0, 0x101, b'a')
        tied = (1_000_000, 1, 0x102, b'b')
        within = (1_000_000 + REORDER_NS - 1, 1, 0x103, b'c')
        advance = (1_000_000 + REORDER_NS, 1, 0x104, b'd')
        reorder.push(first, 0)
        reorder.push(tied, 1)
        reorder.push(within, 2)

        # Still inside the 10 ms device-time window and before idle flush.
        self.assertEqual(list(reorder.ready(IDLE_FLUSH_NS - 1)), [])

        # Advancing device time by REORDER_NS releases both 1 ms frames in order.
        reorder.push(advance, 3)
        self.assertEqual(list(reorder.ready(3)), [first, (1_000_001, *tied[1:])])

        # Remaining frames flush once the bus goes quiet for IDLE_FLUSH_NS.
        self.assertEqual(list(reorder.ready(3 + IDLE_FLUSH_NS - 1)), [])
        self.assertEqual(list(reorder.ready(3 + IDLE_FLUSH_NS)), [within, advance])
        self.assertEqual(reorder.late_dropped, 0)

    def test_host_stall_within_idle_window_does_not_drop_delayed_batch(self):
        reorder = FrameReorder()
        ahead = (10_000_000, 1, 0x201, b'a')
        older = (9_000_000, 0, 0x202, b'b')
        next_frame = (20_000_000, 0, 0x203, b'c')

        reorder.push(ahead, 0)
        # 25 ms host/USB pause (> REORDER_NS, < IDLE_FLUSH_NS) must not flush ahead early.
        self.assertEqual(list(reorder.ready(25_000_000)), [])
        reorder.push(older, 25_000_000)
        reorder.push(next_frame, 25_000_000)
        self.assertEqual(list(reorder.ready(25_000_000)), [older, ahead])
        self.assertEqual(reorder.late_dropped, 0)

    def test_late_frame_is_dropped_without_creating_a_usb_sequence_gap(self):
        stream = UsbStream()
        reorder = FrameReorder()

        def receive(seq, timestamp, arrival):
            reorder.push(stream.accept((FRAME, 0, 1, seq, timestamp, (0x101, b'a'))), arrival)
            return list(reorder.ready(arrival))

        self.assertEqual(receive(1, 10_000, 0), [])
        self.assertEqual(receive(2, 20_000, 10_000_000), [(10_000_000, 0, 0x101, b'a')])
        self.assertEqual(receive(3, 9_995, 11_000_000), [])
        self.assertEqual(receive(4, 30_001, 20_000_000), [(20_000_000, 0, 0x101, b'a')])
        self.assertEqual(reorder.late_dropped, 1)
        self.assertEqual(stream.gaps, [0, 0])
        status = TerminalStatus(stream, reorder, enabled=False)
        self.assertIn('Late Frames Dropped: 1', status._metric_groups()[-1])

    def test_read_usb_chunk_drains_packet_after_blocking_single_byte_read(self):
        class FakeUsb:
            def __init__(self, payload):
                self.timeout = 0.1
                self._buf = bytearray()
                self._incoming = payload

            @property
            def in_waiting(self):
                return len(self._buf)

            def read(self, size):
                if not self._buf and self._incoming:
                    self._buf.extend(self._incoming)
                    self._incoming = b''
                data = bytes(self._buf[:size])
                del self._buf[:size]
                return data

        packet = b'\x00' + b'frame-payload-bytes' + b'\x00'
        usb = FakeUsb(packet)
        self.assertEqual(read_usb_chunk(usb, 0.005), packet)
        self.assertEqual(usb.timeout, 0.005)
        self.assertEqual(usb.in_waiting, 0)


class UsbStreamUpgradeTest(unittest.TestCase):
    def test_plain_text_before_session_ready_displays_and_upgrades_cleanly(self):
        stream = UsbStream()
        firmware_logs = []
        serial_logs = []
        events = []
        plain = (
            b'I (100) boot: ESP-IDF\r\n'
            b'I (123) main: DashKit firmware starting...\r\n'
            b'\x01\x02\x03not-printable\n'
        )
        ready = encode_record(SESSION, 0, 0x12345678, 0, stream.session_id, bytes([SESSION_READY]))
        log_record = encode_record(LOG, 0, 0x12345678, 0, 500, b'I (500) main: ready\n')
        frame_record = encode_record(FRAME, 0, 0x12345678, 1, 1000, struct.pack('<IB', 0x123, 2) + b'\xaa\xbb')

        # Split plain text across chunks to verify line buffering.
        list(stream.feed(plain[:15], firmware_logs.append, serial_logs.append, events.append))
        frames = list(stream.feed(
            plain[15:] + ready + log_record + frame_record,
            firmware_logs.append, serial_logs.append, events.append,
        ))
        self.assertTrue(stream.session_ready)
        self.assertEqual(stream.invalid, 0)
        self.assertEqual(events, ['ready'])
        self.assertEqual(serial_logs, [
            'I (100) boot: ESP-IDF',
            'I (123) main: DashKit firmware starting...',
        ])
        self.assertEqual(firmware_logs, ['I (500) main: ready\n'])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][1:], (0, 0x123, b'\xaa\xbb'))

        # Corrupt data after the session is active still increments invalid.
        list(stream.feed(b'not-a-valid-frame\0', firmware_logs.append, serial_logs.append, events.append))
        self.assertEqual(stream.invalid, 1)

    def test_terminal_status_tags_and_deduplicates_replayed_startup_logs(self):
        stream = UsbStream()
        reorder = FrameReorder()
        status = TerminalStatus(stream, reorder, enabled=False)
        captured = []
        status.log = lambda msg, redraw=True, style=0: captured.append(msg)

        status.bridge_log('USB connected: /dev/cu.usbmodem101')
        status.serial_log('I (123) main: DashKit firmware starting...')
        status.bridge_log('USB capture session active.')
        # Exact replay from DK_LOG history is skipped once; a second occurrence prints.
        status.firmware_log('I (123) main: DashKit firmware starting...\n')
        status.firmware_log('I (123) main: DashKit firmware starting...\n')
        status.firmware_log('I (500) usb: Capture session started\n')

        self.assertEqual(captured, [
            '[BRIDGE] USB connected: /dev/cu.usbmodem101',
            '[SERIAL] I (123) main: DashKit firmware starting...',
            '[BRIDGE] USB capture session active.',
            '[FIRMWARE] I (123) main: DashKit firmware starting...',
            '[FIRMWARE] I (500) usb: Capture session started',
        ])


if __name__ == '__main__':
    unittest.main()
