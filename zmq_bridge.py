#!/usr/bin/env python3
"""Publish Dashkit Custom USB Serial v1 CAN frames for Cabana and show device diagnostics.

Install dependencies with: python3 -m pip install pyserial pycapnp pyzmq
Run on the USB host and connect locally with: cabana --zmq 127.0.0.1
For another machine, pass --bind <USB-host-IPv4> or use --tailscale to
look up the USB host's Tailscale IPv4. Give Cabana the address shown at startup.
Only bind to a trusted network. The stream is unauthenticated and unencrypted.

Requires a device running DashKit Custom USB Serial v1 firmware. The bridge
auto-detects a single native Espressif USB Serial/JTAG adapter. If detection
fails or finds multiple adapters, list ports with python3 -m serial.tools.list_ports
and pass the device path (for example /dev/ttyACM0, /dev/cu.usbmodem101 or COM3).
"""
import argparse
from collections import deque
from heapq import heappop, heappush
try:
    import curses
except ImportError:
    curses = None
from binascii import crc_hqx
from ipaddress import IPv4Address
import os
from pathlib import Path
import re
from secrets import randbits
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import time


MAX_RAW = 223
MAX_ENCODED = 224
HEADER = struct.Struct('<BBBBIIQ')
FRAME, STATUS, UTILIZATION, SESSION, LOG = 0, 1, 9, 12, 13
SESSION_START, SESSION_READY, SESSION_KEEPALIVE, SESSION_STOP = range(4)
UTILIZATION_LABELS = ('Serial', 'CPU0', 'CPU1', 'SPI', 'CAN0', 'CAN1')
ANSI_CSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
FD_LENGTHS = (*range(9), 12, 16, 20, 24, 32, 48, 64)
ESP_USB_SERIAL_JTAG = (0x303a, 0x1001)

# Standalone subset of cereal/log.capnp. Keep the CAN union tag (4), the
# timestamp and list pointer slots, and the CanData field layout compatible.
CAN_SCHEMA = """@0xa490fa77760e6ca3;

struct Event {
  logMonoTime @0 :UInt64;
  union {
    initData @1 :Void;
    sentinel @2 :Void;
    boot @3 :Void;
    gpsNmea @4 :Void;
    can @5 :List(CanData);
  }
}

struct CanData {
  address @0 :UInt32;
  busTimeDeprecated @1 :UInt16;
  dat @2 :Data;
  src @3 :UInt8;
}
"""


def tailscale_ip():
    try:
        result = subprocess.run(['tailscale', 'ip', '-4'], capture_output=True,
                                text=True, check=True, timeout=5)
        return str(IPv4Address(result.stdout.strip()))
    except (OSError, subprocess.SubprocessError, ValueError) as error:
        detail = getattr(error, 'stderr', None) or str(error)
        raise RuntimeError(f'Cannot get Tailscale IPv4 address: {detail.strip()}. '
                           'Check that the Tailscale CLI is on PATH and connected, or use --bind.') from error


def detect_port(ports):
    matches = sorted(port.device for port in ports if (port.vid, port.pid) == ESP_USB_SERIAL_JTAG)
    if not matches:
        raise OSError('No Espressif USB Serial/JTAG device found')
    if len(matches) > 1:
        raise OSError(f'Multiple Espressif USB Serial/JTAG devices found ({", ".join(matches)}). '
                      'Specify the serial path explicitly')
    return matches[0]


def can_port():
    # Match replay/cereal/messaging/impl_zmq.cc on 64-bit platforms.
    value = 0xcbf29ce484222325
    for byte in b'can':
        value = ((value ^ byte) * 0x100000001b3) & 0xffffffffffffffff
    return 8023 + value % (65535 - 8023)


def session_control(session_id, opcode):
    raw = HEADER.pack(1, SESSION, 0, 0, 0, 0, session_id) + bytes([opcode])
    raw += struct.pack('<H', crc_hqx(raw, 0xffff))
    blocks = raw.split(b'\0')
    return b'\0' + b''.join(bytes([len(block) + 1]) + block for block in blocks) + b'\0'


def decode(wire):
    """Decode one delimiter-free record using Cabana's v1 validation rules."""
    raw = bytearray()
    pos = 0
    while pos < len(wire):
        code = wire[pos]
        end = pos + code
        if not code or end > len(wire):
            return
        raw.extend(wire[pos + 1:end])
        pos = end
        if pos < len(wire) and code != 255:
            raw.append(0)
    if not 22 <= len(raw) <= MAX_RAW:
        return
    if crc_hqx(raw[:-2], 0xffff) != int.from_bytes(raw[-2:], 'little'):
        return
    version, kind, bus, flags, boot, sequence, timestamp = HEADER.unpack_from(raw)
    if version != 1 or bus > 1:
        return
    if kind == SESSION:
        if len(raw) == 23 and not (bus or flags or sequence) and timestamp and raw[20] <= SESSION_STOP:
            return kind, bus, boot, sequence, timestamp, raw[20]
        return
    if timestamp > 0xffffffffffffffff // 1000:
        return
    if kind == STATUS and flags == 0 and len(raw) == 34:
        return kind, bus, boot, sequence, timestamp, struct.unpack_from('<III', raw, 20)
    if kind == UTILIZATION and not (bus or flags or sequence) and len(raw) == 34:
        values = struct.unpack_from('<6H', raw, 20)
        if max(values) <= 1000:
            return kind, bus, boot, sequence, timestamp, values
        return
    if kind == LOG and not (bus or flags or sequence) and 22 < len(raw) <= 221:
        return kind, bus, boot, sequence, timestamp, raw[20:-2].decode('utf-8', errors='replace')
    if kind != FRAME or len(raw) < 27 or flags & ~15:
        return
    address, length = struct.unpack_from('<IB', raw, 20)
    extended, rtr, fd, brs = (flags & bit for bit in (1, 2, 4, 8))
    if len(raw) != 27 + length or address > (0x1fffffff if extended else 0x7ff):
        return
    if fd:
        if rtr or length not in FD_LENGTHS:
            return
    elif brs or length > 8:
        return
    return kind, bus, boot, sequence, timestamp, (address, b'' if rtr else bytes(raw[25:-2]))


REORDER_NS = 10_000_000
IDLE_FLUSH_NS = 50_000_000


class FrameReorder:
    def __init__(self):
        self.pending = []
        self.order = 0
        self.newest_source_ns = 0
        self.last_push_ns = None
        self.last_source_ns = 0
        self.last_published_ns = 0
        self.late_dropped = 0

    def push(self, frame, now_ns):
        timestamp, *_ = frame
        heappush(self.pending, (timestamp, self.order, frame))
        self.order += 1
        if timestamp > self.newest_source_ns:
            self.newest_source_ns = timestamp
        self.last_push_ns = now_ns

    def next_timeout(self, now_ns):
        if not self.pending or self.last_push_ns is None:
            return 0.1
        remaining = self.last_push_ns + IDLE_FLUSH_NS - now_ns
        return max(0.0, remaining / 1e9)

    def ready(self, now_ns, flush=False):
        idle = (
            self.last_push_ns is not None
            and now_ns - self.last_push_ns >= IDLE_FLUSH_NS
        )
        while self.pending:
            timestamp, _, frame = self.pending[0]
            if not flush and not idle and self.newest_source_ns - timestamp < REORDER_NS:
                break
            heappop(self.pending)
            if timestamp < self.last_source_ns:
                self.late_dropped += 1
                continue
            self.last_source_ns = timestamp
            # Upstream live playback advances strictly beyond its cursor.
            self.last_published_ns = max(timestamp, self.last_published_ns + 1)
            yield self.last_published_ns, *frame[1:]


class UsbStream:
    def __init__(self):
        self.boot = None
        self.sequences = [None, None]
        self.last_ns = 0
        self.offset_ns = 0
        self.invalid = 0
        self.restarts = 0
        self.gaps = [0, 0]
        self.frames = [0, 0]
        self.status = [None, None]
        self.usb_aborts = None
        self.utilization_time = 0.0
        self.reset_input()

    def reset_input(self):
        self.pending = b''
        self.discarding = False
        self.plain_buffer = bytearray()
        self.session_id = randbits(64) or 1
        self.session_ready = False
        self.legacy_active = False
        self.control_due = 0.0
        self.last_activity = None
        self.utilization = None

    def maintain_session(self, usb, on_session_event=None):
        now = time.monotonic()
        if self.session_ready and now - self.last_activity >= 2.5:
            self.reset_input()
            if on_session_event is not None:
                on_session_event('timeout')
        if now < self.control_due:
            return
        if not self.session_ready and self.last_activity is not None and now - self.last_activity < 0.5:
            return  # Older firmware streams without session control.
        opcode = SESSION_KEEPALIVE if self.session_ready else SESSION_START
        request = session_control(self.session_id, opcode)
        if usb.write(request) != len(request):
            raise OSError('USB session control write incomplete')
        self.control_due = now + (1.0 if self.session_ready else 0.5)

    def _consume_plain(self, data, serial_log):
        if serial_log is None or not data:
            return
        self.plain_buffer.extend(data)
        if len(self.plain_buffer) > 4096:
            del self.plain_buffer[:-4096]
        while True:
            newline = self.plain_buffer.find(b'\n')
            if newline == -1:
                break
            raw_line = bytes(self.plain_buffer[:newline])
            del self.plain_buffer[:newline + 1]
            try:
                text = raw_line.decode('utf-8')
            except UnicodeDecodeError:
                continue
            cleaned = ANSI_CSI.sub('', text).rstrip('\r')
            if not cleaned.strip():
                continue
            if any(char != '\t' and not char.isprintable() for char in cleaned):
                continue
            serial_log(cleaned)

    def feed(self, chunk, firmware_log=None, serial_log=None, on_session_event=None):
        *parts, tail = chunk.split(b'\0')
        if not parts:
            self.pending = self.append(tail)
            if not self.session_ready and not self.legacy_active:
                self._consume_plain(tail, serial_log)
            return
        for index, piece in enumerate(parts):
            wire = self.append(piece) if index == 0 else piece
            if self.discarding or len(wire) > MAX_ENCODED:
                if self.session_ready or self.last_activity is not None:
                    self.invalid += 1
                else:
                    self._consume_plain(piece, serial_log)
                    self.plain_buffer.clear()
                self.discarding = False
            elif wire:
                record = decode(wire)
                if record is None:
                    if self.session_ready or self.last_activity is not None:
                        self.invalid += 1
                    else:
                        self._consume_plain(piece, serial_log)
                        self.plain_buffer.clear()
                else:
                    frame = self.accept(record, firmware_log, on_session_event)
                    if frame is not None:
                        yield frame
            elif not self.session_ready and not self.legacy_active:
                self.plain_buffer.clear()
        self.pending = b''
        self.pending = self.append(tail)
        if not self.session_ready and not self.legacy_active:
            self._consume_plain(tail, serial_log)

    def append(self, chunk):
        if self.discarding or len(self.pending) + len(chunk) > MAX_ENCODED:
            self.discarding = True
            return b''
        return self.pending + chunk

    def accept(self, record, firmware_log=None, on_session_event=None):
        kind, bus, boot, sequence, timestamp, payload = record
        if kind == SESSION:
            if not self.session_ready and payload == SESSION_READY and timestamp == self.session_id:
                self.session_ready = True
                self.plain_buffer.clear()
                self.last_activity = time.monotonic()
                self.control_due = self.last_activity + 1.0
                self.sequences = [None, None]
                if on_session_event is not None:
                    on_session_event('ready')
            return
        if kind in (FRAME, STATUS) and not self.session_ready and not self.legacy_active:
            self.legacy_active = True
            self.plain_buffer.clear()
            if on_session_event is not None:
                on_session_event('legacy')
        if kind in (FRAME, STATUS) or self.session_ready:
            self.last_activity = time.monotonic()
        device_ns = timestamp * 1000
        if boot != self.boot:
            if self.boot is not None:
                self.restarts += 1
            self.boot = boot
            self.sequences = [None, None]
            self.status = [None, None]
            self.usb_aborts = None
            self.utilization = None
            self.offset_ns = max(0, self.last_ns + 1 - device_ns)
        if kind == STATUS:
            self.status[bus] = payload
            self.usb_aborts = payload[2]
            return
        if kind == UTILIZATION:
            self.utilization = payload
            self.utilization_time = time.monotonic()
            return
        if kind == LOG:
            if firmware_log is not None:
                firmware_log(payload)
            return
        previous = self.sequences[bus]
        if previous is not None:
            delta = (sequence - previous) & 0xffffffff
            if not 0 < delta < 0x80000000:
                self.invalid += 1
                return
            self.gaps[bus] += delta - 1
        self.sequences[bus] = sequence
        self.frames[bus] += 1
        timestamp_ns = max(1, min(device_ns + self.offset_ns, 0xffffffffffffffff - (1 << 32)))
        self.last_ns = max(self.last_ns, timestamp_ns)
        return timestamp_ns, bus, *payload


class TerminalStatus:
    """Scrolling event log and a fixed bottom status bar for the bridge."""

    def __init__(self, stream, reorder, enabled=True):
        self.stream = stream
        self.reorder = reorder
        self.reported_late_drops = 0
        self.state = 'Waiting for USB'
        self.port = None
        self.logs = deque(maxlen=2000)
        self.log_offset = 0
        self.log_cursor = -1  # Rows back from the newest log. -1 follows live output.
        self.log_cursor_column = 0
        self.log_line_lengths = []
        self.log_rows = 1
        self.log_columns = 1
        self.screen = None
        self.drawn_size = None
        self.drawn_header = []
        self.firmware_colors = {}
        self.recent_serial_lines = deque(maxlen=64)
        self.enabled = bool(enabled and curses is not None
                            and sys.stdin.isatty() and sys.stdout.isatty()
                            and os.environ.get('TERM', 'dumb') != 'dumb')
        self.last_update = time.monotonic()
        self.last_frame_refresh = self.last_update
        self.total_frames = sum(stream.frames)
        self.frames = stream.frames.copy()
        self.rates = [0.0, 0.0]
        self.gaps = stream.gaps.copy()
        self.invalid = stream.invalid
        self.restarts = stream.restarts
        self.device_drops = [None, None]
        self.device_aborts = None

        if self.enabled:
            try:
                self.screen = curses.initscr()
                curses.noecho()
                curses.cbreak()
                self.screen.keypad(True)
                self.screen.nodelay(True)
            except Exception:
                # Some serial consoles/TERM types do not support curses.
                if self.screen is not None:
                    try:
                        curses.endwin()
                    except curses.error:
                        pass
                self.screen = None
                self.enabled = False

        if self.enabled and curses.has_colors():
            try:
                curses.start_color()
                curses.use_default_colors()
                for pair, (level, color) in enumerate(
                        (('I', curses.COLOR_CYAN), ('W', curses.COLOR_YELLOW), ('E', curses.COLOR_RED)), 1):
                    curses.init_pair(pair, color, -1)
                    self.firmware_colors[level] = curses.color_pair(pair)
            except curses.error:
                self.firmware_colors.clear()

    def _poll_terminal(self):
        cursor = self.log_cursor, self.log_cursor_column
        while (key := self.screen.getch()) != -1:
            if key == curses.KEY_UP:
                self.log_cursor = min(self.log_cursor + 1, len(self.log_line_lengths) - 1)
            elif key == curses.KEY_DOWN:
                self.log_cursor = max(-1, self.log_cursor - 1)
            elif key in (curses.KEY_LEFT, curses.KEY_RIGHT) and 0 <= self.log_cursor < len(self.log_line_lengths):
                length = self.log_line_lengths[-1 - self.log_cursor]
                column = min(self.log_cursor_column, length)
                self.log_cursor_column = max(0, min(length, column + (1 if key == curses.KEY_RIGHT else -1)))
            elif key == curses.KEY_HOME:
                self.log_cursor = len(self.log_line_lengths) - 1
                self.log_cursor_column = 0
            elif key == curses.KEY_END:
                self.log_cursor = -1
            if self.log_cursor < 0:
                self.log_cursor_column = 0
        changed = cursor != (self.log_cursor, self.log_cursor_column)
        try:
            size = os.get_terminal_size(sys.stdout.fileno())
        except OSError:
            return changed
        if size.lines > 0 and size.columns > 0 and curses.is_term_resized(size.lines, size.columns):
            curses.resizeterm(size.lines, size.columns)
            return True
        return changed

    def _utilization_fields(self):
        values = self.stream.utilization
        if values is None or time.monotonic() - self.stream.utilization_time >= 3.0:
            return [f'{label}: —' for label in UTILIZATION_LABELS]
        return [f'{label}: {value / 10:.1f}%'
                for label, value in zip(UTILIZATION_LABELS, values)]

    def _device_counter_fields(self):
        status = self.stream.status
        drops = ' / '.join(f'B{bus} {values[0]:,}' if values is not None else f'B{bus} —'
                           for bus, values in enumerate(status))
        fifos = [f'CAN Controller FIFO {label} Overflows: {values[1]:,}'
                 if values is not None else f'CAN Controller FIFO {label} Overflows: —'
                 for label, values in zip('AB', status)]
        aborts = self.stream.usb_aborts
        return [f'Capture Queue Drops: {drops}', *fifos,
                f'USB Write Aborts: {aborts:,}' if aborts is not None else 'USB Write Aborts: —']

    @staticmethod
    def _wrap_fields(fields, width):
        lines = [fields[0]]
        for field in fields[1:]:
            line = f'{lines[-1]}  |  {field}'
            if len(line) < width:
                lines[-1] = line
            else:
                lines.append(field)
        return lines

    def _header_lines(self, width):
        b0, b1 = self.rates
        capture = [f' DashKit USB · {self.state}']
        if self.port:
            capture.append(self.port)
        receive = f'Total RX: {b0 + b1:,.0f} fps'
        breakdown = f'(Bus 0: {b0:,.0f} / Bus 1: {b1:,.0f} fps)'
        if len(f'{receive} {breakdown}') < width:
            capture.append(f'{receive} {breakdown}')
        else:
            capture.extend([receive, breakdown])
        capture.append(f'Total Frames: {self.total_frames:,}')
        capture.append('End: Live Log' if self.log_cursor >= 0 else '↑ Log History')
        return self._wrap_fields(capture, width)

    def _metric_groups(self):
        return [
            ['Utilization', *self._utilization_fields()],
            ['Device Counters (Since Boot)', *self._device_counter_fields()],
            ['Bridge Counters (Since Launch)',
             f'USB Frame Sequence Gaps: {sum(self.stream.gaps):,}',
             f'Invalid USB Records: {self.stream.invalid:,}',
             f'Late Frames Dropped: {self.reorder.late_dropped:,}',
             f'Device Reboots: {self.stream.restarts:,}'],
        ]

    def _visible_header(self, height, width):
        return self._header_lines(width)[:max(1, (height - 1) // 3)]

    def _draw_frame_header(self):
        try:
            height, width = self.screen.getmaxyx()
            header = self._visible_header(height, width)
            if (height, width) != self.drawn_size or len(header) != len(self.drawn_header):
                self._draw()
                return
            if header == self.drawn_header:
                return
            cursor = self.screen.getyx()
            for row, (old, line) in enumerate(zip(self.drawn_header, header)):
                if line == old:
                    continue
                self.screen.move(row, 0)
                self.screen.clrtoeol()
                if width > 1:
                    self.screen.addnstr(row, 0, line, width - 1)
                self.screen.chgat(row, 0, width, curses.A_BOLD | curses.A_REVERSE)
            self.screen.move(*cursor)
            self.screen.refresh()
            self.drawn_header = header
        except curses.error:
            self.drawn_size = None

    def _draw(self):
        if not self.enabled:
            return
        try:
            height, width = self.screen.getmaxyx()
            if height < 1 or width < 1:
                return
            self.screen.erase()
            header = self._visible_header(height, width)
            groups = self._metric_groups()
            side_rows = [field for group in groups for field in (*group, '')][:-1]
            metrics_width = max(43, max(map(len, side_rows)) + 2)
            sidebar = width - metrics_width >= 60 and height - len(header) >= len(side_rows)
            footer = []
            if not sidebar:
                footer = [line for group in groups for line in self._wrap_fields(group, width)]
                footer = footer[:max(0, height - len(header) - 2)]
            footer_start = height - len(footer)
            divider = footer_start - bool(footer)
            pane_rows = divider - len(header)
            log_space = pane_rows - (pane_rows > 1)
            self.log_rows = max(1, log_space)
            columns = width - 1
            for row, line in enumerate(header):
                if columns:
                    self.screen.addnstr(row, 0, line, columns)
                self.screen.chgat(row, 0, width, curses.A_BOLD | curses.A_REVERSE)
            if width > 1:
                sidebar_column = width - metrics_width - 2
                self.log_columns = sidebar_column - 1 if sidebar else columns
                log_columns = self.log_columns
                wrapped = [(line[start:start + log_columns], style) for line, style in self.logs
                           for start in range(0, max(1, len(line)), log_columns)]
                self.log_line_lengths = [len(line) for line, _ in wrapped]
                self.log_cursor = min(self.log_cursor, len(wrapped) - 1)
                if self.log_cursor < 0:
                    self.log_offset = 0
                else:
                    # Scroll the pane only when the selected row leaves the viewport.
                    max_offset = max(0, len(wrapped) - self.log_rows)
                    self.log_offset = max(self.log_cursor - self.log_rows + 1,
                                          min(self.log_offset, self.log_cursor, max_offset))
                end = len(wrapped) - self.log_offset
                visible = wrapped[max(0, end - log_space):end]
                for row, (line, style) in enumerate(visible, len(header)):
                    self.screen.addnstr(row, 0, line, log_columns, style)
                if sidebar:
                    self.screen.vline(len(header), sidebar_column, curses.ACS_VLINE, pane_rows)
                    for row, field in enumerate(side_rows, len(header)):
                        label, separator, value = field.partition(': ')
                        if separator:
                            line = f'{label}{value:>{metrics_width - len(label) - 1}}'
                            self.screen.addnstr(row, sidebar_column + 2, line, metrics_width - 1)
                        elif field:
                            self.screen.addnstr(row, sidebar_column + 2, field, metrics_width, curses.A_BOLD)
                if footer:
                    self.screen.hline(divider, 0, curses.ACS_HLINE, columns)
                for row, line in enumerate(footer, footer_start):
                    self.screen.addnstr(row, 0, line, columns)
                next_log_row = len(header) + len(visible)
                if visible and self.log_cursor >= 0:
                    index = len(visible) - 1 - (self.log_cursor - self.log_offset)
                    line, _ = visible[index]
                    self.screen.move(len(header) + index, min(self.log_cursor_column, len(line)))
                elif next_log_row < divider:
                    self.screen.move(next_log_row, 0)
                elif visible:
                    last_line, _ = visible[-1]
                    self.screen.move(next_log_row - 1, len(last_line))
            self.screen.refresh()
            self.drawn_size = height, width
            self.drawn_header = header
        except curses.error:
            # A resize can arrive during drawing; the next draw rebuilds it.
            self.drawn_size = None

    def log(self, message, redraw=True, style=0):
        lines = str(message).split('\n')
        if not self.enabled:
            print('\n'.join(lines), flush=True)
            return
        timestamp = time.strftime('%H:%M:%S')
        lines = [f'[{timestamp}] {line}' if line else '' for line in lines]
        self.logs.extend((line, style) for line in lines)
        if self.log_cursor >= 0:
            added = sum(max(1, (len(line) + self.log_columns - 1) // self.log_columns) for line in lines)
            self.log_cursor += added
            self.log_offset += added
        if redraw:
            self._draw()

    def bridge_log(self, message, redraw=True):
        self.log(f'[BRIDGE] {message}', redraw=redraw)

    def _clean_device_lines(self, message):
        message = ANSI_CSI.sub('', message).replace('\r\n', '\n').rstrip('\n')
        message = ''.join(char for char in message.replace('\t', '    ')
                          if char == '\n' or char.isprintable())
        level = 'I'
        lines = []
        for line in message.splitlines():
            severity = re.match(r'^([EWIDV]) +\(', line)
            if severity:
                level = severity[1]
            style = self.firmware_colors.get(level, self.firmware_colors.get('I', 0))
            lines.append((line, style))
        return lines

    def serial_log(self, message):
        for line, style in self._clean_device_lines(message):
            self.recent_serial_lines.append(line)
            self.log(f'[SERIAL] {line}', redraw=False, style=style)

    def firmware_log(self, message):
        for line, style in self._clean_device_lines(message):
            try:
                self.recent_serial_lines.remove(line)
                continue
            except ValueError:
                pass
            self.log(f'[FIRMWARE] {line}', redraw=False, style=style)

    def reset_serial_dedup(self):
        self.recent_serial_lines.clear()

    def set_state(self, state, port=None):
        if state != self.state:
            # Rates only cover the current connected interval, not downtime.
            self.last_update = time.monotonic()
            self.frames = self.stream.frames.copy()
            self.rates = [0.0, 0.0]
        self.state = state
        self.port = port
        self._draw()

    def report_late_drops(self):
        total = self.reorder.late_dropped
        if total != self.reported_late_drops:
            self.bridge_log(f'Late Frames Dropped: +{total - self.reported_late_drops:,} ({total:,} total).')
            self.reported_late_drops = total

    def update(self):
        try:
            redraw = self.enabled and self._poll_terminal()
        except curses.error:
            redraw = False
        now = time.monotonic()
        stream = self.stream
        frame_changed = False
        if self.enabled and now - self.last_frame_refresh >= 0.05:
            self.last_frame_refresh = now
            total_frames = sum(stream.frames)
            frame_changed = total_frames != self.total_frames
            self.total_frames = total_frames
        elapsed = now - self.last_update
        if elapsed < 1.0:
            if redraw:
                self._draw()
            elif frame_changed:
                self._draw_frame_header()
            return
        self.rates = [(count - previous) / elapsed
                      for count, previous in zip(stream.frames, self.frames)]
        new_gaps = [count - previous
                    for count, previous in zip(stream.gaps, self.gaps)]
        new_invalid = stream.invalid - self.invalid
        new_restarts = stream.restarts - self.restarts
        self.frames = stream.frames.copy()
        self.gaps = stream.gaps.copy()
        self.invalid = stream.invalid
        self.restarts = stream.restarts
        self.last_update = now

        self.report_late_drops()
        if new_restarts:
            self.bridge_log(f'DashKit reboot detected ({stream.restarts:,} total).')
        if sum(new_gaps) or new_invalid:
            self.bridge_log(f'CAN/USB warning: +{sum(new_gaps):,} sequence gaps '
                            f'(B0 +{new_gaps[0]:,}, B1 +{new_gaps[1]:,}), '
                            f'+{new_invalid:,} invalid records.')
        for bus, values in enumerate(stream.status):
            if values is None:
                self.device_drops[bus] = None
                continue
            current = values[:2]  # Device-side queue drops, FIFO overflows.
            previous = self.device_drops[bus]
            increments = [max(0, new - old) for new, old in zip(current, previous)] \
                if previous is not None else list(current)
            if any(increments):
                self.bridge_log(f'Bus {bus}: +{increments[0]:,} capture queue drops, '
                                f'+{increments[1]:,} CAN controller FIFO overflows.')
            self.device_drops[bus] = current
        if stream.usb_aborts is None:
            self.device_aborts = None
        else:
            previous_aborts = self.device_aborts or 0
            new_aborts = max(0, stream.usb_aborts - previous_aborts)
            if new_aborts:
                self.bridge_log(f'DashKit USB Write Aborts: +{new_aborts:,}.')
            self.device_aborts = stream.usb_aborts
        if not self.enabled and stream.utilization is not None and now - stream.utilization_time < 3.0:
            for group in self._metric_groups():
                self.log(' | '.join(group))
        self._draw()

    def close(self):
        if not self.enabled:
            return
        try:
            self.screen.keypad(False)
            curses.nocbreak()
            curses.echo()
        finally:
            curses.endwin()
            self.enabled = False


def read_usb_chunk(usb, timeout):
    waiting = usb.in_waiting
    if waiting:
        return usb.read(min(waiting, 65536))
    if usb.timeout != timeout:
        usb.timeout = timeout
    chunk = usb.read(1)
    if chunk:
        waiting = usb.in_waiting
        if waiting:
            chunk += usb.read(min(waiting, 65535))
    return chunk


def run(args):
    address = tailscale_ip() if args.tailscale else args.bind
    import capnp
    import serial
    from serial.tools import list_ports
    import zmq

    endpoint = f'tcp://{address}:{can_port()}'
    with TemporaryDirectory(prefix='dashkit-can-') as directory:
        schema = Path(directory) / 'dashkit_can.capnp'
        schema.write_text(CAN_SCHEMA, encoding='utf-8')
        event_type = capnp.load(str(schema)).Event
    stream = UsbStream()
    reorder = FrameReorder()
    with zmq.Context() as context, context.socket(zmq.PUB) as publisher:
        publisher.linger = 0
        try:
            publisher.bind(endpoint)
        except zmq.ZMQError as error:
            raise RuntimeError(f'Cannot listen on {endpoint}: {error}') from error
        status = TerminalStatus(stream, reorder, enabled=not args.no_status)

        def publish_ready(now_ns, flush=False):
            for timestamp, bus, can_id, data in reorder.ready(now_ns, flush):
                event = event_type.new_message(logMonoTime=timestamp)
                frame = event.init('can', 1)[0]
                frame.src = bus
                frame.address = can_id
                frame.dat = data
                publisher.send(event.to_bytes())

        try:
            status.bridge_log('DashKit USB Serial -> Cabana / ZMQ')
            status.bridge_log(f'Publishing CAN at {endpoint}')
            status.bridge_log(f'USB port: {args.port or "auto-detect"} | Baud: {args.baud:,}')
            status.bridge_log('RX frame rates refresh every second. Ctrl+C to stop.')
            status.log('')
            connected_once = False
            while True:
                try:
                    port = args.port or detect_port(list_ports.comports())
                    with serial.Serial(port, args.baud, timeout=0.1, write_timeout=0.1) as usb:
                        connected_once = True
                        status.reset_serial_dedup()
                        status.set_state('Connected', port)
                        status.bridge_log(f'USB connected: {port}')

                        def on_session_event(event):
                            if event == 'ready':
                                status.set_state('Streaming', port)
                                status.bridge_log('USB capture session active.')
                            elif event == 'legacy':
                                status.set_state('Streaming', port)
                                status.bridge_log('USB capture stream active (legacy firmware).')
                            elif event == 'timeout':
                                status.reset_serial_dedup()
                                status.set_state('Connected', port)
                                status.bridge_log('USB capture session timed out; restarting session.')

                        try:
                            while True:
                                stream.maintain_session(usb, on_session_event)
                                timeout = min(0.1, reorder.next_timeout(time.monotonic_ns()))
                                chunk = read_usb_chunk(usb, timeout)
                                now_ns = time.monotonic_ns()
                                for frame in stream.feed(chunk, status.firmware_log,
                                                         status.serial_log, on_session_event):
                                    reorder.push(frame, now_ns)
                                publish_ready(now_ns)
                                status.update()
                        except KeyboardInterrupt:
                            if stream.session_ready:
                                try:
                                    usb.write(session_control(stream.session_id, SESSION_STOP))
                                    usb.flush()
                                except (serial.SerialException, OSError):
                                    pass
                            raise
                        finally:
                            publish_ready(time.monotonic_ns(), flush=True)
                            status.report_late_drops()
                except (serial.SerialException, OSError) as error:
                    stream.reset_input()
                    status.reset_serial_dedup()
                    status.set_state('Reconnecting' if connected_once else 'Waiting for USB')
                    status.bridge_log(f'Serial unavailable ({error}). Retrying in two seconds.')
                    time.sleep(2)
        finally:
            status.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('port', nargs='?', help='USB serial path (default: auto-detect)')
    binding = parser.add_mutually_exclusive_group()
    binding.add_argument('--bind', default='127.0.0.1',
                         help='Local IPv4 address to listen on (default: %(default)s)')
    binding.add_argument('--tailscale', action='store_true',
                         help="Listen on this host's Tailscale IPv4 address")
    parser.add_argument('--baud', type=int, default=8000000, help='Serial line rate (default: %(default)s)')
    parser.add_argument('--no-status', action='store_true',
                        help='Print logs and device metrics without the interactive status bar')
    args = parser.parse_args()
    if Path(__file__).name == 'zmq.py':
        parser.exit(1, 'Rename this script to zmq_bridge.py so Python can import pyzmq.\n')
    try:
        run(args)
    except ImportError as error:
        parser.exit(1, f'{error}. Install pyserial, pycapnp and pyzmq in the script environment.\n')
    except RuntimeError as error:
        parser.exit(1, f'{error}\n')
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
