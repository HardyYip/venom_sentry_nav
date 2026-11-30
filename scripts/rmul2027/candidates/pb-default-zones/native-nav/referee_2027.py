"""Read-only decoding for the RMUL 2027 V1.0.0 game, zone and RFID frames."""
from collections import Counter
from dataclasses import dataclass
import json
import struct
import sys


GAME = 0x0001
FIELD = 0x0101
RFID = 0x0209
LENGTHS = {GAME: 11, FIELD: 8, RFID: 6}
ZONE_ORDER = ('red_highland', 'blue_highland', 'central')
MAX_DATA_BYTES = 512
MAX_AGE = {GAME: 1.6, FIELD: 1.6, RFID: .75}


def _reflected_crc(data, remainder, polynomial):
    for byte in data:
        remainder ^= byte
        for _ in range(8):
            remainder = (remainder >> 1) ^ (polynomial if remainder & 1 else 0)
    return remainder


def crc8(data):
    return _reflected_crc(data, 0xff, 0x8c)


def crc16(data):
    return _reflected_crc(data, 0xffff, 0x8408)


@dataclass(frozen=True)
class RefereeFrame:
    command: int
    sequence: int
    payload: bytes


class Decoder:
    def __init__(self):
        self.pending = bytearray()
        self.counts = Counter()

    def feed(self, chunk):
        self.pending.extend(chunk)
        frames = []
        while self.pending:
            sync = self.pending.find(b'\xa5')
            if sync < 0:
                self.pending.clear()
                break
            del self.pending[:sync]
            if len(self.pending) < 5:
                break
            length, seq = struct.unpack_from('<HB', self.pending, 1)
            if crc8(self.pending[:4]) != self.pending[4] or length > MAX_DATA_BYTES:
                self.counts['bad_header'] += 1
                del self.pending[:1]
                continue
            end = 9 + length
            if len(self.pending) < end:
                break
            if crc16(self.pending[:end-2]) != struct.unpack_from('<H', self.pending, end-2)[0]:
                self.counts['bad_crc'] += 1
                del self.pending[:1]
                continue
            command = struct.unpack_from('<H', self.pending, 5)[0]
            payload = bytes(self.pending[7:end-2])
            del self.pending[:end]
            if command in LENGTHS and len(payload) == LENGTHS[command]:
                frames.append(RefereeFrame(command, seq, payload))
                self.counts[f'{command:04x}'] += 1
            elif command in LENGTHS:
                self.counts['bad_length'] += 1
        return frames


def decoded(frame):
    if frame.command == GAME:
        packed, remaining, clock = struct.unpack('<BHQ', frame.payload)
        return {'match_type': packed & 15, 'phase': packed >> 4, 'remaining_s': remaining, 'sync_time': clock}
    if frame.command == FIELD:
        flags = struct.unpack_from('<I', frame.payload, 4)[0]
        return {name: {'activation': (flags >> (16 + 4*index)) & 3,
                       'owner': (flags >> (18 + 4*index)) & 3}
                for index, name in enumerate(ZONE_ORDER)}
    flags = struct.unpack_from('<I', frame.payload)[0]
    return {name: bool(flags & (1 << (11 + index))) for index, name in enumerate(ZONE_ORDER)}


class RefereeState:
    def __init__(self):
        self.decoder = Decoder()
        self.latest = {}

    def update(self, chunk, now):
        accepted = []
        for frame in self.decoder.feed(chunk):
            previous = self.latest.get(frame.command)
            if previous is not None and (now < previous[0] or frame == previous[1]):
                continue
            values = decoded(frame)
            if frame.command == GAME and (values['match_type'] != 4 or values['phase'] > 5):
                continue
            if frame.command == FIELD and any(zone['owner'] == 3 for zone in values.values()):
                continue
            self.latest[frame.command] = (now, frame, values)
            accepted.append(frame.command)
        return accepted

    def fresh(self, now):
        return all(key in self.latest and 0 <= now - self.latest[key][0] <= age
                   for key, age in MAX_AGE.items())

    def running(self, now):
        return self.fresh(now) and self.latest[GAME][2]['phase'] == 4

    def captured(self, zone, since, now):
        if not self.running(now):
            return False
        field, rfid = self.latest[FIELD], self.latest[RFID]
        flags = field[2][zone]
        return (min(field[0], rfid[0]) > since and rfid[2][zone]
                and flags['activation'] == 1 and flags['owner'] == 1)


def inspect(stream, target=sys.stdout):
    """Emit non-actuating JSON telemetry from a binary file or a read-only input pipe."""
    decoder = Decoder()
    while True:
        chunk = stream.read(512)
        if not chunk:
            break
        for frame in decoder.feed(chunk):
            print(json.dumps({'cmd': f'0x{frame.command:04x}', 'seq': frame.sequence,
                              'state': decoded(frame)}), file=target, flush=True)
    return decoder.counts


if __name__ == '__main__':
    if len(sys.argv) == 2:
        with open(sys.argv[1], 'rb') as stream:
            inspect(stream)
    elif len(sys.argv) == 1:
        inspect(sys.stdin.buffer)
    else:
        sys.exit('Use referee_2027.py [binary_capture]')
