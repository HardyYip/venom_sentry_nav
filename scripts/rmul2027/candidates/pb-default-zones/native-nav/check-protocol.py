"""Replay isolated protocol fixtures and exercise the receive-only PTY monitor."""
import json
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import time

from referee_2027 import Decoder, FIELD, GAME, RFID, RefereeState, crc8, crc16, decoded


GAME_FRAME = bytes.fromhex('a50b0007810100442c01000000000000000070a9')


def encode(command, payload, sequence):
    header = struct.pack('<BHB',0xa5,len(payload),sequence)
    data = header+bytes([crc8(header)])+struct.pack('<H',command)+payload
    return data+struct.pack('<H',crc16(data))


def checks():
    detector = Decoder()
    assert detector.feed(b'\x00\xff'+GAME_FRAME[:3]) == []
    recovered, = detector.feed(GAME_FRAME[3:])
    assert decoded(recovered) == {'match_type':4,'phase':4,'remaining_s':300,'sync_time':0}
    damaged = GAME_FRAME[:-1]+bytes([GAME_FRAME[-1]^1])
    good, = detector.feed(damaged+GAME_FRAME)
    assert good == recovered and detector.counts['bad_crc']==1
    bad_len = encode(FIELD,b'\0'*4,8)
    assert not detector.feed(bad_len) and detector.counts['bad_length']==1
    fields = encode(FIELD,struct.pack('<II',0,5<<24),9)
    rfid = encode(RFID,struct.pack('<IH',1<<13,0),10)
    state = RefereeState()
    state.update(GAME_FRAME+fields+rfid,1.)
    assert state.running(1.5) and state.captured('central',.99,1.5)
    assert not state.captured('central',1.0,1.5)
    assert not state.captured('red_highland',.99,1.5)
    assert not state.update(GAME_FRAME+fields+rfid,1.7)
    assert not state.fresh(1.8)
    assert state.update(encode(GAME,struct.pack('<BHQ',0x54,0,0),11),2.)==[GAME]
    assert not state.running(2.)
    assert not state.update(encode(GAME,struct.pack('<BHQ',0x41,0,0),12),2.1)


def pty_check():
    master, slave = os.openpty()
    device = os.ttyname(slave)
    script = Path(__file__).with_name('serial_monitor.py')
    process = subprocess.Popen([sys.executable,str(script),device],
                               stdout=subprocess.PIPE,stderr=subprocess.PIPE)
    try:
        # Wait for the monitor to switch the PTY from canonical to raw mode.
        import termios
        deadline = time.monotonic()+4
        while termios.tcgetattr(slave)[3]&termios.ICANON:
            if time.monotonic()>=deadline:
                raise RuntimeError('Serial monitor never configured the PTY')
            time.sleep(.01)
        os.write(master,GAME_FRAME[:5])
        os.write(master,GAME_FRAME[5:])
        readers = select.select([process.stdout],[],[],4)[0]
        assert readers
        data = json.loads(process.stdout.readline())
        assert data['cmd']=='0x0001' and data['state']['phase']==4
        assert not select.select([master],[],[],.1)[0], 'Unexpected outbound bytes'
    finally:
        process.terminate()
        process.wait(timeout=5)
        os.close(slave)
        os.close(master)


if __name__ == '__main__':
    checks()
    pty_check()
    print('Protocol framing, field semantics, freshness and read-only serial PTY checks passed')
