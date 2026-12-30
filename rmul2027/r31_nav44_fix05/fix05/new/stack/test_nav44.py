"""Offline NRFB/NRVC regression. Only an isolated local datagram pair is used."""
import socket
import struct
from pathlib import Path
from tempfile import TemporaryDirectory

from nav44 import Encoder, Link, Monitor


def test_chassis_velocity():
    encoder = Encoder(1.7890428135897931)
    for seq, yaw in enumerate((0., 1., -12.)):
        packet = encoder.move(.25, -.125, yaw)
        assert struct.unpack('<4sBBHIfff', packet) == (b'NRVC', 1, 1, 0, seq, .25, -.125, 0.)


def test_feedback():
    with TemporaryDirectory(dir='/tmp') as folder, socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as server:
        path = str(Path(folder) / 'nav.sock')
        server.bind(path)
        server.settimeout(1)
        link = Link(None, 0., path, feedback=True)
        try:
            link.subscribe_feedback()
            sub, peer = server.recvfrom(64)
            assert sub == b'NRFB\x01\0\0\0'
            now = 2_000_000_000
            for seq, age in enumerate((300, 10, 10, 15, 5)):
                data = struct.pack('<4sBBBBIfQd', b'NRFB', 1, 3, 1, 0, seq,
                                   -.75, now - age * 1_000_000, -12.5)
                server.sendto(data, peer)
            assert link.drain_feedback(now) == [
                (now - 10_000_000, -12.5, -.75, True),
                (now - 5_000_000, -12.5, -.75, True)]
        finally:
            link.close()
        assert not Path(peer).exists()
        runtime = Path(folder) / 'runtime.json'
        runtime.write_text('{"pid":1,"ipc_running":true,"control_enabled":true,"running":true,"mock_can":false}')
        monitor = Monitor(runtime)
        published = runtime.stat().st_mtime_ns
        assert monitor.check_health(published)
        assert not monitor.check_health(published + 500_000_000)


if __name__ == '__main__':
    test_chassis_velocity()
    test_feedback()
    print('PASS chassis frame, feedback subscription, freshness and cleanup')
