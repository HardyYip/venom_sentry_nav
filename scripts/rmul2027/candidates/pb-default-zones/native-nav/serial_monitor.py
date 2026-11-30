"""Receive official referee telemetry from a Linux User-port TTY and print JSON."""
import argparse
import os
import termios

from referee_2027 import inspect


def watch(port):
    descriptor = os.open(port, os.O_RDONLY | os.O_NOCTTY)
    with os.fdopen(descriptor, 'rb', buffering=0) as stream:
        before = termios.tcgetattr(descriptor)
        settings = termios.tcgetattr(descriptor)
        settings[:6] = [0, 0, termios.CS8 | termios.CREAD | termios.CLOCAL, 0,
                        termios.B115200, termios.B115200]
        settings[6][termios.VMIN] = 1
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(descriptor, termios.TCSANOW, settings)
        try:
            return inspect(stream)
        finally:
            termios.tcsetattr(descriptor, termios.TCSANOW, before)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='Linux TTY for the referee User serial port')
    args = parser.parse_args()
    try:
        watch(args.port)
    except KeyboardInterrupt:
        pass
