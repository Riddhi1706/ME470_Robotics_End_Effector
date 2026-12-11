"""ME470 full pick/place with ESP32 piezo TCP gripper (no camera alignment yet).

PREVIEW by default. Use --execute to enable operator-gated physical execution.

Sequence:
  HOME -> P1 -> OPEN -> P2 -> CLOSE -> P1 -> P3 -> P4 -> OPEN -> P3 -> CLOSE -> HOME

OPEN energizes piezo to commanded 73.5 V; CLOSE commands 0 V.
Arduino auto-closes 10 s after OPENED, and also commands closing on disconnect.
This script avoids operator prompts during OPEN and commands CLOSE promptly.
The current program does not measure forces, chip grasp, jaw clearance or actual robot pose.
It also does not yet incorporate camera-based alignment.
"""

import argparse
import socket
import time

ROBOT_NAME = 'meca_1'
ROBOT_IP = '192.168.0.100'
PIEZO_IP = '172.16.101.94'
PIEZO_PORT = 5000
TCP_TIMEOUT = 8.0
WORLD_FRAME = 'cell_world'
BASE_FRAME = f'robot:{ROBOT_NAME}:base'
BASE_TRANSFORM = (70, 190, -45, 0, 0, -90)

POSES = {
    'HOME': (70, 100, 200, -90, 90, 0),
    'P1': (93.7, 28, 150, -90, 90, 0),
    'P2': (93.7, 28, 137, -90, 90, 0),
    'P3': (-132.5, 28, 150, -90, 90, 0),
    'P4': (-132.5, 28, 145, -90, 90, 0),
}

# P1->P2 is 13 mm. 5 mm/s is ~2.6 s, within the server's 10-s OPEN hold,
# but this speed and all physical clearances MUST be validated before execution.
SPEEDS = {'HOME': 20, 'P1': 20, 'P2': 5, 'P3': 10, 'P4': 2}

class PiezoTCP:
    def __init__(self):
        self.sock = None
        self.buffer = b''

    def __enter__(self):
        self.sock = socket.create_connection((PIEZO_IP, PIEZO_PORT), timeout=TCP_TIMEOUT)
        self.sock.settimeout(TCP_TIMEOUT)
        ready = self._line()
        if ready != 'READY':
            raise RuntimeError(f'Unexpected TCP greeting: {ready!r}')
        print('Piezo TCP connected:', ready)
        return self

    def __exit__(self, *args):
        if self.sock:
            self.sock.close()

    def _line(self):
        while b'\n' not in self.buffer:
            data = self.sock.recv(1024)
            if not data:
                raise ConnectionError('Piezo ESP32 disconnected')
            self.buffer += data
            if len(self.buffer) > 8192:
                raise RuntimeError('Oversized TCP response')
        line, self.buffer = self.buffer.split(b'\n', 1)
        return line.decode('ascii', errors='replace').strip()

    def command(self, command):
        if command not in {'OPEN', 'CLOSE'}:
            raise ValueError('Unrecognized piezo command')
        self.sock.sendall((command + '\n').encode('ascii'))
        ack_required = f'ACK:{command}'
        done_required = 'OPENED' if command == 'OPEN' else 'CLOSED'
        got_ack = False
        deadline = time.monotonic() + TCP_TIMEOUT
        while time.monotonic() < deadline:
            self.sock.settimeout(max(0.1, deadline - time.monotonic()))
            response = self._line()
            print('  ESP32:', response)
            if response.startswith(('FAULT:', 'ERR:')):
                raise RuntimeError(response)
            if response == ack_required:
                got_ack = True
            if response == done_required:
                if not got_ack:
                    raise RuntimeError(f'{done_required} received without {ack_required}')
                return
        raise TimeoutError(f'No {done_required} response')


def require_confirmation(prompt):
    if input(prompt + ' Type YES: ').strip() != 'YES':
        raise RuntimeError('Stopped by operator before next action')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--execute', action='store_true', help='Enable operator-confirmed robot and TCP commands')
    args = ap.parse_args()
    steps = [
        'Connect and home robot',
        'Move HOME -> P1',
        'Piezo OPEN (high voltage), move P1 -> P2, piezo CLOSE (0 V) to grasp',
        'Move P2 -> P1 -> P3',
        'Move P3 -> P4 at reduced speed (no visual alignment)',
        'Piezo OPEN to release; retract P4 -> P3; piezo CLOSE',
        'Move P3 -> HOME',
    ]
    print('ME470 full pick/place TCP sequence:')
    for n, step in enumerate(steps, 1):
        print(f'{n}. {step}')
    print('Positions:', POSES)
    print('No camera alignment / no feedback of piezo jaw position.')
    if not args.execute:
        print('PREVIEW ONLY: no connections and no motion.')
        return

    require_confirmation('Verify robot workspace, insertion path, fixture, piezo polarity and 10-s OPEN timeout are safe.')

    from robots_os import AssemblyCell
    from robots_os.adapters import Meca500
    from robots_os.core import Pose, Transform
    from robots_os.motion import Trajectory, Waypoint

    cell = AssemblyCell()
    cell.register_transform(Transform(WORLD_FRAME, BASE_FRAME, *BASE_TRANSFORM))
    robot = Meca500(name=ROBOT_NAME, host=ROBOT_IP, connect_timeout=5.0,
                    activate_on_connect=True, home_on_connect=True,
                    disconnect_on_exception=False, reset_error_on_connect=True)
    cell.register_robot(robot)

    def move(point, speed=None):
        world = Pose(*POSES[point], WORLD_FRAME)
        base = cell.transform_pose(world, BASE_FRAME)
        waypoint = Waypoint(f'to_{point}', base, 'pose',
                            speed=speed or SPEEDS[point], timeout=20.0)
        print(f'Robot -> {point}')
        cell.execute_trajectory(Trajectory(f'move_{point}', (waypoint,), ROBOT_NAME))

    try:
        cell.connect_all()
        with PiezoTCP() as piezo:
            move('HOME')
            move('P1')
            require_confirmation('Robot at P1; safe to open and descend to P2 for grasp?')
            # No prompt while OPEN is active: Arduino times out after 10 s.
            piezo.command('OPEN')
            try:
                move('P2')
            finally:
                # Close even if trajectory throws; this is a command, not an HV hardware interlock.
                piezo.command('CLOSE')
            require_confirmation('Verify chip grasp at P2 and safe lift/travel to P3?')
            move('P1')
            move('P3')
            require_confirmation('Robot at P3; chip aligned with slot and safe to descend to P4 WITHOUT vision correction?')
            move('P4', speed=2)
            require_confirmation('At P4; safe to OPEN jaws to release, retract to P3, then CLOSE?')
            piezo.command('OPEN')
            try:
                move('P3', speed=5)
            finally:
                piezo.command('CLOSE')
            require_confirmation('Confirm clear return path to HOME?')
            move('HOME')
            print('Sequence completed.')
    finally:
        cell.shutdown()


if __name__ == '__main__':
    main()
