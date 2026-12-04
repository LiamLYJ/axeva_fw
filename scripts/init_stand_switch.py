#!/usr/bin/env python3
"""Supported init/stand replay with smooth motion; explicit actions, stdlib only."""
from __future__ import annotations

import argparse
import copy
from contextlib import contextmanager
import datetime as dt
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import statistics
import subprocess
import sys
import time
import termios

ROOT = Path(__file__).resolve().parents[1]
POSE_FILES = {name: ROOT / f'calibration/{name}.json' for name in ('init', 'stand')}
IDS = list(range(10, 15)) + list(range(20, 25)) + list(range(30, 35))
JOINT_IDS = IDS[:-1]  # Mouth 34 is inspected but never armed.
CONFIG_FILE = ROOT / "config/robotd.json"


def require(condition: bool, reason: str) -> None:
    if not condition:
        raise RuntimeError(reason)


def load_motion_config() -> dict:
    config = json.loads(CONFIG_FILE.read_text())['servo_control']
    tuning = config['joint_tuning']
    limits = {}
    for sid in JOINT_IDS:
        require(str(sid) in tuning, f'ID {sid}: missing servo_control.joint_tuning entry')
        limit = tuning[str(sid)]['settled_error_counts']
        require(type(limit) is int and 1 <= limit <= 32,
                f'ID {sid}: settled_error_counts must be an integer in 1..32')
        require(limit <= config['hard_tracking_error_counts'],
                f'ID {sid}: settled_error_counts exceeds robotd hard tracking limit')
        limits[str(sid)] = limit
    return {'settled_error_counts': limits}


def encoder_count(raw: int) -> int:
    require(type(raw) is int and 0 <= raw <= 65535 and raw != 0x8000,
            'Invalid raw position')
    return -(raw & 0x7fff) if raw & 0x8000 else raw


def encoder_word(count: int) -> int:
    require(-32767 <= count <= 32767, 'Encoder count outside signed register range')
    return (0x8000 | -count) if count < 0 else count


def validate_pose(pose: dict, name: str) -> None:
    """Validate one complete taught pose; encoder counts are not model radians."""
    require(type(pose.get('schema_version')) is int and pose['schema_version'] == 1,
            'Unsupported pose schema')
    require(pose.get('name') == name and name in ('init', 'stand'), 'Pose name mismatch')
    require(pose.get('units') == 'encoder_counts' and pose.get('approximate_pose') is True
            and pose.get('mechanical_limits_verified') is False, 'Invalid pose semantics')
    rows = pose['joints']
    require([r['id'] for r in rows] == JOINT_IDS, 'Pose joint ID order mismatch')
    excluded = pose['excluded_servos']
    require([r['id'] for r in excluded] == [34], 'Mouth must remain excluded')
    for row in rows + excluded:
        require(type(row['id']) is int, 'Invalid servo ID')
        offset = row['offset_bytes']
        require(isinstance(offset, list) and len(offset) == 2
                and all(type(v) is int and 0 <= v <= 255 for v in offset), 'Invalid offset bytes')
    for row in rows:
        encoder_count(row['position_raw'])
    vector = pose['acceleration_reference_m_s2']
    require(len(vector) == 3 and all(type(v) in (int, float) and math.isfinite(v) for v in vector),
            'Invalid pose IMU reference')


def pose_offsets(pose: dict) -> dict[int, list[int]]:
    return {r['id']: r['offset_bytes'] for r in pose['joints'] + pose['excluded_servos']}


def load_pose(name: str) -> dict:
    require(name in POSE_FILES, 'Unknown pose name')
    pose = json.loads(POSE_FILES[name].read_text(encoding='utf-8'))
    validate_pose(pose, name)
    return pose


def validate_pose_pair(reference: dict, init: dict) -> None:
    validate_pose(reference, 'stand')
    validate_pose(init, 'init')
    require(pose_offsets(reference) == pose_offsets(init), 'Pose coordinate frame mismatch')


def load_pose_pair() -> tuple[dict, dict]:
    reference, init = load_pose('stand'), load_pose('init')
    validate_pose_pair(reference, init)
    return reference, init


def validate_capture(capture: dict, reference: dict) -> None:
    """Check fresh feedback directly, without constructing an obsolete motion plan."""
    servos = capture['servos']
    require([s['id'] for s in servos] == IDS, 'Capture must contain all 15 IDs exactly once in order')
    offsets = pose_offsets(reference)
    for servo in servos:
        require(servo['torque'] == servo['fault'] == 0, 'Capture is not torque-off/fault-free')
        require(servo['offset_bytes'] == offsets[servo['id']], 'Capture coordinate frame mismatch')
        encoder_count(servo['position_raw'])
    vectors = [capture['acceleration_mean'], capture['gyro_mean']]
    require(all(len(v) == 3 and all(math.isfinite(x) for x in v) for v in vectors), 'Invalid IMU vectors')


def checked_servo(data: dict, sid: int, offsets: dict) -> dict:
    r = {int(x['address'], 16): x['bytes'] for x in data['inspect']}
    require(r[0] == [3, 46, 0, 10, 31] and r[5][:2] == [sid, 0], f'ID {sid}: identity/baud mismatch')
    require(r[40] == [0], f'ID {sid}: torque is still enabled (register={r[40]}); previous release may be incomplete')
    require(r[65][0] == 0, f'ID {sid}: fault register=0x{r[65][0]:02x}')
    require(r[33] == [4], f'ID {sid}: mode register={r[33]}; expected [4]')
    require(r[31] == offsets.get(sid, [0, 0]), f'ID {sid}: coordinate offset changed; do not replay')
    position = data['position_raw']
    lo, hi = int.from_bytes(bytes(r[9][:2]), 'little'), int.from_bytes(bytes(r[9][2:]), 'little')
    encoder_count(position)
    require((lo, hi) == (0, 0) or 0 <= lo < hi <= 4095,
            f'ID {sid}: invalid device window {lo}..{hi}')
    require(r[55] == [1], f'ID {sid}: EEPROM must be locked for volatile multi-turn control')
    require(40 <= r[62][0] <= 85 and r[62][1] <= 60, f'ID {sid}: voltage/temperature rejected')
    return {'id': sid, 'position_raw': position, 'offset_bytes': r[31],
            'torque': 0, 'fault': 0, 'voltage_deci_v': r[62][0], 'temperature_c': r[62][1]}


def ensure_port_free(port: str) -> None:
    device = Path(port).resolve(strict=True)
    for fd in Path('/proc').glob('[0-9]*/fd/*'):
        try:
            if fd.resolve() == device:
                raise RuntimeError(f'{port} is already open by PID {fd.parts[2]}')
        except (FileNotFoundError, PermissionError):
            pass


def configure_uart(port: str) -> None:
    """Reinitialize the idle host UART to 1 Mbps, 8N1; transmit no servo bytes."""
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    previous = None
    try:
        previous = termios.tcgetattr(fd)
        attrs = termios.tcgetattr(fd)
        attrs[4] = attrs[5] = termios.B115200
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        time.sleep(0.05)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.B1000000 | termios.CS8 | termios.CLOCAL | termios.CREAD
        attrs[4] = attrs[5] = termios.B1000000
        attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
    except BaseException:
        if previous is not None:
            termios.tcsetattr(fd, termios.TCSANOW, previous)
        raise
    finally:
        os.close(fd)


@contextmanager
def uart_session(port: str, run: Path, sys_tty_root: Path = Path('/sys/class/tty')):
    """Keep native UART awake through probe open/close cycles; restore policy on exit."""
    ensure_port_free(port)
    control = sys_tty_root / Path(port).resolve().name / 'device/power/control'
    original = control.read_text().strip() if control.exists() else None
    require(original in (None, 'auto', 'on'), 'Unrecognized UART runtime power policy')
    try:
        if original is not None:
            control.write_text('on')
            require(control.read_text().strip() == 'on', 'UART runtime wake request failed')
        configure_uart(port)
        (run / 'uart-session.json').write_text(json.dumps({
            'port': port, 'baud': 1000000, 'host_reconfigured': True,
            'runtime_power_control': str(control) if original is not None else None,
            'original_power_policy': original, 'active_power_policy': 'on' if original is not None else None,
            'servo_bytes_sent': False,
        }, indent=2))
        yield
    finally:
        if original is not None:
            control.write_text(original)


class Session:
    def __init__(self) -> None:
        self.child: subprocess.Popen | None = None
        self.stopped = False

    def stop(self, signum: int, _frame: object) -> None:
        self.stopped = True
        if self.child is not None and self.child.poll() is None:
            # Only request a handled stop. Never SIGKILL an armed process.
            self.child.send_signal(signal.SIGTERM)

    def command(self, args: list[str], timeout: float = 10) -> subprocess.CompletedProcess:
        require(not self.stopped, 'Stop requested')
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True) as child:
            self.child = child
            try:
                out, err = child.communicate(timeout=timeout)
            except subprocess.TimeoutExpired:
                child.terminate()  # These commands are read-only/validation only.
                out, err = child.communicate(timeout=3)
                raise RuntimeError(f'Read-only command timed out: {args[0]}')
            finally:
                self.child = None
            require(child.returncode == 0 and not self.stopped, err.strip() or 'Command interrupted/failed')
            return subprocess.CompletedProcess(args, child.returncode, out, err)

    def capture(self, binary: Path, port: str, ref: dict, run: Path) -> dict:
        offsets = pose_offsets(ref)
        # Sample IMU first, then positions, minimizing the age of the joint snapshot.
        imu = self.command([str(binary / 'imu-probe'), '--samples', '150', '--hz', '50'])
        (run / 'imu.jsonl').write_text(imu.stdout)
        events = [json.loads(x) for x in imu.stdout.splitlines()]
        samples = [e['sample'] for e in events if e['event'] == 'sample']
        require(len(samples) == 150 and events[-1]['event'] == 'complete', 'Incomplete IMU capture')
        require(len({s['timestamp_count'] for s in samples}) == 150, 'Stale IMU capture')
        means = {key: [statistics.mean(s[key][i] for s in samples) for i in range(3)]
                 for key in ('acceleration_m_s2', 'angular_velocity_rad_s')}
        rounds = []
        for rnd in range(3):
            readings = []
            for sid in IDS:
                p = self.command([str(binary / 'servo-probe'), '--port', port, '--id', str(sid),
                                  '--timeout-ms', '100', '--inspect', '--read-position'])
                (run / f'before-{rnd}-{sid}.json').write_text(p.stdout)
                readings.append(checked_servo(json.loads(p.stdout), sid, offsets))
            rounds.append(readings)
        for i, sid in enumerate(IDS):
            values = [encoder_count(r[i]['position_raw']) for r in rounds]
            require(max(values) - min(values) <= 4, f'ID {sid}: moving during capture')
        result = {'captured_at': dt.datetime.now().astimezone().isoformat(),
                  'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
                  'servos': rounds[-1], 'acceleration_mean': means['acceleration_m_s2'],
                  'gyro_mean': means['angular_velocity_rad_s'],
                  'servo_probe_sha256': hashlib.sha256((binary / 'servo-probe').read_bytes()).hexdigest()}
        (run / 'capture.json').write_text(json.dumps(result, indent=2))
        return result

    def hold(self, command: list[str], run: Path, target: str = 'standing', *, round_trip: bool = False) -> int:
        require(not self.stopped, 'Stop requested before activation')
        released = False
        ready = False
        cycle_complete = False
        standing_observed = False
        standing_settled = False
        return_started = False
        tracking_failure = None
        controller_error = None
        release_error = None
        review_enabled = False
        review_started = review_recovered = review_rejected = 0
        last_sample = -1000
        with (BoundedLog(run / 'events.jsonl') as log,
              BoundedLog(run / 'milestones.jsonl', max_bytes=1024 * 1024) as milestones,
              (run / 'motion.stderr').open('w') as err):
            child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=err, text=True, bufsize=1)
            self.child = child
            try:
                if self.stopped:
                    child.terminate()
                for line in child.stdout:
                    event = json.loads(line)
                    # Preserve fault/review evidence independently of high-rate telemetry rotation.
                    if event.get('event') != 'cycle_sample':
                        milestones.write(line)
                    # Keep transition/fault events; retain 1 Hz standing telemetry.
                    keep = True
                    if event.get('phase') == 'standing' and event.get('event') == 'cycle_sample':
                        keep = event['elapsed_ms'] - last_sample >= 1000
                        if keep:
                            last_sample = event['elapsed_ms']
                    if keep:
                        log.write(line)
                    if round_trip and event.get('event') == 'cycle_sample':
                        if event.get('phase') == 'standing':
                            standing_observed = True
                            joints = event.get('servos', [])
                            settled = bool(joints) and all(
                                type(j.get('error_counts')) is int
                                and type(j.get('settled_limit_counts')) is int
                                and 0 <= abs(j['error_counts']) <= j['settled_limit_counts']
                                and j.get('fault') == 0 and j.get('torque') == 1
                                for j in joints)
                            if settled and not standing_settled:
                                print('Standing target reached; completing the hold before return.', flush=True)
                            standing_settled |= settled
                        elif event.get('phase') == 'lowering':
                            # Native lowering is entered only after a successful stand dwell.
                            return_started = True
                            standing_settled = True
                    if round_trip and event.get('event') == 'segment_complete':
                        if event.get('direction') == 'return':
                            return_started = standing_settled = True
                        print(f"{event['direction']} segment {event['index'] + 1} completed.", flush=True)
                    if round_trip and event.get('event') == 'cycle_complete':
                        cycle_complete = event.get('return_reference_reached') is True
                        ready = cycle_complete
                        if cycle_complete:
                            return_started = standing_settled = True
                        print('Finite cycle finished; checking torque release.', flush=True)
                    if event.get('event') == 'standing_ready':
                        ready = True
                        print(f'{target.capitalize()} target reached. Holding until Ctrl+C or --stop.', flush=True)
                    if event.get('event') == 'tracking_failure':
                        tracking_failure = event
                        for joint in event['joints']:
                            print(f"Tracking stopped: ID {joint['id']}, target {joint['target_raw']}, "
                                  f"feedback {joint['position_raw']}, error {joint['error_counts']:+d} counts; "
                                  f"limit {joint.get('settled_limit_counts', event['settled_limit_counts'])}, waited {event['waited_ms']} ms, "
                                  f"path {event['fraction']:.1%}.", flush=True)
                    if event.get('event') == 'encoder_review_policy':
                        review_enabled = event.get('enabled') is True
                    if event.get('event') == 'encoder_review_started':
                        review_started += 1
                        print(f"Encoder status 2 on ID {event['id']}; targets frozen for bounded review.", flush=True)
                    if event.get('event') == 'encoder_review_recovered':
                        review_recovered += 1
                        print(f"ID {event['id']}: two healthy reads confirmed; resuming ({event['elapsed_ms']} ms).", flush=True)
                    if event.get('event') == 'encoder_review_rejected':
                        review_rejected += 1
                    if event.get('event') == 'released':
                        released = event['torque_off_confirmed']
                        controller_error = event.get('cycle_error')
                        release_error = event.get('release_error')
                        if release_error:
                            print(f'Release failed: {release_error}', flush=True)
                code = child.wait()
            finally:
                if child.poll() is None:
                    child.terminate()
                    # Drain stdout so cleanup can finish even after a local logging error.
                    child.communicate()
                self.child = None
                child.stdout.close()
        # Capture/validation can fail before the controller emits `released`.
        # Preserve the cause without inferring torque-off from absent events.
        stderr_text = (run / 'motion.stderr').read_text().strip()
        if code != 0 and controller_error is None:
            controller_error = stderr_text or f'Controller exited with code {code} without an error event'
        if round_trip and code == 0 and not self.stopped and not cycle_complete:
            code = 1
            controller_error = controller_error or 'Missing completion of the return to init'
        summary = {'target': target, 'target_reached': ready,
                   'standing_reached': ready and target == 'standing', 'exit_code': code, 'stop_requested': self.stopped,
                   'torque_off_confirmed': released, 'automatic_return': False,
                   'controller_error': controller_error, 'tracking_failure': tracking_failure,
                   'release_error': release_error,
                   'encoder_review_enabled': review_enabled,
                   'encoder_events_observed': review_started,
                   'encoder_events_recovered': review_recovered,
                   'encoder_review_rejections': review_rejected}
        if round_trip:
            summary.update(round_trip_completed=cycle_complete,
                           returned_to_init=cycle_complete, automatic_return=True,
                           standing_phase_observed=standing_observed,
                           standing_reached=standing_settled,
                           standing_hold_completed=return_started,
                           return_started=return_started)
        (run / 'result.json').write_text(json.dumps(summary, indent=2))
        print(json.dumps(summary), flush=True)
        if code != 0 and stderr_text:
            print(stderr_text, file=sys.stderr)
        if not released:
            raise RuntimeError('Torque-off not confirmed; support the robot and switch off servo power if needed')
        return 130 if self.stopped else code


class BoundedLog:
    """At most five files of max_bytes each; file errors propagate to cleanup."""
    def __init__(self, path: Path, max_bytes: int = 4 * 1024 * 1024) -> None:
        self.path, self.max_bytes = path, max_bytes
        self.file = path.open('w')

    def __enter__(self) -> BoundedLog:
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def write(self, line: str) -> None:
        if self.file.tell() + len(line.encode()) > self.max_bytes:
            self.file.close()
            for i in range(4, 0, -1):
                src = self.path if i == 1 else Path(f'{self.path}.{i - 1}')
                if src.exists():
                    src.replace(Path(f'{self.path}.{i}'))
            self.file = self.path.open('w')
        self.file.write(line)
        self.file.flush()

    def close(self) -> None:
        self.file.close()


def motion_paths(root: Path | None = None) -> tuple[Path, Path, Path]:
    """Keep one lock/state identity across the launcher and read-only diagnostics."""
    base = (ROOT if root is None else root) / 'tmp/standing'
    return base, base / 'stand.lock', base / 'stand-state.json'


def process_token(pid: int) -> str:
    # comm can contain spaces and parentheses; starttime is field 22.
    return Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]


def script_owner_matches(argv: list[bytes], cwd: Path, script: Path) -> bool:
    return any((cwd / os.fsdecode(arg)).resolve() == script.resolve() for arg in argv if arg)


def request_stop(state: Path, lock: Path, *, owner_script: Path = Path(__file__)) -> int:
    with lock.open('a+') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            data = json.loads(state.read_text())
            pid = data['pid']
            require(process_token(pid) == data['starttime'], 'Stale PID; not signalling another process')
            argv = Path(f'/proc/{pid}/cmdline').read_bytes().split(b'\0')
            cwd = Path(f'/proc/{pid}/cwd').resolve()
            require(script_owner_matches(argv, cwd, owner_script),
                    'PID does not belong to this standing script')
            os.kill(pid, signal.SIGTERM)
            print('Stop requested; waiting for controller cleanup.', flush=True)
            for _ in range(100):
                try:
                    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    result = Path(data['run']) / 'result.json'
                    require(result.exists(), f'Controller exited without a release result; inspect {data["run"]}')
                    outcome = json.loads(result.read_text())
                    require(outcome['torque_off_confirmed'], 'Torque-off not confirmed')
                    print('Torque-off confirmed. The stop request does not command a return.')
                    return 0
                except BlockingIOError:
                    time.sleep(0.1)
            raise RuntimeError('Stop is pending; inspect controller/logs. Do not force-kill an armed controller.')
        print('Standing script is not running. This does not inspect physical torque state.')
        return 0


def outward_points(start: list[int], end: list[int]) -> tuple[list[list[int]], list[int]]:
    """Hip lead, knee follow, then overlapping whole-body completion. O(14*N)."""
    def prefix(hip: int, knee: int) -> list[int]:
        caps = {12: hip, 22: hip, 13: knee, 23: knee}
        return [a + (1 if b > a else -1) * min(abs(b-a), caps.get(sid, 0))
                for sid, a, b in zip(JOINT_IDS, start, end)]

    first, second = prefix(16, 0), prefix(64, 48)
    remaining = max(abs(b-a) for a, b in zip(second, end))
    segments = max(1, math.ceil(remaining / 128))
    require(segments <= 12, 'Supported path exceeds 14 segments')
    # Reference timing only; Rust applies fine-step timing and the selected speed.
    duration = min(3000, (33000 // segments // 40) * 40)
    tail = [[round(a+(b-a)*k/segments) for a, b in zip(second, end)]
            for k in range(1, segments+1)]
    return [first, second] + tail, [1000, 1000] + [duration]*segments


def make_sequence(capture: dict, reference: dict, init: dict, target: str) -> dict:
    require(target in ('stand', 'init'), 'Unknown pose target')
    validate_capture(capture, reference)
    validate_pose_pair(reference, init)
    start = [encoder_count(s['position_raw']) for s in capture['servos'][:-1]]
    end = [encoder_count(s['position_raw']) for s in (reference if target == 'stand' else init)['joints']]
    require(max(abs(b-a) for a,b in zip(start,end)) <= 1536,
                  'Supported path exceeds 1536-count displacement')
    if target == 'stand':
        positions, durations = outward_points(start, end)
    else:
        # Reverse the same hip/knee/ankle ordering for controlled retraction.
        forward, forward_ms = outward_points(end, start)
        positions = list(reversed([end] + forward[:-1]))
        durations = list(reversed(forward_ms))
    previous = start
    for point, duration in zip(positions, durations):
        for a, b in zip(previous, point):
            require(-32767 <= b <= 32767 and abs(b-a) <= 128
                          and abs(b-a)*1000 <= 50*duration,
                          'Supported segment exceeds existing range/delta/speed checks')
        previous = point
    require(previous == end, 'Path endpoint mismatch')
    require(2*sum(durations)+3000 <= 75000, 'Supported path exceeds 75s budget')
    a = capture['acceleration_mean']
    return {'version':1, 'multiturn':True, 'source':f'supported feet-clear target={target}; fresh={capture["captured_at"]}',
            'start':[{'id':sid,'position_raw':encoder_word(p)} for sid,p in zip(JOINT_IDS,start)],
            'waypoints':[{'positions':[{'id':sid,'position_raw':encoder_word(p)} for sid,p in zip(JOINT_IDS,point)],
                          'duration_ms':duration,'acceleration':list(a)}
                         for point,duration in zip(positions,durations)],
            'hold_ms':3000,'acceleration_start':list(a),'gyro_bias':list(capture['gyro_mean'])}


def make_round_trip(capture: dict, reference: dict, init: dict) -> dict:
    outward = make_sequence(capture, reference, init, 'stand')
    return_capture = copy.deepcopy(capture)
    for servo, target in zip(return_capture['servos'][:-1], init['joints']):
        servo['position_raw'] = target['position_raw']
    return_capture['acceleration_mean'] = list(capture['acceleration_mean'])
    return_capture['gyro_mean'] = list(capture['gyro_mean'])
    backward = make_sequence(return_capture, reference, init, 'stand')
    outward['return_path'] = {'start': backward['start'], 'waypoints': backward['waypoints'],
                              'acceleration_start': backward['acceleration_start']}
    return outward


def speed_multiplier(value: str) -> float:
    """Bounded movement scaling; endpoints, hold and tracking guards stay unchanged."""
    try:
        speed = float(value)
    except ValueError as error:
        raise argparse.ArgumentTypeError('speed must be a number in 1.0..32.0') from error
    if not math.isfinite(speed) or not 1.0 <= speed <= 32.0:
        raise argparse.ArgumentTypeError('speed must be finite and in 1.0..32.0')
    return speed


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--target', choices=('stand','init','cycle'), default='stand')
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument('--check',action='store_true',help='Read-only capture and dry-run validation')
    action.add_argument('--execute',action='store_true',help='Move and hold; cycle instead returns to init and releases')
    action.add_argument('--stop',action='store_true',help='Release torque; does not return to init')
    parser.add_argument('--speed', type=speed_multiplier, default=1.0,
                        help='Smooth movement speed multiplier 1.0..32.0 (default: 1.0); tracking and hold unchanged')
    parser.add_argument('--port',default='/dev/ttyS1')
    parser.add_argument('--binary-dir',type=Path,default=ROOT/'bin')
    parser.add_argument('--encoder-review', action='store_true',
                        help='Experimental bounded status-2 review; supported finite cycle only')
    args = parser.parse_args(argv)
    if args.stop and args.speed != 1.0:
        parser.error('--speed applies only to --check or --execute')
    if args.encoder_review and (args.target != 'cycle' or args.stop):
        parser.error('--encoder-review requires --target cycle with --check or --execute')
    return args


def probe_command(args: argparse.Namespace, sequence: Path) -> list[str]:
    command = [str(args.binary_dir/'servo-probe'), '--port', args.port, '--timeout-ms', '50',
               '--pose-sequence', str(sequence), '--supported-pose-pair']
    if args.speed != 1.0:
        command += ['--supported-speed', str(args.speed)]
    if args.encoder_review:
        command.append('--supported-encoder-review')
    if args.target != 'cycle':
        command.append('--stay-standing')
    return command


def main() -> int:
    args = parse_args()
    require(sys.platform=='linux','Run on the AX Linux board')
    base,lock,state=motion_paths()
    base.mkdir(parents=True,exist_ok=True)
    if args.stop:
        return request_stop(state,lock,owner_script=Path(__file__))
    args.binary_dir=args.binary_dir.resolve()
    for name in ('servo-probe','imu-probe'):
        require(os.access(args.binary_dir/name,os.X_OK),f'Missing executable {args.binary_dir/name}')
    ref,init=load_pose_pair()
    motion_config=load_motion_config()
    with lock.open('a+') as handle:
        fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
        run=base/(dt.datetime.now().strftime('supported-%Y%m%d-%H%M%S')+f'-{os.getpid()}')
        run.mkdir()
        state.write_text(json.dumps({'pid':os.getpid(),'starttime':process_token(os.getpid()),'run':str(run)}))
        session=Session()
        for sig in (signal.SIGINT,signal.SIGTERM,signal.SIGHUP):signal.signal(sig,session.stop)
        print(f'Fresh supported capture; logs: {run}',flush=True)
        with uart_session(args.port,run):
            capture=session.capture(args.binary_dir,args.port,ref,run)
            plan=(make_round_trip(capture,ref,init) if args.target=='cycle'
                  else make_sequence(capture,ref,init,args.target))
            plan.update(motion_config)
            plan['source'] += f'; supported_encoder_review={args.encoder_review}; speed_multiplier={args.speed}; smooth=True'
            sequence=run/'sequence.json';sequence.write_text(json.dumps(plan,indent=2)+'\n')
            command=probe_command(args, sequence)
            validated=session.command(command+['--dry-run'])
            (run/'validation.json').write_text(validated.stdout)
            if args.check:
                print('Checks passed. No servo targets or torque written.',flush=True)
                return 0
            step_limit=8
            print(f'Movement speed: {args.speed:g}x; smooth=True; max step {step_limit} counts; '
                  f'per-ID settled tolerances {plan["settled_error_counts"]}; hard limit 32 counts; settle wait 300 ms.', flush=True)
            if args.target=='cycle':
                print('Moving to stand, holding 3s, then returning to saved init and releasing.',flush=True)
            else:
                print(f'Moving to {args.target} with body supported and feet clear. Ctrl+C releases torque.',flush=True)
            return session.hold(command,run,'standing' if args.target=='stand' else args.target,
                                round_trip=args.target=='cycle')


if __name__=='__main__':
    try:
        sys.exit(main())
    except (RuntimeError,OSError,ValueError,KeyError,subprocess.SubprocessError) as error:
        print(f'Init/stand transition stopped: {error}',file=sys.stderr)
        sys.exit(1)
