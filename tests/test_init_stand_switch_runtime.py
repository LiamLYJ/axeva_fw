"""Hardware-free standing launcher tests. All temporary evidence stays in repo tmp/."""
import copy
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import signal
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('init_stand_switch', ROOT / 'scripts/init_stand_switch.py')
stand = importlib.util.module_from_spec(spec)
spec.loader.exec_module(stand)


class SwitchRuntimeTests(unittest.TestCase):
    def setUp(self):
        self.ref = stand.load_pose('stand')
        offsets = stand.pose_offsets(self.ref)
        positions = {x['id']: x['position_raw'] for x in self.ref['joints']}
        self.capture = {'captured_at': 'deterministic fixture', 'acceleration_mean': self.ref['acceleration_reference_m_s2'],
                        'gyro_mean': [0.0, 0.0, 0.0], 'servos': [
                            {'id': sid, 'position_raw': positions.get(sid, 240), 'offset_bytes': offsets.get(sid, [0, 0]),
                             'torque': 0, 'fault': 0} for sid in stand.IDS]}
        (ROOT / 'tmp').mkdir(exist_ok=True)

    def test_merged_entry_requires_explicit_action(self):
        with patch('sys.stderr',new=io.StringIO()),self.assertRaises(SystemExit):
            stand.parse_args([])
        args=stand.parse_args(['--check'])
        self.assertEqual(args.target,'stand')
        self.assertTrue(stand.parse_args(['--stop']).stop)

    def test_uart_session_restores_power_policy_on_success_or_error(self):
        for fail in (False, True):
            with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
                run = Path(folder)
                control = run / 'sys/ttyS1/device/power/control'
                control.parent.mkdir(parents=True)
                control.write_text('auto')
                with patch.object(stand, 'ensure_port_free'), patch.object(stand, 'configure_uart') as configure:
                    try:
                        with stand.uart_session('/dev/ttyS1', run, run / 'sys'):
                            self.assertEqual(control.read_text(), 'on')
                            if fail: raise RuntimeError('operation failed')
                    except RuntimeError:
                        self.assertTrue(fail)
                    configure.assert_called_once_with('/dev/ttyS1')
                self.assertEqual(control.read_text(), 'auto')
                self.assertFalse(json.loads((run / 'uart-session.json').read_text())['servo_bytes_sent'])

    def test_failed_uart_setup_restores_policy_and_never_enters_motion(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            control = run / 'sys/ttyS1/device/power/control'
            control.parent.mkdir(parents=True)
            control.write_text('auto')
            with patch.object(stand, 'ensure_port_free'), patch.object(stand, 'configure_uart', side_effect=RuntimeError('setup failed')):
                with self.assertRaisesRegex(RuntimeError, 'setup failed'):
                    with stand.uart_session('/dev/ttyS1', run, run / 'sys'):
                        self.fail('must not reach hardware operation')
            self.assertEqual(control.read_text(), 'auto')


    def test_init_completion_is_not_reported_as_standing(self):
        fixture="import json\nprint(json.dumps({'event':'standing_ready'}))\nprint(json.dumps({'event':'released','torque_off_confirmed':True}))\n"
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            run=Path(folder);self.assertEqual(stand.Session().hold([sys.executable,'-c',fixture],run,'init'),0)
            result=json.loads((run/'result.json').read_text())
            self.assertTrue(result['target_reached']);self.assertFalse(result['standing_reached']);self.assertEqual(result['target'],'init')
        self.assertEqual(stand.parse_args(['--check']).target,'stand')
        self.assertEqual(stand.parse_args(['--check','--target','init']).target,'init')

    def test_finite_supported_cycle_requires_pinned_return_completion(self):
        for completed in (True, False):
            events=[{'event':'cycle_sample','phase':'standing','elapsed_ms':1000}]
            if completed:events.append({'event':'cycle_complete','return_reference_reached':True})
            events.append({'event':'released','torque_off_confirmed':True})
            fixture='import json\nfor e in '+repr(events)+': print(json.dumps(e))\n'
            with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
                run=Path(folder)
                code=stand.Session().hold([sys.executable,'-c',fixture],run,'cycle',round_trip=True)
                result=json.loads((run/'result.json').read_text())
                self.assertEqual(code,0 if completed else 1)
                self.assertEqual(result['round_trip_completed'],completed)
                self.assertEqual(result['returned_to_init'],completed)
                self.assertTrue(result['torque_off_confirmed'])
                self.assertTrue(result['automatic_return'])

    def test_cycle_reports_reached_stand_when_return_faults(self):
        cases=[('rising',0,False,False),('standing',17,False,False),
               ('standing',16,True,False),('lowering',0,True,True)]
        for phase,error,reached,returning in cases:
            events=[{'event':'cycle_sample','phase':phase,'elapsed_ms':1000,
                     'servos':[{'id':14,'error_counts':error,'settled_limit_counts':16,'fault':0,'torque':1}]},
                    {'event':'released','torque_off_confirmed':True,'cycle_error':'ID 14 status 2'}]
            fixture='import json\nfor e in '+repr(events)+': print(json.dumps(e))\nraise SystemExit(1)\n'
            with self.subTest(phase=phase,error=error),tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
                run=Path(folder)
                self.assertEqual(stand.Session().hold([sys.executable,'-c',fixture],run,'cycle',round_trip=True),1)
                result=json.loads((run/'result.json').read_text())
                self.assertEqual(result['standing_reached'],reached)
                self.assertEqual(result['return_started'],returning)
                self.assertEqual(result['standing_hold_completed'],returning)
                self.assertFalse(result['round_trip_completed'])
                self.assertFalse(result['returned_to_init'])
                self.assertFalse(result['target_reached'])
                self.assertTrue(result['torque_off_confirmed'])

    def test_encoder_reviews_remain_visible_in_successful_cycle_results(self):
        events=[{'event':'encoder_review_policy','enabled':True},
                {'event':'encoder_review_started','id':14},
                {'event':'encoder_review_recovered','id':14,'elapsed_ms':42},
                {'event':'cycle_complete','return_reference_reached':True},
                {'event':'released','torque_off_confirmed':True}]
        fixture='import json\nfor e in '+repr(events)+': print(json.dumps(e))\n'
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            run=Path(folder)
            self.assertEqual(stand.Session().hold([sys.executable,'-c',fixture],run,'cycle',round_trip=True),0)
            result=json.loads((run/'result.json').read_text())
            self.assertTrue(result['round_trip_completed'])
            self.assertTrue(result['encoder_review_enabled'])
            self.assertEqual(result['encoder_events_observed'],1)
            self.assertEqual(result['encoder_events_recovered'],1)
            self.assertEqual(result['encoder_review_rejections'],0)

    def test_stop_checks_requested_launcher_identity(self):
        cwd=ROOT
        argv=[b'python3',b'scripts/init_stand_switch.py',b'--execute']
        self.assertTrue(stand.script_owner_matches(argv,cwd,ROOT/'scripts/init_stand_switch.py'))
        self.assertFalse(stand.script_owner_matches(argv,cwd,ROOT/'scripts/unrelated.py'))
        self.assertFalse(stand.script_owner_matches([b'python3',b'other.py'],cwd,ROOT/'scripts/init_stand_switch.py'))


    def test_multi_byte_status_checks_fault_byte_not_entire_block(self):
        r = {0: [3, 46, 0, 10, 31], 5: [10, 0, 253, 1], 9: [0, 0, 255, 15],
             31: [0, 0], 33: [4], 40: [0], 55: [1], 65: [0, 0, 7, 4], 62: [85, 35]}
        def data():
            return {'position_raw': 1000, 'inspect': [{'address': hex(a), 'bytes': b} for a, b in r.items()]}
        self.assertEqual(stand.checked_servo(data(), 10, {})['fault'], 0)
        r[65][0] = 2
        with self.assertRaises(RuntimeError): stand.checked_servo(data(), 10, {})
        r[65][0] = 0
        r[62][0] = 86
        with self.assertRaises(RuntimeError): stand.checked_servo(data(), 10, {})

    def test_preflight_distinguishes_residual_torque_fault_and_mode(self):
        regs = {0: [3,46,0,10,31], 5: [32,0,253,1], 9: [0,0,255,15],
                31: [0,0], 33: [4], 40: [0], 55: [1], 65: [0,0,0,0], 62: [84,30]}
        for reg, value, expected in ((40, [1], 'torque is still enabled'),
                                      (65, [2,0,0,0], 'fault register=0x02'),
                                      (33, [3], 'mode register=')):
            with self.subTest(register=reg):
                changed = copy.deepcopy(regs)
                changed[reg] = value
                data = {'position_raw': 21, 'inspect': [{'address': hex(a), 'bytes': b} for a,b in changed.items()]}
                with self.assertRaisesRegex(RuntimeError, expected):
                    stand.checked_servo(data, 32, {})

    def test_release_failure_preserves_both_motion_and_cleanup_causes(self):
        event = {'event': 'released', 'torque_off_confirmed': False,
                 'cycle_error': 'no valid reply for ID 10; received: ',
                 'release_error': 'TORQUE OFF NOT CONFIRMED for IDs [33, 32]'}
        fixture = 'import json\n' + f'print(json.dumps({event!r}), flush=True)\nraise SystemExit(1)\n'
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            with self.assertRaisesRegex(RuntimeError, 'Torque-off not confirmed'):
                stand.Session().hold([sys.executable, '-c', fixture], run)
            result = json.loads((run / 'result.json').read_text())
            self.assertEqual(result['controller_error'], event['cycle_error'])
            self.assertEqual(result['release_error'], event['release_error'])
            self.assertFalse(result['torque_off_confirmed'])

    def test_pre_arm_failure_preserves_stderr_without_claiming_release(self):
        for message in ('ID 24: READ 0x28 status 2; raw_rx=FF FF 18 03 02 00 E2', ''):
            fixture = f'import sys\nprint({message!r}, file=sys.stderr)\nraise SystemExit(1)\n'
            with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
                run = Path(folder)
                with self.assertRaisesRegex(RuntimeError, 'Torque-off not confirmed'):
                    stand.Session().hold([sys.executable, '-c', fixture], run)
                result = json.loads((run / 'result.json').read_text())
                self.assertFalse(result['torque_off_confirmed'])
                self.assertFalse(result['standing_reached'])
                self.assertEqual(result['controller_error'], message or 'Controller exited with code 1 without an error event')

    def test_release_event_error_remains_primary_over_stderr(self):
        event = {'event': 'released', 'torque_off_confirmed': True, 'cycle_error': 'tracking stopped'}
        fixture = f'import json,sys\nprint(json.dumps({event!r}))\nprint("outer controller error",file=sys.stderr)\nraise SystemExit(1)\n'
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            self.assertEqual(stand.Session().hold([sys.executable, '-c', fixture], run), 1)
            self.assertEqual(json.loads((run / 'result.json').read_text())['controller_error'], 'tracking stopped')

    def test_capture_uses_signed_feedback_and_checks_volatile_mode_prerequisites(self):
        regs = {0: [3,46,0,10,31], 5: [12,0,253,1], 9: [0,0,255,15],
                31: [152,7], 33: [4], 40: [0], 55: [1], 65: [0,0,0,0], 62: [82,41]}
        offsets = {12: [152,7]}
        for window in ([0,0,255,15], [0,0,0,0]):
            regs[9] = window
            for raw, signed in ((32782, -14), (4111, 4111), (65535, -32767), (32767, 32767)):
                data = {'position_raw': raw, 'inspect': [{'address': hex(a), 'bytes': b} for a,b in regs.items()]}
                row = stand.checked_servo(data, 12, offsets)
                self.assertEqual(stand.encoder_count(row['position_raw']), signed)
        regs[55] = [0]
        with self.assertRaisesRegex(RuntimeError, 'EEPROM must be locked'):
            stand.checked_servo({'position_raw':4111, 'inspect':[{'address':hex(a),'bytes':b} for a,b in regs.items()]},12,offsets)

    def test_rotated_logs_are_bounded(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            path = Path(folder) / 'events.jsonl'
            log = stand.BoundedLog(path, max_bytes=40)
            for i in range(100): log.write(json.dumps({'n': i}) + '\n')
            log.close()
            files = list(Path(folder).glob('events.jsonl*'))
            self.assertEqual(len(files), 5)
            self.assertLessEqual(sum(f.stat().st_size for f in files), 200)
            self.assertIn('99', path.read_text())

    def test_critical_events_survive_telemetry_rotation(self):
        started = {'event': 'encoder_review_started', 'id': 12,
                   'target_raw': 2048, 'raw_rx': 'fault evidence'}
        confirmed = [{'event': 'encoder_review_sample', 'id': 12,
                      'sample_index': i, 'position_raw': 2048,
                      'target_raw': 2048, 'bytes': [0, 1, 2]} for i in (1, 2)]
        recovered = {'event': 'encoder_review_recovered', 'id': 12, 'elapsed_ms': 50}
        released = {'event': 'released', 'torque_off_confirmed': True}
        critical = [started, *confirmed, recovered, released]
        events = critical[:-1] + [{'event': 'cycle_sample', 'phase': 'rising',
                                  'elapsed_ms': i, 'padding': 'x' * 80}
                                 for i in range(100)] + [released]
        fixture = f'import json\nfor event in {events!r}: print(json.dumps(event), flush=True)\n'
        original_log = stand.BoundedLog
        def small_telemetry(path, max_bytes=4 * 1024 * 1024):
            return original_log(path, max_bytes=256 if path.name == 'events.jsonl' else max_bytes)
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            with patch.object(stand, 'BoundedLog', side_effect=small_telemetry), patch('sys.stdout', new=io.StringIO()):
                self.assertEqual(stand.Session().hold([sys.executable, '-c', fixture], run), 0)
            telemetry = ''.join(p.read_text() for p in run.glob('events.jsonl*'))
            self.assertNotIn('fault evidence', telemetry)
            milestones = [json.loads(line) for line in (run / 'milestones.jsonl').read_text().splitlines()]
            self.assertEqual(milestones, critical)
            result = json.loads((run / 'result.json').read_text())
            self.assertEqual(result['encoder_events_observed'], 1)
            self.assertEqual(result['encoder_events_recovered'], 1)
            self.assertTrue(result['torque_off_confirmed'])

    def test_critical_log_failure_terminates_child_and_closes_logs(self):
        original_log = stand.BoundedLog
        opened = []
        class FailingLog(original_log):
            def write(self, line):
                raise OSError('critical log unavailable')
        def log_factory(path, max_bytes=4 * 1024 * 1024):
            log = (FailingLog if path.name == 'milestones.jsonl' else original_log)(path, max_bytes)
            opened.append(log)
            return log
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            marker = run / 'child-cleanup'
            fixture = f"""import json, signal, time
from pathlib import Path
def stop(*args):
    Path({str(marker)!r}).write_text('cleanup executed')
    raise SystemExit(0)
signal.signal(signal.SIGTERM, stop)
print(json.dumps({{'event':'standing_ready'}}), flush=True)
while True: time.sleep(0.01)
"""
            session = stand.Session()
            with patch.object(stand, 'BoundedLog', side_effect=log_factory):
                with self.assertRaisesRegex(OSError, 'critical log unavailable'):
                    session.hold([sys.executable, '-c', fixture], run)
            self.assertIsNone(session.child)
            self.assertEqual(marker.read_text(), 'cleanup executed')
            self.assertTrue(all(log.file.closed for log in opened))
            self.assertFalse((run / 'result.json').exists())

    def test_launcher_reports_reached_and_verified_release(self):
        fixture = '''import json
print(json.dumps({'event':'standing_ready'}),flush=True)
print(json.dumps({'event':'released','torque_off_confirmed':True}),flush=True)
'''
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            run = Path(folder)
            self.assertEqual(stand.Session().hold([sys.executable, '-c', fixture], run), 0)
            result = json.loads((run / 'result.json').read_text())
            self.assertTrue(result['standing_reached'])
            self.assertTrue(result['torque_off_confirmed'])
            self.assertFalse(result['automatic_return'])

    def test_handled_stop_is_forwarded_and_release_reported(self):
        fixture = """import json, signal, time
stopped = False
def stop(*args):
    global stopped
    stopped = True
signal.signal(signal.SIGTERM, stop)
print(json.dumps({'event':'standing_ready'}),flush=True)
while not stopped: time.sleep(0.01)
print(json.dumps({'event':'released','torque_off_confirmed':True}),flush=True)
"""
        session = stand.Session()
        timer = threading.Timer(0.5, lambda: session.stop(signal.SIGTERM, None))
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            timer.start()
            try:
                self.assertEqual(session.hold([sys.executable, '-c', fixture], Path(folder)), 130)
                self.assertTrue(json.loads((Path(folder) / 'result.json').read_text())['torque_off_confirmed'])
            finally:
                timer.cancel()
                timer.join()

    def test_tracking_failure_is_preserved_without_claiming_standing(self):
        for per_joint_limit in (None, 20):
            limit = per_joint_limit or 16
            failure = {'event': 'tracking_failure', 'phase': 'rising', 'fraction': 0.2906667,
                       'settled_limit_counts': 16, 'hard_limit_counts': 32, 'waited_ms': 301,
                       'joints': [{'id': 23, 'target_raw': 2152, 'position_raw': 2153 + limit,
                                   'error_counts': limit + 1}]}
            if per_joint_limit is not None:
                failure['joints'][0]['settled_limit_counts'] = per_joint_limit
            fixture = 'import json\n'
            fixture += f'print(json.dumps({failure!r}), flush=True)\n'
            fixture += "print(json.dumps({'event':'released','torque_off_confirmed':True,'cycle_error':'tracking failed'}),flush=True)\n"
            fixture += 'raise SystemExit(1)\n'
            with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
                run = Path(folder)
                with patch('sys.stdout', new_callable=io.StringIO) as output:
                    self.assertEqual(stand.Session().hold([sys.executable, '-c', fixture], run), 1)
                self.assertIn(f'limit {limit}, waited 301 ms', output.getvalue())
                result = json.loads((run / 'result.json').read_text())
                self.assertEqual(result['tracking_failure'], failure)
                self.assertEqual(result['controller_error'], 'tracking failed')
                self.assertFalse(result['standing_reached'])
                self.assertTrue(result['torque_off_confirmed'])

    def test_launcher_does_not_claim_release_if_controller_dies(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as folder:
            with self.assertRaisesRegex(RuntimeError, 'Torque-off not confirmed'):
                stand.Session().hold([sys.executable, '-c', 'raise SystemExit(7)'], Path(folder))


if __name__ == '__main__':
    unittest.main()
