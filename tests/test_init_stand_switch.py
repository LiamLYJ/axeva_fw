"""Pure planner checks; never open a serial port."""
import copy
import fcntl
import tempfile
import types
import json
from unittest import mock
from pathlib import Path
import sys
import unittest

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
import init_stand_switch as pose

class SupportedPoseTests(unittest.TestCase):
    def setUp(self):
        self.ref,self.init_pose=pose.load_pose_pair()
        self.init={'captured_at':'fixture','acceleration_mean':self.init_pose['acceleration_reference_m_s2'],
                   'gyro_mean':[0.,0.,0.], 'servos':[dict(r,torque=0,fault=0) for r in self.init_pose['joints']]
                   +[dict(self.init_pose['excluded_servos'][0],position_raw=239,torque=0,fault=0)]}
        (ROOT/'tmp').mkdir(exist_ok=True)

    def test_speed_is_bounded_finite_and_defaults_to_validated_timing(self):
        base=pose.parse_args(['--target','cycle','--execute'])
        self.assertEqual(base.speed,1.0)
        self.assertNotIn('--supported-speed',pose.probe_command(base,Path('sequence.json')))
        for target in ['stand','init','cycle']:
            for value in ['1','1.25','1.5','2','2.5','3','4','5','6','7','7.5','8','10','12','15.5','16','24','32']:
                args=pose.parse_args(['--target',target,'--check','--speed',value])
                self.assertEqual(args.speed,float(value))
                command=pose.probe_command(args,Path('sequence.json'))
                if args.speed!=1.0:
                    i=command.index('--supported-speed')
                    self.assertEqual(float(command[i+1]),float(value))
        args=pose.parse_args(['--target','cycle','--execute','--speed','1.25','--encoder-review'])
        self.assertIn('--supported-encoder-review',pose.probe_command(args,Path('sequence.json')))
        for value in ['0','-1','0.99','32.01','nan','inf','-inf','fast']:
            with self.subTest(value=value),mock.patch('sys.stderr'),self.assertRaises(SystemExit):
                pose.parse_args(['--check','--speed',value])
        with mock.patch('sys.stderr'),self.assertRaises(SystemExit):
            pose.parse_args(['--stop','--speed','1.5'])

    def test_shared_lock_and_stop_owner(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            root=Path(folder)
            with mock.patch.object(pose,'ROOT',root),mock.patch.object(pose.sys,'platform','linux'):
                base,lock,state=pose.motion_paths();base.mkdir(parents=True)
                self.assertEqual(lock.name,'stand.lock')
                self.assertEqual(state.name,'stand-state.json')
                with lock.open('a+') as first,lock.open('a+') as second:
                    fcntl.flock(first,fcntl.LOCK_EX|fcntl.LOCK_NB)
                    with self.assertRaises(BlockingIOError):fcntl.flock(second,fcntl.LOCK_EX|fcntl.LOCK_NB)
                args=pose.parse_args(['--stop'])
                with mock.patch.object(pose,'parse_args',return_value=args),mock.patch.object(pose,'request_stop',return_value=0) as stop,mock.patch.object(pose,'Session') as session:
                    self.assertEqual(pose.main(),0)
                stop.assert_called_once_with(state,lock,owner_script=Path(pose.__file__))
                session.assert_not_called()

    def test_check_entry_captures_validates_but_never_holds_or_controls(self):
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            root=Path(folder);args=pose.parse_args(['--check','--target','cycle','--speed','32'])
            session=mock.Mock()
            session.capture.return_value=self.init
            session.command.return_value=types.SimpleNamespace(stdout='{"dry_run":true,"profile":{"smooth":true}}')
            with mock.patch.object(pose,'ROOT',root),mock.patch.object(pose.sys,'platform','linux'),mock.patch.object(pose,'parse_args',return_value=args),mock.patch.object(pose.os,'access',return_value=True),mock.patch.object(pose,'load_pose_pair',return_value=(self.ref,self.init_pose)),mock.patch.object(pose,'Session',return_value=session),mock.patch.object(pose,'process_token',return_value='fixture-token'),mock.patch.object(pose,'uart_session'),mock.patch.object(pose.signal,'signal'),mock.patch('sys.stdout'):
                self.assertEqual(pose.main(),0)
            self.assertTrue((root/'tmp/standing/stand.lock').is_file())
            state=json.loads((root/'tmp/standing/stand-state.json').read_text())
            self.assertEqual(Path(state['run']).parent,root/'tmp/standing')
            command=session.command.call_args.args[0]
            self.assertIn('--dry-run',command)
            self.assertIn('--supported-pose-pair',command)
            session.hold.assert_not_called()
            plan=json.loads((Path(state['run'])/'sequence.json').read_text())
            self.assertEqual(plan['settled_error_counts'],{str(sid):32 for sid in pose.JOINT_IDS})

    def test_motion_config_reads_robotd_per_id_and_rejects_invalid_limits(self):
        expected={str(sid):32 for sid in pose.JOINT_IDS}
        self.assertEqual(pose.load_motion_config(), {'settled_error_counts':expected})
        original=json.loads(pose.CONFIG_FILE.read_text())
        with tempfile.TemporaryDirectory(dir=ROOT/'tmp') as folder:
            path=Path(folder)/'robotd.json'
            with mock.patch.object(pose,'CONFIG_FILE',path):
                for limit in [1,16,24,32]:
                    config=copy.deepcopy(original)
                    config['servo_control']['joint_tuning']['22']['settled_error_counts']=limit
                    path.write_text(json.dumps(config))
                    actual=pose.load_motion_config()['settled_error_counts']
                    self.assertEqual(actual['22'],limit)
                    self.assertEqual(actual['12'],32)
                for value in [0,33,-1,24.5,True,'32',None]:
                    config=copy.deepcopy(original)
                    config['servo_control']['joint_tuning']['22']['settled_error_counts']=value
                    path.write_text(json.dumps(config))
                    with self.subTest(value=value),self.assertRaises(RuntimeError):pose.load_motion_config()
                config=copy.deepcopy(original)
                del config['servo_control']['joint_tuning']['22']
                path.write_text(json.dumps(config))
                with self.assertRaisesRegex(RuntimeError,'ID 22: missing'):pose.load_motion_config()
                config=copy.deepcopy(original)
                config['servo_control']['hard_tracking_error_counts']=31
                path.write_text(json.dumps(config))
                with self.assertRaisesRegex(RuntimeError,'hard tracking limit'):pose.load_motion_config()

    def test_encoder_review_requires_explicit_finite_supported_cycle(self):
        self.assertFalse(pose.parse_args(['--target','cycle','--execute']).encoder_review)
        for action in ['--check','--execute']:
            self.assertTrue(pose.parse_args(['--target','cycle',action,'--encoder-review']).encoder_review)
        for extra in [['--target','stand','--execute'], ['--target','init','--execute'],
                      ['--target','cycle','--stop']]:
            with mock.patch('sys.stderr'), self.assertRaises(SystemExit):
                pose.parse_args(extra+['--encoder-review'])

    def test_exact_frozen_targets_and_bilateral_order(self):
        before=copy.deepcopy((self.ref,self.init))
        plan=pose.make_sequence(self.init,self.ref,self.init_pose,'stand')
        self.assertEqual(len(plan['waypoints']),13)
        self.assertEqual(sum(w['duration_ms'] for w in plan['waypoints']),35000)
        start={p['id']:p['position_raw'] for p in plan['start']}
        for index,allowed in [(0,{12,22}),(1,{12,22,13,23})]:
            actual={p['id'] for p in plan['waypoints'][index]['positions'] if p['position_raw']!=start[p['id']]}
            self.assertEqual(actual,allowed)
        self.assertEqual(plan['waypoints'][-1]['positions'],[
            {'id':p['id'],'position_raw':p['position_raw']} for p in self.ref['joints']])
        self.assertEqual((self.ref,self.init),before)
        self.assertTrue(all(w['acceleration']==self.init['acceleration_mean'] for w in plan['waypoints']))

    def test_reverse_reaches_saved_init_and_does_not_use_historical_init(self):
        capture=copy.deepcopy(self.init)
        targets={p['id']:p['position_raw'] for p in self.ref['joints']}
        for row in capture['servos'][:-1]:row['position_raw']=targets[row['id']]
        forward=pose.make_sequence(self.init,self.ref,self.init_pose,'stand')
        backward=pose.make_sequence(capture,self.ref,self.init_pose,'init')
        self.assertEqual([w['positions'] for w in backward['waypoints']],
                         list(reversed([forward['start']]+[w['positions'] for w in forward['waypoints'][:-1]])))
        self.assertEqual(backward['waypoints'][-1]['positions'],forward['start'])

    def test_fresh_capture_is_start_not_a_rewritten_anchor(self):
        capture=copy.deepcopy(self.init)
        capture['servos'][3]['position_raw']+=7
        plan=pose.make_sequence(capture,self.ref,self.init_pose,'stand')
        self.assertEqual(plan['start'][3]['position_raw'],2056)
        self.assertEqual(self.init['servos'][3]['position_raw'],2049)

    def test_round_trip_returns_to_frozen_init_despite_release_drift(self):
        capture=copy.deepcopy(self.init)
        capture['servos'][6]['position_raw']-=154
        capture['acceleration_mean']=[9.5,0.2,-1.7]
        baseline=copy.deepcopy((self.ref,self.init,capture))
        plan=pose.make_round_trip(capture,self.ref,self.init_pose)
        back=plan['return_path']
        self.assertEqual(plan['start'][6]['position_raw'],1969)
        self.assertEqual(back['start'][6]['position_raw'],2123)
        self.assertEqual(back['start'],[{'id':s['id'],'position_raw':s['position_raw']} for s in self.init['servos'][:-1]])
        self.assertEqual(back['waypoints'][-1]['positions'],plan['waypoints'][-1]['positions'])
        self.assertTrue(all(w['acceleration']==capture['acceleration_mean'] for w in back['waypoints']))
        self.assertEqual((self.ref,self.init,capture),baseline)

    def test_degenerate_and_maximum_distance(self):
        for distance in (0,1,127,128,1024,1410,1536):
            capture=copy.deepcopy(self.init)
            targets={p['id']:p['position_raw'] for p in self.ref['joints']}
            for row in capture['servos'][:-1]:row['position_raw']=targets[row['id']]
            capture['servos'][2]['position_raw']-=distance
            plan=pose.make_sequence(capture,self.ref,self.init_pose,'stand')
            self.assertLessEqual(len(plan['waypoints']),14)
            self.assertLessEqual(2*sum(w['duration_ms'] for w in plan['waypoints'])+plan['hold_ms'],75000)

    def test_invalid_feedback_frame_and_distance_rejected(self):
        for kind in ('fault','torque','frame','duplicate','nan','far'):
            capture=copy.deepcopy(self.init)
            if kind=='fault':capture['servos'][0]['fault']=2
            elif kind=='torque':capture['servos'][0]['torque']=1
            elif kind=='frame':capture['servos'][0]['offset_bytes']=[0,0]
            elif kind=='duplicate':capture['servos'][0]['id']=11
            elif kind=='nan':capture['gyro_mean'][0]=float('nan')
            else:capture['servos'][2]['position_raw']=3353-1537
            with self.subTest(kind=kind),self.assertRaises(RuntimeError):
                pose.make_sequence(capture,self.ref,self.init_pose,'stand')


    def test_complete_targets_and_offsets_match_reviewed_pose_pair(self):
        expected = {'stand': [2048, 278, 3353, 3305, 1988, 2939, 2095, 2048, 1322, 3158, 2014, 1653, 2078, 1104], 'init': [1982, 276, 1943, 2049, 2015, 2928, 2123, 3261, 2385, 3061, 1647, 1356, 2110, 1082]}
        for label, config in [('stand', self.ref), ('init', self.init_pose)]:
            self.assertEqual([r['position_raw'] for r in config['joints']], expected[label])
            self.assertEqual([r['offset_bytes'] for r in config['joints']], [[215, 7], [0, 0], [152, 7], [254, 7], [234, 135], [0, 0], [170, 135], [201, 6], [192, 7], [0, 0], [52, 134], [46, 134], [156, 135], [0, 0]])
        self.assertEqual(pose.pose_offsets(self.ref), pose.pose_offsets(self.init_pose))
        plan = pose.make_round_trip(self.init, self.ref, self.init_pose)
        self.assertEqual([r['position_raw'] for r in plan['waypoints'][-1]['positions']], expected['stand'])
        self.assertEqual([r['position_raw'] for r in plan['return_path']['start']], expected['init'])
        self.assertNotIn(34, [r['id'] for r in plan['start']])

    def test_continuous_count_plan_from_4111_and_negative_feedback(self):
        capture = copy.deepcopy(self.init)
        capture['servos'][2]['position_raw'] = 4111
        capture['servos'][1]['position_raw'] = pose.encoder_word(-14)
        plan = pose.make_round_trip(capture, self.ref, self.init_pose)
        self.assertTrue(plan['multiturn'])
        points = [plan['start']] + [w['positions'] for w in plan['waypoints']]
        for previous, current in zip(points, points[1:]):
            for a, b in zip(previous, current):
                self.assertLessEqual(abs(pose.encoder_count(a['position_raw']) -
                                         pose.encoder_count(b['position_raw'])), 128)
        self.assertEqual(points[0][2]['position_raw'], 4111)
        self.assertEqual(points[-1][2]['position_raw'], 3353)
        self.assertEqual(plan['return_path']['start'][2]['position_raw'], 1943)
        self.assertEqual(pose.encoder_count(points[0][1]['position_raw']), -14)
        self.assertEqual(pose.encoder_count(points[-1][1]['position_raw']), 278)

    def test_pose_schema_rejects_invalid_data_for_every_joint(self):
        for label, original in [('stand', self.ref), ('init', self.init_pose)]:
            for i in range(14):
                for field, value in [('id', 34), ('position_raw', -1), ('position_raw', 65536),
                                     ('position_raw', 1.5), ('position_raw', True),
                                     ('offset_bytes', [256, 0]), ('offset_bytes', [0])]:
                    bad = copy.deepcopy(original); bad['joints'][i][field] = value
                    with self.subTest(label=label, i=i, field=field, value=value), self.assertRaises(RuntimeError):
                        pose.validate_pose(bad, label)
            for field, value in [('schema_version', 2), ('name', 'endpoint'),
                                 ('units', 'radians'), ('mechanical_limits_verified', True),
                                 ('excluded_servos', []), ('acceleration_reference_m_s2', [float('nan'),0,9.8])]:
                bad = copy.deepcopy(original); bad[field] = value
                with self.subTest(field=field), self.assertRaises(RuntimeError): pose.validate_pose(bad, label)
            bad=copy.deepcopy(original);bad['joints'].pop()
            with self.assertRaises(RuntimeError):pose.validate_pose(bad,label)
        for i in range(14):
            bad=copy.deepcopy(self.init_pose);bad['joints'][i]['offset_bytes'][0]^=1
            with self.assertRaisesRegex(RuntimeError,'coordinate frame'):pose.validate_pose_pair(self.ref,bad)

    def test_loader_uses_current_pose_and_checks_encoder_counts(self):
        with tempfile.TemporaryDirectory(dir=ROOT / 'tmp') as directory:
            path = Path(directory) / 'init.json'
            current = copy.deepcopy(self.init_pose)
            current['joints'][0]['position_raw'] ^= 1
            with mock.patch.dict(pose.POSE_FILES, {'init': path}):
                path.write_text(json.dumps(current, indent=4))
                self.assertEqual(pose.load_pose('init'), current)
                current['joints'][0]['position_raw'] = 65536
                path.write_text(json.dumps(current))
                with self.assertRaisesRegex(RuntimeError, 'Invalid raw position'):
                    pose.load_pose('init')

    def test_zero_distance_keeps_monitoring_and_missing_or_invalid_samples_stop(self):
        plan=pose.make_sequence(self.init,self.ref,self.init_pose,'init')
        self.assertTrue(plan['waypoints'])
        self.assertTrue(all(w['positions']==plan['start'] for w in plan['waypoints']))
        for field,value in [('position_raw',32768),('position_raw',-1),('position_raw',True)]:
            bad=copy.deepcopy(self.init);bad['servos'][0][field]=value
            with self.assertRaises(RuntimeError):pose.validate_capture(bad,self.ref)
        bad=copy.deepcopy(self.init);bad['servos'].pop()
        with self.assertRaises(RuntimeError):pose.validate_capture(bad,self.ref)

if __name__=='__main__':unittest.main()
