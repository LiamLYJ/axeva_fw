"""Offline regression checks for source integrity and installer write guards."""
import hashlib
import importlib.util
import json
from pathlib import Path
import stat
import tempfile
import shutil
from types import SimpleNamespace
from unittest.mock import patch
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('ax_drivers', ROOT / 'scripts/ax-drivers.py')
drivers = importlib.util.module_from_spec(spec)
spec.loader.exec_module(drivers)


class DriverIntegrityTests(unittest.TestCase):
    def setUp(self):
        (ROOT / 'tmp').mkdir(exist_ok=True)
        self.temporary = tempfile.TemporaryDirectory(prefix='driver-test-', dir=ROOT / 'tmp')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)

    def archive(self, members):
        path = self.root / 'source.zip'
        with zipfile.ZipFile(path, 'w') as archive:
            for name, content in members:
                archive.writestr(name, content)
        return path

    def test_same_size_archive_corruption_is_rejected(self):
        path = self.root / 'archive'
        path.write_bytes(b'original')
        package = {'bytes': 8, 'sha256': hashlib.sha256(b'original').hexdigest()}
        drivers.check_archive(path, package)
        path.write_bytes(b'changed!')
        with self.assertRaisesRegex(RuntimeError, 'SHA-256'):
            drivers.check_archive(path, package)

    def test_only_requested_sources_are_extracted(self):
        path = self.archive([('Linux/WIFI/main.c', b'wifi'),
                             ('Linux/BT/usb/main.c', b'bt'), ('Windows/setup.exe', b'unused')])
        destination = self.root / 'src'
        drivers.extract_selected(path, destination, ['wifi'])
        self.assertEqual((destination / 'WIFI/main.c').read_bytes(), b'wifi')
        self.assertFalse((destination / 'BT').exists())
        self.assertFalse((self.root / 'Windows').exists())

    def test_traversal_rejected_before_any_member_is_written(self):
        path = self.archive([('Linux/WIFI/good.c', b'ok'), ('Linux/WIFI/../../escaped', b'bad')])
        destination = self.root / 'src'
        with self.assertRaisesRegex(RuntimeError, 'Unsafe archive'):
            drivers.extract_selected(path, destination, ['wifi'])
        self.assertFalse(destination.exists())
        self.assertFalse((self.root / 'escaped').exists())

    def test_case_collision_rejected_on_all_hosts(self):
        path = self.archive([('Linux/WIFI/A.c', b'one'), ('Linux/WIFI/a.c', b'two')])
        with self.assertRaisesRegex(RuntimeError, 'case-colliding'):
            drivers.extract_selected(path, self.root / 'src', ['wifi'])

    def test_symlink_member_rejected(self):
        link = zipfile.ZipInfo('Linux/WIFI/alias')
        link.create_system = 3
        link.external_attr = (stat.S_IFLNK | 0o777) << 16
        path = self.archive([(link, b'../../elsewhere')])
        with self.assertRaisesRegex(RuntimeError, 'Non-regular'):
            drivers.extract_selected(path, self.root / 'src', ['wifi'])

    def test_prepared_source_tampering_and_unprepared_driver_rejected(self):
        source = self.root / 'src/ch341/ch341.c'
        source.parent.mkdir(parents=True)
        source.write_text('baseline')
        drivers.save(self.root / 'prepared.json', {
            'manifest_sha256': drivers.digest(drivers.MANIFEST), 'drivers': ['ch341'],
            'files': {'ch341/ch341.c': drivers.digest(source)}})
        drivers.verify_sources(self.root, ['ch341'])
        with self.assertRaisesRegex(RuntimeError, 'not prepared'):
            drivers.verify_sources(self.root, ['wifi'])
        source.write_text('unreviewed edit')
        with self.assertRaisesRegex(RuntimeError, 'source changed'):
            drivers.verify_sources(self.root, ['ch341'])

    def test_loaded_module_requires_identical_installed_bytes(self):
        target = self.root / 'module.ko'
        expected = hashlib.sha256(b'new').hexdigest()
        with self.assertRaisesRegex(RuntimeError, 'already loaded'):
            drivers.refuse_loaded_change(True, target, expected)
        target.write_bytes(b'old')
        with self.assertRaisesRegex(RuntimeError, 'already loaded'):
            drivers.refuse_loaded_change(True, target, expected)
        self.assertEqual(target.read_bytes(), b'old')
        target.write_bytes(b'new')
        drivers.refuse_loaded_change(True, target, expected)
        drivers.refuse_loaded_change(False, self.root / 'absent', expected)


    def exercise_install(self, fail_depmod=False):
        source = self.root / 'src/ch341/ch341.c'
        source.parent.mkdir(parents=True)
        source.write_bytes(b'source')
        module = source.with_name('ch341.ko')
        module.write_bytes(b'new module fixture')
        lock = drivers.digest(drivers.MANIFEST)
        drivers.save(self.root / 'prepared.json', {
            'manifest_sha256': lock, 'drivers': ['ch341'],
            'files': {'ch341/ch341.c': drivers.digest(source)}})
        drivers.save(self.root / 'build.json', {'ch341': {
            'returncode': 0, 'manifest_sha256': lock, 'module': 'src/ch341/ch341.ko',
            'sha256': drivers.digest(module)}})
        fake_system = self.root / 'system'
        target = fake_system / 'lib/modules/5.15.73/extra/ch341.ko'
        target.parent.mkdir(parents=True)
        target.write_bytes(b'previous module fixture')
        commands = []

        def system_path(value):
            value = str(value)
            self.assertTrue(value.startswith(('/lib/', '/sys/')), value)
            return fake_system / value.lstrip('/')

        def command_run(command, **kwargs):
            commands.append(command)
            if command[0] == 'install':
                destination = Path(command[-1])
                self.assertTrue(destination.is_relative_to(fake_system))
                destination.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(command[-2], destination)
            self.assertIn(command[0], ['install', 'depmod', 'modprobe', 'udevadm'])
            code = 1 if fail_depmod and command[0] == 'depmod' else 0
            return SimpleNamespace(returncode=code, stdout='', stderr='fixture failure' if code else '')

        spec = json.loads(drivers.MANIFEST.read_text())
        args = SimpleNamespace(driver='ch341', work_dir=self.root, dry_run=False)
        with patch.object(drivers, 'kernel_check'), patch.object(drivers.os, 'geteuid', return_value=0), \
             patch.object(drivers, 'Path', side_effect=system_path), \
             patch.object(drivers.subprocess, 'check_output', return_value=spec['vermagic']), \
             patch.object(drivers.subprocess, 'run', side_effect=command_run):
            if fail_depmod:
                with self.assertRaisesRegex(RuntimeError, 'Command failed'):
                    drivers.install(args, spec)
            else:
                drivers.install(args, spec)
        records = list((self.root / 'backups').glob('*/install.json'))
        self.assertEqual(len(records), 1)
        record = json.loads(records[0].read_text())
        self.assertEqual(Path(record['files'][0]['backup']).read_bytes(), b'previous module fixture')
        self.assertEqual(target.read_bytes(), module.read_bytes())
        return record, commands

    def test_install_preserves_previous_bytes_and_records_success(self):
        record, commands = self.exercise_install()
        self.assertTrue(record['complete'])
        self.assertEqual([c[0] for c in commands], ['install', 'depmod', 'modprobe', 'udevadm'])

    def test_install_failure_keeps_restore_manifest_and_does_not_load(self):
        record, commands = self.exercise_install(fail_depmod=True)
        self.assertFalse(record['complete'])
        self.assertEqual(record['commands'][-1]['returncode'], 1)
        self.assertNotIn('modprobe', [c[0] for c in commands])


if __name__ == '__main__':
    unittest.main()
