#!/usr/bin/env python3
"""Prepare, build, install and inspect the pinned AX650N USB drivers.

Python standard library only. No SSH, reboot, DTB writes, pairing or servo motion.
Build/install run natively on the matching AX Linux kernel. Sources and generated
artifacts stay under this checkout's tmp/. Installation is an explicit subcommand.
"""
from __future__ import annotations

import argparse
import gzip
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import platform
import re
import shutil
import stat
import subprocess
import sys
import time
import urllib.request
import zipfile

ROOT = Path(__file__).resolve().parents[1]
DRIVERS = ROOT / 'drivers/ax650n'
MANIFEST = DRIVERS / 'sources.json'
MODULES = {'ch341': 'ch341', 'wifi': '8851bu', 'bt': 'rtk_btusb'}
SOURCE_DIRS = {'ch341': 'ch341', 'wifi': 'WIFI', 'bt': 'BT/usb/bluetooth_usb_driver'}


def require(condition: bool, message: str) -> None:
    if not condition:
        raise RuntimeError(message)


def digest(path: Path) -> str:
    with path.open('rb') as stream:
        result = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            result.update(chunk)
    return result.hexdigest()


def save(path: Path, value: object) -> None:
    temporary = path.with_suffix(path.suffix + '.new')
    temporary.write_text(json.dumps(value, indent=2) + '\n')
    temporary.replace(path)


def selected(driver: str) -> list[str]:
    return list(MODULES) if driver == 'all' else [driver]


def check_archive(archive: Path, package: dict) -> None:
    require(archive.is_file(), f'Archive not found: {archive}')
    require(archive.stat().st_size == package['bytes'], 'Archive size does not match sources.json')
    require(digest(archive) == package['sha256'], 'Archive SHA-256 does not match sources.json')


def extract_selected(archive: Path, destination: Path, drivers: list[str]) -> None:
    """Reject ambiguous or escaping paths before writing any selected ZIP member."""
    members = []
    seen = set()
    with zipfile.ZipFile(archive) as z:
        for info in z.infolist():
            name = info.filename
            wanted = ('wifi' in drivers and name.startswith('Linux/WIFI/')) or (
                'bt' in drivers and (name.startswith('Linux/BT/usb/') or name in {
                    'Linux/BT/Readme.txt', 'Linux/BT/ReleaseNotes_for_Realtek_BT_Linux.txt',
                    'Linux/BT/rtkbt-firmware/lib/firmware/rtl8851bu_fw',
                    'Linux/BT/rtkbt-firmware/lib/firmware/rtl8851bu_config',
                }))
            if not wanted:
                continue
            relative = PurePosixPath(name).relative_to('Linux')
            mode = stat.S_IFMT(info.external_attr >> 16)
            require('..' not in relative.parts and '\\' not in name,
                    f'Unsafe archive path: {name}')
            require(mode in (0, stat.S_IFDIR, stat.S_IFREG), f'Non-regular ZIP member: {name}')
            if info.is_dir():
                continue
            key = str(relative).casefold()
            require(key not in seen, f'Duplicate or case-colliding ZIP path: {name}')
            seen.add(key)
            members.append((info, relative))
        require(bool(members), 'Requested vendor sources are absent from the archive')
        for info, relative in members:
            target = destination / str(relative)
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(z.read(info))


def verify_sources(work: Path, drivers: list[str]) -> dict:
    record = json.loads((work / 'prepared.json').read_text())
    require(record['manifest_sha256'] == digest(MANIFEST), 'Source lock changed; prepare a fresh work directory')
    require(set(drivers) <= set(record['drivers']), 'Requested driver was not prepared')
    for name, expected in record['files'].items():
        path = work / 'src' / name
        require(path.is_file() and digest(path) == expected, f'Prepared source changed: {name}')
    return record


def prepare(args: argparse.Namespace, spec: dict) -> None:
    work, drivers = args.work_dir, selected(args.driver)
    if (work / 'prepared.json').exists():
        verify_sources(work, drivers)
        print(f'Existing prepared sources verified: {work}')
        return
    require(not (work / 'src').exists(), 'Partial/existing src directory; choose a fresh --work-dir')
    package = spec['realtek']
    archive = args.archive
    if any(d in drivers for d in ('wifi', 'bt')):
        if args.download:
            archive = work / package['filename']
            if not archive.exists():
                partial = archive.with_suffix('.zip.part')
                request = urllib.request.Request(package['url'], headers={'Referer': package['source_page']})
                with urllib.request.urlopen(request, timeout=60) as response, partial.open('wb') as out:
                    shutil.copyfileobj(response, out)
                check_archive(partial, package)
                partial.replace(archive)
        require(archive is not None, 'Use --archive PATH for offline preparation, or explicitly --download')
        check_archive(archive, package)
    source = work / 'src'
    source.mkdir()
    if 'ch341' in drivers:
        require(digest(DRIVERS / spec['ch341']['source']) == spec['ch341']['sha256'], 'Vendored CH341 hash mismatch')
        shutil.copytree(DRIVERS / 'ch341', source / 'ch341')
    if any(d in drivers for d in ('wifi', 'bt')):
        extract_selected(archive, source, drivers)
    if 'bt' in drivers:
        for name, expected in package['firmware'].items():
            require(digest(source / 'BT/rtkbt-firmware/lib/firmware' / name) == expected,
                    f'Firmware checksum mismatch: {name}')
    files = {str(p.relative_to(source)): digest(p) for p in sorted(source.rglob('*')) if p.is_file()}
    save(work / 'prepared.json', {'manifest_sha256': digest(MANIFEST), 'drivers': drivers, 'files': files})
    print(f'Prepared {len(files)} source files in {work}; no modules installed')


def kernel_check(spec: dict, headers: bool = False) -> None:
    require(platform.system() == 'Linux' and platform.machine() == 'aarch64', 'Run this phase on AX Linux aarch64')
    release = platform.release()
    require(release == spec['kernel_release'], f'Expected kernel {spec["kernel_release"]}, got {release}')
    if headers:
        build = Path('/lib/modules') / release / 'build'
        require((build / 'Module.symvers').is_file() and (build / 'Module.symvers').stat().st_size > 0,
                'Matching prepared kernel headers and Module.symvers are required')
        running = gzip.decompress(Path('/proc/config.gz').read_bytes())
        require((build / '.config').read_bytes() == running, 'Header config does not match running kernel')


def build_command(work: Path, driver: str, kernel: str, jobs: int) -> list[str]:
    source = work / 'src' / SOURCE_DIRS[driver]
    common = ['ARCH=arm64', 'CROSS_COMPILE=', 'CC=gcc', 'HOSTCC=gcc']
    headers = f'/lib/modules/{kernel}/build'
    if driver == 'ch341':
        return ['make', '-j' + str(jobs), '-C', headers, 'M=' + str(source), *common, 'modules']
    return ['make', '-j' + str(jobs), '-C', str(source), 'all', *common,
            ('KSRC=' if driver == 'wifi' else 'KDIR=') + headers]


def build(args: argparse.Namespace, spec: dict) -> None:
    work, drivers = args.work_dir, selected(args.driver)
    verify_sources(work, drivers)
    if not args.dry_run:
        kernel_check(spec, headers=True)
    report_path = work / 'build.json'
    report = json.loads(report_path.read_text()) if report_path.exists() else {}
    (work / 'logs').mkdir(exist_ok=True)
    (work / 'build-tmp').mkdir(exist_ok=True)
    env = dict(os.environ, TMPDIR=str(work / 'build-tmp'))
    for driver in drivers:
        command = build_command(work, driver, spec['kernel_release'], args.jobs)
        print(json.dumps(command), flush=True)
        if args.dry_run:
            continue
        # Invalidate a prior success before invoking make; failed builds cannot be installed.
        report[driver] = {'returncode': None, 'command': command}
        save(report_path, report)
        started = time.monotonic()
        with (work / 'logs' / f'build-{driver}.log').open('w') as log:
            result = subprocess.run(command, env=env, stdout=log, stderr=subprocess.STDOUT)
        report[driver].update(returncode=result.returncode, elapsed_s=round(time.monotonic() - started, 3))
        save(report_path, report)
        require(result.returncode == 0, f'Build failed; see {work}/logs/build-{driver}.log')
        module = work / 'src' / SOURCE_DIRS[driver] / (MODULES[driver] + '.ko')
        magic = subprocess.check_output(['modinfo', '-F', 'vermagic', str(module)], text=True).strip()
        require(magic == spec['vermagic'], f'Unexpected vermagic: {magic}')
        report[driver].update(module=str(module.relative_to(work)), sha256=digest(module),
                              manifest_sha256=digest(MANIFEST), vermagic=magic)
        save(report_path, report)
    print('Build plan only; kernel was not checked' if args.dry_run else 'Selected builds verified; no modules installed')


def refuse_loaded_change(loaded: bool, destination: Path, expected_hash: str) -> None:
    if loaded:
        require(destination.is_file() and digest(destination) == expected_hash,
                f'{destination}: driver already loaded; stop its users and unload deliberately before replacing files')


def install(args: argparse.Namespace, spec: dict) -> None:
    work, drivers = args.work_dir, selected(args.driver)
    verify_sources(work, drivers)
    kernel_check(spec)
    require(args.dry_run or os.geteuid() == 0, 'Installation requires root')
    builds = json.loads((work / 'build.json').read_text())
    items = []
    for driver in drivers:
        row = builds.get(driver, {})
        require(row.get('returncode') == 0 and row.get('manifest_sha256') == digest(MANIFEST),
                f'No successful matching build recorded for {driver}')
        source = work / row['module']
        require(digest(source) == row['sha256'], f'Built module changed: {source}')
        magic = subprocess.check_output(['modinfo', '-F', 'vermagic', str(source)], text=True).strip()
        require(magic == spec['vermagic'], f'Unexpected module ABI: {magic}')
        items.append((driver, source, Path('/lib/modules') / spec['kernel_release'] / 'extra' / source.name))
    if 'bt' in drivers:
        for name in spec['realtek']['firmware']:
            items.append(('bt', work / 'src/BT/rtkbt-firmware/lib/firmware' / name, Path('/lib/firmware') / name))
    # Complete all compatibility/loaded-module checks before any system file is replaced.
    for driver, source, target in items:
        refuse_loaded_change((Path('/sys/module') / MODULES[driver]).exists(), target, digest(source))
    if args.dry_run:
        print(json.dumps([{'source': str(s), 'destination': str(t), 'sha256': digest(s)} for _, s, t in items], indent=2))
        print('Installation plan only; no system files changed')
        return
    backup = work / 'backups' / (time.strftime('%Y%m%d-%H%M%S') + '-' + str(os.getpid()))
    backup.mkdir(parents=True)
    report = {'kernel': spec['kernel_release'], 'files': [], 'commands': [], 'complete': False}
    report_path = backup / 'install.json'
    # Back up all previous files and persist the restore manifest before installation.
    for _, source, target in items:
        entry = {'source': str(source), 'destination': str(target), 'sha256': digest(source),
                 'previously_existed': target.exists()}
        if target.exists():
            previous = backup / target.relative_to('/')
            previous.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(target, previous)
            entry.update(backup=str(previous), previous_sha256=digest(previous))
        report['files'].append(entry)
    save(report_path, report)
    def run(command: list[str]) -> None:
        result = subprocess.run(command, capture_output=True, text=True, timeout=30)
        report['commands'].append({'command': command, 'returncode': result.returncode,
                                   'stdout': result.stdout, 'stderr': result.stderr})
        save(report_path, report)
        require(result.returncode == 0, f'Command failed; inspect {report_path}: {command}')
    for _, source, target in items:
        if not target.exists() or digest(target) != digest(source):
            run(['install', '-D', '-m0644', str(source), str(target)])
        require(digest(target) == digest(source), f'Installed hash mismatch: {target}')
    run(['depmod', '-a', spec['kernel_release']])
    for driver in drivers:
        run(['modprobe', MODULES[driver]])
    run(['udevadm', 'settle', '--timeout=10'])
    report['complete'] = True
    save(report_path, report)
    print(f'Installed selected modules. Backup and command log: {report_path}')
    print('Radio activation and verification are separate; see docs/ax650n-linux-drivers.md')


def verify(args: argparse.Namespace, spec: dict) -> None:
    kernel_check(spec)
    drivers = selected(args.driver)
    output = {'commands': [], 'scan_requested': args.scan}
    commands = [['lsusb'], ['ip', 'route']]
    for driver in drivers:
        require((Path('/sys/module') / MODULES[driver]).exists(), f'Module not loaded: {MODULES[driver]}')
        commands.append(['modinfo', MODULES[driver]])
    if 'ch341' in drivers:
        ports = []
        for p in Path('/sys/class/tty').glob('ttyUSB*'):
            if (p / 'device/driver').resolve().name == 'ch341-uart':
                ports.append('/dev/' + p.name)
        output['ch341_ports'] = ports
        require(bool(ports), 'No CH341 ttyUSB port bound')
    if 'wifi' in drivers:
        require(Path('/sys/class/net/wlan0/phy80211').exists(), 'Expected tested interface wlan0 is absent')
        commands += [['iw', 'dev', 'wlan0', 'info'], ['nmcli', 'device', 'status']]
        if args.scan:
            commands.append(['nmcli', '-t', '-f', 'BSSID,SSID,FREQ,SIGNAL,SECURITY',
                             'device', 'wifi', 'list', 'ifname', 'wlan0', '--rescan', 'yes'])
    if 'bt' in drivers:
        require(Path('/sys/class/bluetooth/hci0').exists(), 'Expected tested controller hci0 is absent')
        commands += [['bluetoothctl', 'show'], ['hciconfig', '-a'], ['btmgmt', 'info']]
        if args.scan:
            state = subprocess.check_output(['bluetoothctl', 'show'], text=True)
            require('Powered: yes' in state, 'Power on Bluetooth first, following the guide')
            commands.append(['bluetoothctl', '--timeout', '30', 'scan', 'on'])
    for command in commands:
        result = subprocess.run(command, capture_output=True, text=True, timeout=45)
        output['commands'].append({'command': command, 'returncode': result.returncode,
                                   'stdout': result.stdout, 'stderr': result.stderr})
        save(args.work_dir / 'verification.json', output)
        require(result.returncode == 0, f'Check failed; see {args.work_dir}/verification.json')
        if command[:4] == ['bluetoothctl', '--timeout', '30', 'scan']:
            require('Discovery started' in result.stdout, 'Bluetooth discovery did not start')
            output['bt_observed_addresses'] = len(set(re.findall(r'Device ((?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2})', result.stdout)))
        if command[:3] == ['nmcli', '-t', '-f']:
            output['wifi_bss_count'] = len(result.stdout.splitlines())
    if args.scan and 'bt' in drivers:
        state = subprocess.check_output(['bluetoothctl', 'show'], text=True)
        require('Discovering: no' in state, 'Discovery still active; check other Bluetooth clients')
        output['bluetooth_after_scan'] = state
    save(args.work_dir / 'verification.json', output)
    print(json.dumps({k: v for k, v in output.items() if k not in ('commands', 'bluetooth_after_scan')}, indent=2))
    print(f'Details: {args.work_dir}/verification.json; zero nearby scan results do not prove RF reception')


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('phase', choices=['prepare', 'build', 'install', 'verify'])
    parser.add_argument('--driver', choices=['all', *MODULES], default='all')
    parser.add_argument('--work-dir', type=Path, default=ROOT / 'tmp/ax-drivers')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--archive', type=Path, help='Previously verified official ZIP; no network needed')
    source.add_argument('--download', action='store_true', help='Explicitly download the pinned official ZIP')
    parser.add_argument('--jobs', type=int, default=4)
    parser.add_argument('--dry-run', action='store_true', help='Print a build/install plan without executing it')
    parser.add_argument('--scan', action='store_true', help='verify: run bounded Wi-Fi/BT discovery; never pair')
    args = parser.parse_args()
    args.work_dir = args.work_dir.resolve()
    require(args.work_dir.is_relative_to((ROOT / 'tmp').resolve()) and args.work_dir != (ROOT / 'tmp').resolve(),
            '--work-dir must be a subdirectory of this project tmp/')
    require(1 <= args.jobs <= 32, '--jobs must be 1..32')
    require(not args.dry_run or args.phase in ('build', 'install'), '--dry-run only applies to build/install')
    require(not args.scan or args.phase == 'verify', '--scan only applies to verify')
    require(not (args.archive or args.download) or args.phase == 'prepare', 'Archive options only apply to prepare')
    args.work_dir.mkdir(parents=True, exist_ok=True)
    spec = json.loads(MANIFEST.read_text())
    require(spec['schema_version'] == 1, 'Unsupported source-lock schema')
    globals()[args.phase](args, spec)


if __name__ == '__main__':
    try:
        main()
    except (RuntimeError, OSError, ValueError, subprocess.SubprocessError, zipfile.BadZipFile) as exc:
        sys.exit(str(exc))
