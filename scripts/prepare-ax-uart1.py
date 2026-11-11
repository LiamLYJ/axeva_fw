#!/usr/bin/env python3
"""Prepare and verify an AX650N UART1 boot image offline; never writes a board.

Uses the SDK's DTC and signer. Preserves the supplied boot DTB, including all
memory reservations and non-UART properties. No key material is copied to output.
"""
from __future__ import annotations
import argparse
import difflib
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
UART = '/soc/ax_uart@2017000'
PIN = '/soc/pinctrl@4250200'


def run(args: list[str], **kwargs) -> None:
    subprocess.run(args, check=True, **kwargs)


def tree(blob: bytes) -> tuple:
    """Read FDT structure for independent property-by-property comparison."""
    h = struct.unpack_from('>10I', blob)
    assert h[0] == 0xd00dfeed and h[1] <= len(blob), 'Invalid FDT header'
    pos, end = h[2], h[2] + h[9]
    strings = blob[h[3]:h[3] + h[8]]
    stack, reserve = [], []
    props, nodes = {}, set()
    offset = h[4]
    while True:
        item = struct.unpack_from('>QQ', blob, offset)
        offset += 16
        if item == (0, 0):
            break
        reserve.append(item)
    while pos < end:
        token = struct.unpack_from('>I', blob, pos)[0]
        pos += 4
        if token == 1:
            stop = blob.index(0, pos)
            stack.append(blob[pos:stop].decode())
            pos = (stop + 4) & ~3
            nodes.add('/' + '/'.join(stack[1:]))
        elif token == 2:
            stack.pop()
        elif token == 3:
            size, offset = struct.unpack_from('>II', blob, pos)
            pos += 8
            name = strings[offset:strings.index(0, offset)].decode()
            props[('/' + '/'.join(stack[1:]), name)] = blob[pos:pos + size]
            pos = (pos + size + 3) & ~3
        elif token == 4:
            pass
        elif token == 9:
            break
        else:
            raise ValueError(f'Invalid FDT token {token}')
    return nodes, props, reserve, h[7]


def verify_delta(before: bytes, after: bytes) -> dict:
    a, b = tree(before), tree(after)
    assert a[0] == b[0] and a[2:] == b[2:], 'Node, reservation or boot CPU change'
    expected = {(UART, 'status'), (UART, 'pinctrl-0'), (UART, 'pinctrl-names'),
                (PIN + '/uart1_txd', 'phandle'), (PIN + '/uart1_rxd', 'phandle')}
    changes = {k for k in a[1].keys() | b[1].keys() if a[1].get(k) != b[1].get(k)}
    assert changes == expected, f'Unexpected property changes: {changes ^ expected}'
    assert a[1][UART, 'status'] == b'disabled\0'
    assert b[1][UART, 'status'] == b'okay\0'
    assert b[1][UART, 'pinctrl-names'] == b'default\0'
    assert b[1][UART, 'pinctrl-0'] == (b[1][PIN + '/uart1_txd', 'phandle'] +
                                         b[1][PIN + '/uart1_rxd', 'phandle'])
    return {'nodes_unchanged': len(a[0]), 'properties_checked': len(b[1]),
            'memory_reservations_unchanged': True,
            'changed_properties': ['/'.join(k) for k in sorted(changes)]}


def verify_image(blob: bytes, rsa) -> tuple:
    assert blob[8:14] == b'AXERA!', 'Not an AX signed image'
    checksum, cap = struct.unpack_from('<II', blob)
    size = struct.unpack_from('<I', blob, 16)[0]
    assert 1024 < size <= len(blob), 'Invalid image size'
    assert not cap & 0x100, 'Encrypted images are not supported'
    assert cap & (1 << 17), 'Expected signed image'
    assert checksum == sum(struct.unpack('<255I', blob[4:1024])) & 0xffffffff
    payload = blob[1024:size]
    assert hashlib.sha256(payload).digest() == blob[20:52], 'Payload hash mismatch'
    key_bytes = 384 if cap & 0x400 else 256
    pub = rsa.PublicKey(int.from_bytes(blob[56:56 + key_bytes], 'little'),
                        int.from_bytes(blob[444:448], 'little'))
    assert rsa.verify(payload, blob[452:452 + key_bytes][::-1], pub) == 'SHA-256'
    return cap, key_bytes * 8, pub, payload


def main() -> None:
    if not __debug__:
        raise SystemExit('Run without -O: verification assertions must remain enabled')
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--sdk', type=Path, default=ROOT.parent / 'ax_sdk')
    ap.add_argument('--partition-backup', type=Path, required=True)
    ap.add_argument('--output', type=Path, default=ROOT / 'tmp/ax650n-uart1-prepared')
    args = ap.parse_args()
    sdk, out = args.sdk.resolve(), args.output.resolve()
    src = sdk / 'kernel/linux/linux-5.15.73/scripts/dtc'
    signer = sdk / 'tools/imgsign'
    sys.path.insert(0, str(signer))
    import rsa  # SDK-vendored dependency; no package download.
    original = args.partition_backup.read_bytes()
    cap, bits, pub, payload = verify_image(original, rsa)
    public = signer / ('key_3072/pubkey.pem' if bits == 3072 else 'public.pem')
    private = signer / ('key_3072/private.pem' if bits == 3072 else 'private.pem')
    assert rsa.PublicKey.load_pkcs1(public.read_bytes()) == pub, 'SDK signing key mismatch'
    work = out / 'dtc-build'
    work.mkdir(parents=True, exist_ok=True)
    run(['bison', '-d', '-o', str(work / 'dtc-parser.tab.c'), str(src / 'dtc-parser.y')])
    run(['flex', '-o', str(work / 'dtc-lexer.lex.c'), str(src / 'dtc-lexer.l')])
    files = ['dtc.c', 'flattree.c', 'fstree.c', 'data.c', 'livetree.c', 'treesource.c',
             'srcpos.c', 'checks.c', 'util.c']
    dtc = work / 'dtc'
    run(['clang', '-O2', '-DNO_YAML', '-I' + str(work), '-I' + str(src),
         '-I' + str(src / 'libfdt')] + [str(src / f) for f in files] +
        [str(work / 'dtc-parser.tab.c'), str(work / 'dtc-lexer.lex.c'), '-o', str(dtc)])
    (out / 'boot-original.dtb').write_bytes(payload)
    with (out / 'dtc-warnings.txt').open('w') as log:
        run([str(dtc), '-I', 'dtb', '-O', 'dts', '-s', '-o', str(out / 'boot-original.dts'),
             str(out / 'boot-original.dtb')], stderr=log)
        baseline = (out / 'boot-original.dts').read_text()
        (out / 'boot-uart1.dts').write_text(baseline + '\n' +
            (ROOT / 'boards/ax650n/uart1-enable.dtsi').read_text())
        run([str(dtc), '-I', 'dts', '-O', 'dtb', '-o', str(out / 'boot-uart1.raw.dtb'),
             str(out / 'boot-uart1.dts')], stderr=log)
        run([str(dtc), '-I', 'dtb', '-O', 'dts', '-s', '-o', str(out / 'boot-uart1.roundtrip.dts'),
             str(out / 'boot-uart1.raw.dtb')], stderr=log)
    changed = (out / 'boot-uart1.raw.dtb').read_bytes()
    report = verify_delta(payload, changed)
    diff = difflib.unified_diff(baseline.splitlines(True),
        (out / 'boot-uart1.roundtrip.dts').read_text().splitlines(True),
        fromfile='boot-original.dts', tofile='boot-uart1.dts')
    (out / 'boot-uart1.diff').write_text(''.join(diff))
    run([sys.executable, str(signer / 'sec_boot_AX650_sign_v2.py'),
         '-i', str(out / 'boot-uart1.raw.dtb'), '-pub', str(public), '-prv', str(private),
         '-o', str(out / 'boot-uart1.signed.dtb'), '-cap', hex(cap), '-key_bit', str(bits)])
    candidate = (out / 'boot-uart1.signed.dtb').read_bytes()
    ccap, cbits, cpub, cpayload = verify_image(candidate, rsa)
    assert (ccap, cbits, cpub) == (cap, bits, pub) and cpayload == changed
    assert len(candidate) <= len(original), 'Candidate exceeds backed-up partition size'
    report.update(original_partition_sha256=hashlib.sha256(original).hexdigest(),
                  candidate_image_sha256=hashlib.sha256(candidate).hexdigest(),
                  candidate_image_bytes=len(candidate), capability=hex(cap), rsa_key_bits=bits,
                  sdk_kernel_commit=subprocess.check_output(['git', '-C', str(sdk / 'kernel/linux'),
                                                             'rev-parse', 'HEAD'], text=True).strip(),
                  signature_verified=True, flashed=False)
    (out / 'verification.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
