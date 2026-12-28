#!/usr/bin/env python3
"""Set the Ubuntu camera clock once from its USB peer before acquisition."""
import argparse
import ipaddress
import os
from pathlib import Path
import re
import subprocess
import tempfile
import time

ROOT = Path('/opt/insight-capture-clock')
RUN = Path('/run/insight-capture-clock')
DNSMASQ = Path('/etc/dnsmasq.conf')
SYNC_FLAG = Path('/etc/init.d/looper/setting/is_time_sync')


def publish_sync_state(synced):
    """Readers must see a complete flag, including when readiness is unchanged.

    The camera publisher treats an empty file as sync loss and switches its
    headers to CLOCK_MONOTONIC. Truncating this file can therefore change the
    timestamp domain after a successful one-shot calibration.
    """
    value = '1\n' if synced else '0\n'
    try:
        if SYNC_FLAG.read_bytes() == value.encode():
            return
    except FileNotFoundError:
        pass
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=SYNC_FLAG.parent,
                                         prefix='.is_time_sync-', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(value)
            stream.flush()
            os.fchmod(stream.fileno(), 0o644)
        os.replace(temporary, SYNC_FLAG)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)

def peer():
    for line in DNSMASQ.read_text().splitlines():
        key, _, value = line.partition('=')
        if key.strip() == 'dhcp-range':
            fields = [field.strip() for field in value.split(',')]
            if fields[0] == 'usb0':
                fields.pop(0)
            if fields:
                return str(ipaddress.IPv4Address(fields[0]))
    raise ValueError('No USB DHCP peer configured')


def query_offset(server):
    # Chrony 4.2 -Q prints the correction to ADD, then exits. No drift file,
    # system clock control, frequency adjustment or listening NTP server.
    result = subprocess.run([str(ROOT / 'usr/sbin/chronyd'), '-Q', '-t', '8',
                             '-u', 'root', f'server {server} iburst'],
                            capture_output=True, text=True, check=True,
                            env={**os.environ, 'LC_ALL': 'C'})
    match = re.search(r'System clock wrong by ([+-]?[0-9]+[.][0-9]+) seconds [(]ignored[)]',
                      result.stderr + result.stdout)
    if not match:
        raise ValueError('Missing chronyd one-shot offset')
    return float(match[1])


def acquiring():
    return any(subprocess.run(command).returncode == 0 for command in (
        ['pgrep', '-x', 'insight_full'],
        ['pgrep', '-f', r'^/userdata/install/lib/insight_full_uvc/insight_full_uvc([[:space:]]|$)']))


def main():
    RUN.mkdir(parents=True, exist_ok=True)
    calibrated = RUN / 'calibrated-peer'
    verify_only = acquiring()
    if not verify_only:
        publish_sync_state(False)
        calibrated.unlink(missing_ok=True)
    # Keep the existing acquisition startup window. Retry failed queries,
    # never run a background clock discipline loop after success.
    deadline = time.monotonic() + 120
    while time.monotonic() < deadline:
        try:
            server = peer()
            delta = query_offset(server)
            if server != peer():
                continue
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(error, flush=True)
            time.sleep(1)
            continue
        if verify_only or acquiring():
            if abs(delta) <= .005:
                return
            raise SystemExit('Clock offset exceeds 5 ms. Stop acquisition before resynchronizing.')
        time.clock_settime(time.CLOCK_REALTIME, time.time() + delta)
        calibrated.write_text(server + '\n')
        publish_sync_state(True)
        print(f'USB clock set once from {server}, correction {delta:+.6f} s', flush=True)
        return
    raise SystemExit('USB clock unavailable. Check the Jetson connection and retry.')


def cli(arguments=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--clear-sync-state', action='store_true')
    args = parser.parse_args(arguments)
    if args.clear_sync_state:
        publish_sync_state(False)
    else:
        main()


if __name__ == '__main__':
    cli()
