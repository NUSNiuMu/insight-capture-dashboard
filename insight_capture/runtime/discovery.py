"""Identify camera network generations independently of device IP assignments."""

from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
import fcntl
import ipaddress
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import tempfile
import time
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from urllib.request import ProxyHandler, build_opener, Request
import threading

SNAPSHOT = Path('/run/insight-capture-network/cameras.json')
_acquisition_locks = {}

@dataclass(frozen=True)
class CameraLink:
    name: str
    index: int
    address: str


def camera_interfaces():
    for index, name in socket.if_nameindex():
        driver = Path(f"/sys/class/net/{name}/device/driver").resolve().name
        if driver == "cdc_ncm":
            yield name, index


def camera_links() -> set[CameraLink]:
    """Discover up, multicast-capable CDC-NCM links without fixed device IPs."""
    links = set()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as control:
        for name, index in camera_interfaces():
            try:
                request = struct.pack("256s", name.encode()[:15])
                flags = struct.unpack_from(
                    "H", fcntl.ioctl(control.fileno(), 0x8913, request), 16
                )[0]  # SIOCGIFFLAGS
                if flags & 0x1001 != 0x1001:  # IFF_UP | IFF_MULTICAST
                    continue
                packed = fcntl.ioctl(control.fileno(), 0x8915, request)  # SIOCGIFADDR
                address = socket.inet_ntoa(packed[20:24])
                if socket.if_nametoindex(name) == index:
                    links.add(CameraLink(name, index, address))
            except OSError:
                # udev may rename/remove a link or assign its address mid-scan.
                continue
    return links


def duplicate_usb_addresses(links):
    counts = Counter(link.address for link in links)
    return {address for address, count in counts.items() if count > 1}


def camera_link_generations(links):
    """Include carrier recoveries that retain the interface index and address."""
    generations = set()
    for link in links:
        try:
            count = int((Path("/sys/class/net") / link.name / "carrier_up_count").read_text())
        except (OSError, ValueError):
            count = None
        generations.add((link, count))
    return frozenset(generations)


def dhcp_peer(link):
    """Resolve the actual peer early, before the camera HTTP service starts."""
    result = subprocess.run(
        ['nmcli', '-t', '-f', 'DHCP4.OPTION', 'device', 'show', link.name],
        capture_output=True, text=True, check=True, timeout=3)
    options = dict(line.split(':', 1)[-1].split(' = ', 1)
                   for line in result.stdout.splitlines() if ' = ' in line)
    if 'expiry' in options and int(options['expiry']) <= time.time():
        raise ValueError('Camera DHCP lease expired')
    host = str(ipaddress.IPv4Address(options['dhcp_server_identifier']))
    network = ipaddress.IPv4Network(f"{link.address}/{options['subnet_mask']}", strict=False)
    if ipaddress.IPv4Address(host) not in network or host == link.address:
        raise ValueError('Camera DHCP server is not on its USB link')
    return host


def discover_camera(link, *, host=None):
    """Use the USB DHCP server and camera API, never a guessed .1 endpoint."""
    host = host or dhcp_peer(link)
    opener = build_opener(ProxyHandler({}))
    def get(path):
        with opener.open(f'http://{host}/api/{path}', timeout=1) as response:
            payload = json.load(response)
        if not payload.get('success'):
            raise ValueError('Camera API rejected discovery')
        return payload['data']
    config = get('camera-config')
    ips = get('ip-config')
    if ips['masterIp'] != host or ips['slaveIp'] != link.address:
        raise ValueError('Camera IP setting does not match the current USB lease')
    namespace = config['cameraNamespace'].strip('/')
    if not namespace:
        raise ValueError('Camera namespace is empty')
    camera = {**vars(link), 'host': host, 'namespace': namespace}
    try:
        value = get('ros-domain-id')['rosDomainId']
        if type(value) is int or isinstance(value, str) and value.isascii() and value.isdigit():
            domain = int(value)
            if 0 <= domain <= 232:
                camera['ros_domain_id'] = domain
    except (OSError, ValueError, TypeError, KeyError):
        # Older camera firmware can still use the configured default domain.
        pass
    return camera


def discover_cameras(fallbacks=None):
    fallbacks = fallbacks or {}
    links = camera_links()
    duplicates = duplicate_usb_addresses(links)

    def probe(link):
        try:
            # The HTTP client routes by IP. Duplicate leases can otherwise
            # report the same physical camera on several USB ports.
            if link.address in duplicates:
                raise ValueError(f'Duplicate USB address {link.address}, configure distinct camera subnets')
            fallback = fallbacks.get(link)
            if fallback is None:
                return discover_camera(link), None
            camera = discover_camera(link, host=fallback)
            if camera['namespace'] != 'egohalo':
                raise ValueError('USB fallback peer is not EgoHalo')
            return {**camera, 'usb_fallback': True}, None
        except Exception as exc:
            return None, {'interface': link.name, 'error': str(exc)}
    with ThreadPoolExecutor(max_workers=max(1, len(links))) as pool:
        results = list(pool.map(probe, links))
    return [camera for camera, _ in results if camera], [error for _, error in results if error]


def restrict_egohalo_arp(cameras, ipv4_config=Path('/proc/sys/net/ipv4/conf')):
    """Keep other Jetson addresses from resolving on the dedicated head link."""
    heads = [camera for camera in cameras if camera['namespace'] == 'egohalo']
    if len(heads) != 1:
        return
    head = heads[0]
    name = head['name']
    try:
        if socket.if_nametoindex(name) != head['index']:
            return  # USB may have re-enumerated since discovery.
        arp_ignore = ipv4_config / name / 'arp_ignore'
        if arp_ignore.read_text().strip() == '0':
            arp_ignore.write_text('1\n')
    except OSError as error:
        print(f'EgoHalo USB ARP on {name}: {error}', flush=True)


def resolved_cameras(path=SNAPSHOT):
    """Reject stale discovery or leases replaced since the host's last scan."""
    payload = json.loads(path.read_text())
    age = time.monotonic() - payload['monotonic_s']
    if not 0 <= age <= 15:
        raise ValueError('USB camera discovery is stale')
    links = camera_links()
    duplicates = duplicate_usb_addresses(links)
    return [camera for camera in payload['cameras']
            if camera['address'] not in duplicates
            and CameraLink(camera['name'], camera['index'], camera['address']) in links]


def resolved_camera_peers(previous):
    """Keep domain information across a transient API miss on the same USB lease."""
    try:
        peers = resolved_cameras()
    except (OSError, ValueError, KeyError):
        peers = []
    links = camera_links()
    conflicts = duplicate_usb_addresses(links)
    generations = dict(camera_link_generations(link for link in links if link.address not in conflicts))
    current, duplicates = {}, set()
    for peer in peers:
        name = peer['namespace']
        if name in current:
            duplicates.add(name)
        link = CameraLink(peer['name'], peer['index'], peer['address'])
        if link not in generations:
            continue
        generation = (link, generations[link], peer['host'])
        old = previous.get(name)
        if 'ros_domain_id' not in peer and old and old[0] == generation:
            peer = {**old[1], **peer}
        current[name] = (generation, peer)
    claimed = {generation[0] for generation, _ in current.values()}
    for name, (generation, peer) in previous.items():
        link, carrier, _ = generation
        if name not in current and link not in claimed and generations.get(link) == carrier:
            current[name] = (generation, peer)
    for name in duplicates:
        current.pop(name, None)
    previous.clear()
    previous.update(current)
    return {name: peer for name, (_, peer) in current.items()}


def retain_verified_links(discovered, live, previous, namespaces):
    """Keep verified USB leases while their link identity is still present."""
    claimed_addresses = {link.address for link in discovered.values()} | duplicate_usb_addresses(live)
    retained = {
        name: link for name, link in previous.items()
        if name not in discovered and link in live and link.address not in claimed_addresses
    }
    retained.update((name, link) for name, link in discovered.items() if name in namespaces)
    return retained


STARTUP = SNAPSHOT.with_name('startup.json')
PHONE_CLOCK = SNAPSHOT.with_name('phone-clock.json')

BOOT_CLOCK = Path('/var/lib/insight-capture-clock/last-trusted-epoch')
MIN_CLOCK_EPOCH = 946684800
MAX_CLOCK_EPOCH = 4102444800


def persist_boot_clock(path=BOOT_CLOCK):
    # The phone sample has already been validated under the capture lock.
    epoch = int(time.time())
    if not MIN_CLOCK_EPOCH <= epoch < MAX_CLOCK_EPOCH:
        raise ValueError('Cannot persist an invalid system clock')
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', dir=path.parent, delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(f'{epoch}\n')
            stream.flush()
            os.fsync(stream.fileno())
        temporary.replace(path)
        descriptor = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(descriptor)
        finally:
            os.close(descriptor)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    # /dev/rtc is the kernel's boot RTC on Jetson. Keep the saved epoch if
    # the hardware is missing or rejects writes.
    subprocess.run(['/usr/sbin/hwclock', '--systohc', '--utc', '--noadjfile'],
                   check=True, capture_output=True, text=True, timeout=4)


def read_boot_clock(path):
    try:
        epoch = int(path.read_text())
    except (OSError, ValueError):
        return None
    return epoch if MIN_CLOCK_EPOCH <= epoch < MAX_CLOCK_EPOCH else None


def restore_boot_clock(path=BOOT_CLOCK):
    epoch = read_boot_clock(path)
    if epoch is not None and time.time() < epoch:
        time.clock_settime(time.CLOCK_REALTIME, epoch)
        print(f'Restored the last trusted UTC epoch: {epoch}', flush=True)


def phone_clock_status():
    try:
        result = json.loads(PHONE_CLOCK.read_text())
        if isinstance(result, dict) and result.get('state') == 'synced':
            return result
    except (OSError, ValueError, AttributeError):
        pass
    return {'state': 'idle', 'source': 'phone'}


def ntp_clock_ready():
    now = time.time()
    if not MIN_CLOCK_EPOCH <= now < MAX_CLOCK_EPOCH:
        return False
    epoch = read_boot_clock(BOOT_CLOCK)
    if epoch is not None and epoch <= now:
        return True
    epoch = phone_clock_status().get('synced_at_epoch_s')
    return type(epoch) in (int, float) and MIN_CLOCK_EPOCH <= epoch <= now


def publish_phone_clock(result):
    # /run survives service restarts and is recreated on the next host boot.
    temporary = PHONE_CLOCK.with_suffix('.tmp')
    temporary.write_text(json.dumps(result))
    temporary.chmod(0o644)
    os.replace(temporary, PHONE_CLOCK)


def json_request(url, body=None, timeout=4):
    data = None if body is None else json.dumps(body).encode()
    request = Request(url, data=data, headers={'Content-Type': 'application/json'})
    with build_opener(ProxyHandler({})).open(request, timeout=timeout) as response:
        return json.load(response)

def capture_busy(status):
    # operation_in_progress includes this request's own API transition lock.
    # The host separately holds the exclusive capture/upgrade lock.
    if type(status.get("recording")) is not bool:
        raise ValueError("Invalid recording status")
    busy_states = {"starting", "preparing", "recording", "saving", "finalizing", "merging", "stopping", "playback"}
    return (status["recording"] or status.get("state") in busy_states
            or status.get("merge_state") in busy_states
            or (status.get("current_take") or {}).get("state") in busy_states
            or status.get("playback_state") in {"playing", "playback"})


def dashboard_status(path):
    port = int(os.environ.get('DASHBOARD_PORT', 8765))
    return json_request(f'http://127.0.0.1:{port}/api/{path}/status')


def recording_status():
    return dashboard_status('recording')


def startup_ready():
    try:
        return json.loads(STARTUP.read_text())
    except (OSError, ValueError):
        return {}

def recover_camera_startup():
    """Once per host boot, repair only acquisition with stale/missing input.

    ClockMonitor gates recording until this checkpoint exists. A service restart
    preserves it in /run; it never restarts a camera during an active recording.
    """
    completed = startup_ready()
    wrist_startup_finished = False
    while True:
        try:
            recording = recording_status()
            if capture_busy(recording):
                time.sleep(2)
                continue
            # The host daemon outlives Compose profile switches. Once the
            # wrist recovery window closes, only poll the lightweight status
            # until a profile requiring the startup checkpoint is active.
            if wrist_startup_finished and recording.get('managed_camera_startup') is False:
                time.sleep(5)
                continue
            status = dashboard_status('mobile')
            if status['state'] in {'starting', 'recording', 'saving', 'playback'}:
                time.sleep(2)
                continue
            if (status.get('distributed') or {}).get('enabled'):
                wrist_startup_finished = status['system']['uptime_s'] > 180
                if not wrist_startup_finished:
                    recover_distributed_wrists(status, completed)
                time.sleep(3)
                continue
            if (recording.get('managed_camera_startup') is False
                    or not status.get('system', {}).get('managed_camera_startup')):
                time.sleep(5)
                continue
            expected = {d['name'] for d in status['devices']}
            if expected and expected.issubset(completed):
                return
            peers = resolved_cameras()
            def recover(camera):
                name = camera['namespace']
                if name not in expected or name in completed or sum(p['namespace'] == name for p in peers) != 1:
                    return None
                url = f"http://{camera['host']}/api/"
                sync = json_request(url + 'time-sync-setting')['data']
                health = status['preflight'].get('camera_health', {}).get(name, {})
                epoch = status['preflight'].get('image_clocks', {}).get('devices', {}).get(name, {})
                action = 'already_ready'
                if not sync.get('synced') or not health.get('ready') or not epoch.get('ok'):
                    restart_acquisition(camera)
                    action = 'acquisition_restarted'
                return name, {'action': action, 'host': camera['host'], 'monotonic_s': time.monotonic()}
            with ThreadPoolExecutor(max_workers=3) as pool:
                futures = [pool.submit(recover, camera) for camera in peers]
                for future in futures:
                    try:
                        result = future.result()
                        if result:
                            completed[result[0]] = result[1]
                            temp = STARTUP.with_suffix('.tmp')
                            temp.write_text(json.dumps(completed))
                            os.replace(temp, STARTUP)
                            print('Camera startup:', result, flush=True)
                    except Exception as exc:
                        print('Camera startup waiting:', str(exc), flush=True)
        except Exception as exc:
            print('Camera startup waiting:', str(exc), flush=True)
        time.sleep(2)


def recover_distributed_wrists(status, completed):
    """Recover a lost wrist timestamp epoch during Jetson boot."""
    image_clocks = status['preflight'].get('image_clocks', {}).get('devices', {})
    invalid_wrists = {
        device['name'] for device in status['devices']
        if device['role'] in {'left_hand', 'right_hand'}
        and image_clocks.get(device['name'], {}).get('state') == 'invalid'
        and device['name'] not in completed
    }
    if not invalid_wrists:
        return
    peers = resolved_cameras()
    targets = [
        camera for camera in peers if camera['namespace'] in invalid_wrists
        and sum(peer['namespace'] == camera['namespace'] for peer in peers) == 1
    ]
    if not targets:
        return
    with capture_upgrade_lock_path().open('rb') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        if capture_busy(recording_status()):
            return
        with ThreadPoolExecutor(max_workers=len(targets)) as pool:
            jobs = [(camera, pool.submit(restart_acquisition, camera)) for camera in targets]
            for camera, job in jobs:
                try:
                    job.result()
                except Exception as error:
                    print(f"Wrist startup waiting ({camera['namespace']}): {error}", flush=True)
                    continue
                name = camera['namespace']
                completed[name] = {'action': 'acquisition_restarted', 'host': camera['host'],
                                   'monotonic_s': time.monotonic()}
                temporary = STARTUP.with_suffix('.tmp')
                temporary.write_text(json.dumps(completed))
                os.replace(temporary, STARTUP)
                print('Camera startup:', name, completed[name], flush=True)


@contextmanager
def acquisition_lock(camera, timeout=-1):
    lock = _acquisition_locks.setdefault(camera["namespace"], threading.Lock())
    if not lock.acquire(timeout=timeout):
        raise RuntimeError("设备正在执行另一项采集恢复")
    try:
        yield
    finally:
        lock.release()


def timed_camera_request(timings, phase, url, body=None, *, timeout=4):
    started = time.monotonic()
    try:
        return json_request(url, body, timeout=timeout)
    except (OSError, ValueError) as exc:
        elapsed = round((time.monotonic() - started) * 1000)
        raise RuntimeError(f"{phase} ({elapsed} ms): {exc}") from exc
    finally:
        timings[phase + "_ms"] = round((time.monotonic() - started) * 1000)


def restart_acquisition(camera, *, lock_timeout=-1):
    """Start uses the camera's existing stopped-acquisition clock step gate."""
    timings = {}
    with acquisition_lock(camera, lock_timeout):
        for operation in ("insight-stop", "insight-start"):
            result = timed_camera_request(timings, operation, f"http://{camera['host']}/api/{operation}", {}, timeout=165)
            if not result.get("success"):
                raise RuntimeError(f"{operation}: {result}")
    return timings


def recover_camera_clock(camera):
    if camera["namespace"] != "egohalo":
        return restart_acquisition(camera, lock_timeout=5)

    # Refresh capture timestamps, then use the device's USB NTP for precision.
    # The native /api/time also holds the device recorder lease.
    host = camera["host"]
    setting_url = f"http://{host}/api/time-sync-setting"
    timings = {}
    with acquisition_lock(camera, 5):
        setting = timed_camera_request(timings, "ntp_setting_check", setting_url)
        if not setting["data"]["enabled"]:
            raise RuntimeError("EgoHalo 的 USB NTP 校时未开启")
        result = timed_camera_request(timings, "image_clock_request", f"http://{host}:8765/api/time",
                                     {"unix_ms": time.time_ns() // 1_000_000}, timeout=8)
        if not result.get("time", {}).get("valid"):
            raise RuntimeError("EgoHalo 图像时钟校时失败")
        if not timed_camera_request(timings, "ntp_request", setting_url, {"enabled": True}).get("success"):
            raise RuntimeError("EgoHalo USB NTP 校时请求失败")
    return timings


def recheck_stepped_camera_clocks(epoch, attempts):
    """Recover peers that used the old clock or were absent during the step."""
    status = dashboard_status('mobile')
    preflight = status['preflight']
    clocks = preflight.get('clocks') or (preflight.get('distributed') or {}).get('clocks') or {}
    if (clocks.get('checked_at_epoch_s') or 0) < epoch:
        return False
    images = preflight.get('image_clocks') or {}
    if clocks.get('ok') and images.get('ok'):
        return True

    invalid_images = {name for name, image in images.get('devices', {}).items()
                      if image.get('state') == 'invalid'}
    # EgoHalo has four image streams, but only one USB clock to repair.
    roles = {device['role']: device['name'] for device in status.get('devices', [])}
    for source in (status.get('preview') or {}).get('sources', []):
        if source['id'] in invalid_images and source['role'] in roles:
            invalid_images.add(roles[source['role']])
    failed = {name.lower().replace(' ', '_') for name, clock in clocks.get('devices', {}).items()
              if not clock.get('ok')}
    now = time.monotonic()
    peers = resolved_cameras()
    targets = [peer for peer in peers if peer['namespace'] in failed | invalid_images
               and now - attempts.get(peer['namespace'], -math.inf) >= 15
               and sum(other['namespace'] == peer['namespace'] for other in peers) == 1]
    if not targets:
        return False

    with capture_upgrade_lock_path().open('rb') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if capture_busy(recording_status()):
            return False
        with ThreadPoolExecutor(max_workers=len(targets)) as pool:
            jobs = [(peer['namespace'], pool.submit(recover_camera_clock, peer)) for peer in targets]
            for name, job in jobs:
                try:
                    job.result()
                except Exception as exc:
                    print(f'Camera clock recovery after host step ({name}): {exc}', flush=True)
                attempts[name] = time.monotonic()
    return False


def recover_after_phone_clock_step():
    attempts = {}
    while True:
        phone = phone_clock_status()
        if phone['state'] == 'synced':
            if not phone.get('adjusted'):
                return
            try:
                if recheck_stepped_camera_clocks(phone['synced_at_epoch_s'], attempts):
                    return
            except BlockingIOError:
                pass  # The initial phone recovery or a recorder holds the lock.
            except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
                print(f'Waiting for camera clocks after host step: {exc}', flush=True)
        time.sleep(2)


def capture_upgrade_lock_path():
    mounts = json.loads(subprocess.run(
        ['docker', 'inspect', '--format', '{{json .Mounts}}', 'insight-dashboard'],
        capture_output=True, text=True, check=True, timeout=5).stdout)
    config = None
    for mount in mounts:
        if mount['Type'] != 'bind':
            continue
        if mount['Destination'] == '/workspaces/insight_capture/config':
            config = Path(mount['Source'])
            break
        if mount['Destination'] == '/workspaces/insight_capture':
            config = Path(mount['Source']) / 'config'
    if config is None:
        raise RuntimeError('Capture configuration is not mounted')
    return config / '.capture-upgrade.lock'


def synchronize_phone_clock(body):
    """A fixed idle-only operation; never accept commands or paths from a client."""
    epoch, received = body.get('epoch_s'), body.get('received_monotonic_s')
    if (type(epoch) not in (int, float) or not math.isfinite(epoch)
            or not MIN_CLOCK_EPOCH <= epoch < MAX_CLOCK_EPOCH
            or type(received) not in (int, float) or not math.isfinite(received)
            or not 0 <= time.monotonic() - received <= 5):
        raise ValueError('Phone clock sample is invalid or expired')
    resync = body.get('resync_cameras', False)
    if type(resync) is not bool:
        raise ValueError('resync_cameras must be a boolean')
    targets = body.get('camera_hosts')
    if targets is not None and (
        not resync or not isinstance(targets, list) or not targets
        or not all(isinstance(host, str) for host in targets)
    ):
        raise ValueError('Invalid camera recovery targets')
    timings = {}
    started = time.monotonic()
    descriptor = os.open(capture_upgrade_lock_path(), os.O_RDONLY | os.O_CREAT | os.O_CLOEXEC, 0o644)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if not resync:
            previous = phone_clock_status()
            if previous['state'] == 'synced':
                return previous
        timings["lock_and_mount_ms"] = round((time.monotonic() - started) * 1000)
        started = time.monotonic()
        busy = capture_busy(recording_status())
        timings["recording_status_ms"] = round((time.monotonic() - started) * 1000)
        if busy:
            return {'state': 'deferred', 'timings_ms': timings}
        offset = epoch + time.monotonic() - received - time.time()
        adjusted = not resync and abs(offset) > 1
        if adjusted:
            time.clock_settime(time.CLOCK_REALTIME, time.time() + offset)
        result = {'state': 'synced', 'synced_at_epoch_s': time.time(), 'correction_s': offset}
        if not resync:
            result.update(source='phone', adjusted=adjusted)
            # Start serving NTP before acquisition restarts that may wait for it.
            publish_phone_clock(result)
            try:
                persist_boot_clock()
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                print(f'Could not persist Jetson clock: {error}', flush=True)
        if adjusted or resync:
            started = time.monotonic()
            recovery_errors = {}
            try:
                cameras = resolved_cameras()
            except (OSError, ValueError, KeyError) as exc:
                cameras = []
                recovery_errors["discovery"] = str(exc)
            if targets is not None:
                cameras = [camera for camera in cameras if camera["host"] in targets]
                if {camera["host"] for camera in cameras} != set(targets) or len(cameras) != len(set(targets)):
                    raise RuntimeError("待校时相机已离线或 USB 连接已变化")
            camera_timings = {}
            if resync:
                result["camera_timings_ms"] = camera_timings
            operation = recover_camera_clock if resync else restart_acquisition
            workers = max(1, len(cameras)) if resync else 3
            with ThreadPoolExecutor(max_workers=workers) as pool:
                futures = [(camera["namespace"], pool.submit(operation, camera)) for camera in cameras]
                # Finish all camera work before releasing capture admission.
                for name, future in futures:
                    try:
                        camera_timings[name] = future.result()
                    except Exception as exc:
                        recovery_errors[name] = str(exc)
            timings["camera_requests_ms"] = round((time.monotonic() - started) * 1000)
            if resync:
                result["timings_ms"] = timings
                print("Camera time recovery:", json.dumps({"timings_ms": timings, "cameras": camera_timings,
                                                            "errors": recovery_errors}), flush=True)
            if recovery_errors:
                if resync:
                    raise RuntimeError("; ".join(f"{name}: {error}" for name, error in recovery_errors.items()))
                result["camera_recovery_errors"] = recovery_errors
                publish_phone_clock(result)
        return result
    finally:
        os.close(descriptor)


def serve_phone_clock():
    """Root-only Unix socket, shared through the existing read-only runtime mount."""
    path = SNAPSHOT.with_name('phone-clock.sock')
    path.unlink(missing_ok=True)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as listener:
        listener.bind(str(path))
        path.chmod(0o600)
        listener.listen(2)
        while True:
            connection, _ = listener.accept()
            with connection:
                try:
                    _, uid, _ = struct.unpack('3i', connection.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
                    if uid != 0:
                        raise PermissionError('Only the local capture service may set the clock')
                    connection.settimeout(3)
                    with connection.makefile('rb') as stream:
                        data = stream.readline(4096)
                    body = json.loads(data)
                    if not isinstance(body, dict):
                        raise ValueError('Expected a clock sample')
                    result = synchronize_phone_clock(body)
                except Exception as exc:
                    result = {'state': 'error', 'error': str(exc)}
                try:
                    connection.sendall(json.dumps(result).encode() + b'\n')
                except OSError:
                    pass  # Recovery is complete even when the caller disconnected.


def _chronyc(action, host):
    """Run one chrony ACL change; report whether chronyd accepted it."""
    try:
        subprocess.run(['chronyc', action, host], check=True, capture_output=True, timeout=5)
    except (OSError, subprocess.SubprocessError):
        return False
    return True


def serve_discovery():
    """Publish verified USB peers and reconcile chrony's default-deny ACL."""
    SNAPSHOT.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(['chronyc', 'deny', 'all', '0.0.0.0/0'], check=True, capture_output=True)
    if __package__:
        from .usb_fallback import UsbFallback
    else:
        from insight_capture_usb_fallback import UsbFallback

    fallback = UsbFallback()
    allowed = set()
    threading.Thread(target=recover_camera_startup, daemon=True).start()
    threading.Thread(target=serve_phone_clock, daemon=True).start()
    threading.Thread(target=recover_after_phone_clock_step, daemon=True).start()
    while True:
        leases = {}
        for link in camera_links():
            try:
                leases[link.name] = dhcp_peer(link)
            except (OSError, ValueError, KeyError, subprocess.SubprocessError):
                pass
        try:
            recovered = {
                CameraLink(peer.name, peer.index, peer.local): peer.peer
                for peer in fallback.refresh(list(camera_interfaces()), leases)
            }
        except (OSError, ValueError, subprocess.SubprocessError) as error:
            print(f'EgoHalo USB fallback: {error}', flush=True)
            recovered = {}
        current = set(leases.values()) | set(recovered.values())
        # Chrony's local reference otherwise serves the uninitialized boot clock.
        if not ntp_clock_ready():
            current.clear()
        # A chronyd that is restarting or briefly unreachable must not end this
        # daemon: the snapshot would go stale and block recording. Keep the host
        # in `allowed` when a change failed so the next pass retries it.
        undenied = {host for host in allowed - current if not _chronyc('deny', host)}
        # Reapply current peers so a chronyd restart needs no daemon restart.
        for host in sorted(current):
            _chronyc('allow', host)
        allowed = current | undenied
        cameras, errors = discover_cameras(recovered)
        restrict_egohalo_arp(cameras)
        payload = {'monotonic_s': time.monotonic(), 'cameras': cameras, 'errors': errors}
        temporary = SNAPSHOT.with_suffix('.tmp')
        temporary.write_text(json.dumps(payload))
        temporary.chmod(0o644)
        os.replace(temporary, SNAPSHOT)
        time.sleep(2)


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('--serve', action='store_true')
    parser.add_argument('--urls', action='store_true')
    parser.add_argument('--restore-boot-clock', action='store_true')
    parser.add_argument('--persist-boot-clock', action='store_true')
    args = parser.parse_args()
    if args.restore_boot_clock:
        restore_boot_clock()
    elif args.persist_boot_clock:
        persist_boot_clock()
    elif args.serve:
        serve_discovery()
    else:
        cameras, errors = discover_cameras()
        if args.urls:
            print('\n'.join(sorted({f"http://{camera['host']}" for camera in cameras})))
        else:
            print(json.dumps({'cameras': cameras, 'errors': errors}, indent=2))
