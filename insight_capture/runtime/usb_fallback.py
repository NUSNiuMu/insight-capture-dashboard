"""Discover an EgoHalo over the active CDC-NCM link before IPv4 is available."""

from dataclasses import asdict, dataclass
import ipaddress
import json
from pathlib import Path
import secrets
import socket
import struct
import subprocess
import time

ETHERTYPE = 0x88B5  # IEEE local experimental use, restricted to direct USB.
MAGIC = b'EGOHALO-USB\x01'
BROADCAST = b'\xff' * 6
SYS_NET = Path('/sys/class/net')
STATE = Path('/run/insight-capture-network/ego-usb.json')


def ip(*args):
    return subprocess.run(['ip', '-4', *args], check=True, capture_output=True,
                          text=True, timeout=3).stdout


def endpoint(head, host, prefix):
    peer = ipaddress.IPv4Address(head)
    local = ipaddress.IPv4Address(host)
    network = ipaddress.IPv4Network((peer, prefix), strict=False)
    if (not 1 <= prefix <= 30 or local not in network or local == peer
            or any(address in (network.network_address, network.broadcast_address)
                   or address.is_multicast or address.is_loopback or address.is_unspecified
                   for address in (local, peer))):
        raise ValueError('Invalid EgoHalo USB network')
    return str(peer), str(local), prefix


def link_generation(name, index):
    if socket.if_nametoindex(name) != index or (SYS_NET / name / 'carrier').read_text().strip() != '1':
        raise ValueError('EgoHalo USB link changed')
    return int((SYS_NET / name / 'carrier_up_count').read_text())


def query(name):
    nonce = secrets.token_bytes(16)
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETHERTYPE)) as channel:
        channel.bind((name, ETHERTYPE))
        mac = channel.getsockname()[4]
        channel.send(BROADCAST + mac + struct.pack('!H', ETHERTYPE) + MAGIC + b'Q' + nonce)
        header = MAGIC + b'A' + nonce
        end = time.monotonic() + 0.4
        while (remaining := end - time.monotonic()) > 0:
            channel.settimeout(remaining)
            frame, address = channel.recvfrom(256)
            if address[2] == socket.PACKET_OUTGOING or frame[:6] != mac or not frame[14:].startswith(header):
                continue
            start = 14 + len(header)
            if len(frame) >= start + 9:
                return endpoint(*struct.unpack_from('!4s4sB', frame, start))
    raise TimeoutError('No EgoHalo USB discovery reply')


def check_ipv4_conflict(name, address):
    target = ipaddress.IPv4Address(address).packed
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0806)) as channel:
        channel.bind((name, 0x0806))
        mac = channel.getsockname()[4]
        request = struct.pack('!HHBBH6s4s6s4s', 1, 0x0800, 6, 4, 1, mac, bytes(4), bytes(6), target)
        channel.send(BROADCAST + mac + b'\x08\x06' + request)
        end = time.monotonic() + 0.5
        while (remaining := end - time.monotonic()) > 0:
            channel.settimeout(remaining)
            try:
                frame, source = channel.recvfrom(128)
            except TimeoutError:
                break
            if len(frame) < 42 or source[2] == socket.PACKET_OUTGOING:
                continue
            arp = struct.unpack_from('!HHBBH6s4s6s4s', frame, 14)
            if (arp[:4] == (1, 0x0800, 6, 4) and arp[5] != mac
                    and (arp[6] == target or (arp[6] == bytes(4) and arp[8] == target))):
                raise ValueError('EgoHalo offered a conflicting Jetson address')


@dataclass(frozen=True)
class Fallback:
    name: str
    index: int
    carrier: int
    peer: str
    local: str
    prefix: int = 32

    @property
    def route(self):
        return [self.peer + '/32', 'dev', self.name, 'src', self.local]

    @property
    def address(self):
        return [f'{self.local}/{self.prefix}', 'dev', self.name]

    def installed(self):
        matching = json.loads(ip('-j', 'route', 'show', 'exact', self.peer + '/32'))
        return any(row.get('dev') == self.name and row.get('prefsrc') == self.local for row in matching)


def addresses():
    return {row['ifname']: row['addr_info'] for row in json.loads(ip('-j', 'addr', 'show'))}


def remove(fallback, configured):
    # A new USB enumeration may reuse the interface name. Never alter it.
    if socket.if_nametoindex(fallback.name) != fallback.index:
        return
    if fallback.installed():
        ip('route', 'del', *fallback.route)
    if any(row.get('local') == fallback.local and row.get('prefixlen') == fallback.prefix
           and not row.get('dynamic') for row in configured.get(fallback.name, ())):
        ip('addr', 'del', *fallback.address)


class UsbFallback:
    def __init__(self, path=STATE):
        self.path = path
        try:
            self.active = {row['name']: Fallback(**row) for row in json.loads(path.read_text())}
        except (OSError, ValueError, TypeError):
            self.active = {}
        self.missing_since = {}
        self.last_seen = {}

    def save(self):
        temporary = self.path.with_suffix('.tmp')
        temporary.write_text(json.dumps([asdict(peer) for peer in self.active.values()]))
        temporary.replace(self.path)

    def refresh(self, interfaces, leased):
        configured = addresses()
        candidates = {}
        waiting = False
        now = time.monotonic()
        for name, index in interfaces:
            try:
                carrier = link_generation(name, index)
            except (OSError, ValueError):
                continue
            key = (index, carrier)
            existing = self.active.get(name)
            non_fallback = any(not existing or address['local'] != existing.local
                               or address.get('prefixlen') != existing.prefix or address.get('dynamic')
                               for address in configured.get(name, ()))
            if not non_fallback and name not in leased:
                since = self.missing_since.setdefault(key, now)
                if existing or now - since >= 3:
                    candidates[name] = (index, carrier)
                else:
                    waiting = True
        live_keys = set(candidates.values()) | {
            key for key in self.missing_since if now - self.missing_since[key] < 3
        }
        self.missing_since = {key: since for key, since in self.missing_since.items() if key in live_keys}
        discovered = {}
        for name, (index, carrier) in candidates.items():
            try:
                peer, local, prefix = query(name)
                discovered[name] = Fallback(name, index, carrier, peer, local, prefix)
                self.last_seen[name] = now
            except (OSError, ValueError):
                active = self.active.get(name)
                if active and (active.index, active.carrier) == (index, carrier) and now - self.last_seen.get(name, -10) < 6:
                    discovered[name] = active
        self.last_seen = {name: seen for name, seen in self.last_seen.items() if name in candidates}
        if len(discovered) != 1:
            discovered.clear()
        for name, installed in tuple(self.active.items()):
            proposed = discovered.get(name)
            if proposed == installed:
                continue
            try:
                remove(installed, configured)
            except (OSError, subprocess.SubprocessError):
                if name in dict(interfaces):
                    continue
            del self.active[name]
            self.save()
        for name, proposed in discovered.items():
            if waiting and name not in self.active:
                continue
            try:
                if self.apply(proposed, leased):
                    yield proposed
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                print(f'EgoHalo USB fallback on {name}: {error}', flush=True)

    def apply(self, fallback, leased):
        configured = addresses()
        own = self.active.get(fallback.name) == fallback
        if (link_generation(fallback.name, fallback.index) != fallback.carrier
                or fallback.peer in leased.values()
                or any(row['local'] in (fallback.local, fallback.peer)
                       for name, rows in configured.items() if name != fallback.name for row in rows)):
            return False
        rows = configured.get(fallback.name, ())
        if any(not own or row['local'] != fallback.local or row.get('prefixlen') != fallback.prefix
               or row.get('dynamic') for row in rows):
            return False
        if not own:
            if json.loads(ip('-j', 'route', 'show', 'exact', fallback.peer + '/32')):
                return False
            check_ipv4_conflict(fallback.name, fallback.local)
            if (link_generation(fallback.name, fallback.index) != fallback.carrier
                    or addresses().get(fallback.name)):
                return False
            self.active[fallback.name] = fallback
            self.save()
        try:
            if not rows:
                # DDS uses the netmask for on-link peers; route only to the head.
                ip('addr', 'add', *fallback.address, 'noprefixroute')
            if not fallback.installed():
                ip('route', 'add', *fallback.route)
        except subprocess.SubprocessError:
            remove(fallback, addresses())
            del self.active[fallback.name]
            self.save()
            raise
        return True
