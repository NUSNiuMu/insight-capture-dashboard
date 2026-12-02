import json
from types import SimpleNamespace

import pytest

from insight_capture.runtime import discovery, usb_fallback


@pytest.fixture
def usb(monkeypatch, tmp_path):
    networks = {"old-port": ("169.254.10.1", "169.254.10.2", 24)}
    indexes = {"old-port": 9}
    addresses, routes, checks = {}, {}, []
    clock = [0]
    monkeypatch.setattr(usb_fallback.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(usb_fallback, "link_generation", lambda name, index: 1)
    monkeypatch.setattr(usb_fallback.socket, "if_nametoindex", lambda name: indexes.get(name, -1))
    monkeypatch.setattr(usb_fallback, "query", lambda name: networks[name])
    monkeypatch.setattr(usb_fallback, "addresses", lambda: addresses.copy())
    monkeypatch.setattr(usb_fallback, "check_ipv4_conflict", lambda name, address: checks.append((name, address)))

    def ip(kind, action, *args):
        if kind == "-j":
            return json.dumps([routes[args[-1]]] if args[-1] in routes else [])
        target, _, dev, *source = args
        if kind == "addr":
            address, prefix = target.split("/")
            match = {"local": address, "prefixlen": int(prefix)}
            if action == "add":
                assert source == ["noprefixroute"]
                addresses.setdefault(dev, []).append(match)
            else:
                addresses[dev] = [row for row in addresses[dev] if row != match]
        elif action == "add":
            routes[target] = {"dev": dev, "prefsrc": source[-1]}
        else:
            del routes[target]

    monkeypatch.setattr(usb_fallback, "ip", ip)
    manager = usb_fallback.UsbFallback(tmp_path / "fallback.json")

    def scan(leases=None):
        result = list(manager.refresh(list(indexes.items()), leases or {}))
        clock[0] += 4
        return result

    return scan, networks, indexes, addresses, routes, checks


def test_swap_port_and_subnet_then_accept_dhcp(usb):
    scan, networks, indexes, addresses, routes, checks = usb
    assert scan() == []
    assert scan()[0].local == "169.254.10.2"
    networks["old-port"] = ("10.21.77.1", "10.21.77.2", 20)
    changed = scan()[0]
    assert changed.local == "10.21.77.2" and changed.prefix == 20
    assert set(routes) == {"10.21.77.1/32"}
    assert "169.254.10.1/32" not in routes
    indexes.clear()
    indexes["new-port"] = 11
    routes.clear()
    addresses.clear()
    networks["new-port"] = networks["old-port"]
    assert scan() == []
    assert scan()[0].name == "new-port"
    addresses["new-port"].append({"local": "10.21.77.2", "prefixlen": 20, "dynamic": True})
    assert scan({"new-port": "10.21.77.1"}) == []
    assert addresses["new-port"] == [{"local": "10.21.77.2", "prefixlen": 20, "dynamic": True}]
    assert not routes
    assert checks[-1] == ("new-port", "10.21.77.2")


def test_conflicting_usb_address_and_multiple_heads_do_not_configure(usb):
    scan, networks, indexes, addresses, routes, _ = usb
    addresses["other"] = [{"local": "169.254.10.2", "prefixlen": 24}]
    assert scan() == scan() == []
    addresses.clear()
    indexes["second"] = 12
    networks["second"] = ("10.21.77.1", "10.21.77.2", 24)
    assert scan() == scan() == []
    assert not routes


def test_fallback_snapshot_requires_egohalo_api_identity(monkeypatch):
    link = discovery.CameraLink("usb-head", 7, "10.21.77.2")
    monkeypatch.setattr(discovery, "camera_links", lambda: {link})
    calls = []
    def discover(found, *, host):
        calls.append((found, host))
        return {"namespace": "wrong-camera"}
    monkeypatch.setattr(discovery, "discover_camera", discover)
    cameras, errors = discovery.discover_cameras({link: "10.21.77.1"})
    assert calls == [(link, "10.21.77.1")]
    assert cameras == []
    assert errors[0]["interface"] == link.name


def test_expired_networkmanager_options_are_not_a_lease(monkeypatch):
    monkeypatch.setattr(discovery.time, "time", lambda: 120)
    monkeypatch.setattr(discovery.subprocess, "run", lambda *_a, **_kw: SimpleNamespace(stdout=(
        "DHCP4.OPTION[3]:dhcp_server_identifier = 169.254.10.1\n"
        "DHCP4.OPTION[6]:expiry = 119\n"
        "DHCP4.OPTION[7]:subnet_mask = 255.255.255.0\n"
    )))
    with pytest.raises(ValueError, match="expired"):
        discovery.dhcp_peer(discovery.CameraLink("usb-head", 7, "169.254.10.2"))
