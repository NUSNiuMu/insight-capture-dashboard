"""Verify live USB domains reach both relay and direct preview routing."""

import json
from io import BytesIO
from types import SimpleNamespace

import pytest

from insight_capture.runtime import discovery
from insight_capture.runtime.ros import domain_relay


@pytest.mark.parametrize(('reported', 'expected'), [('0', 0), (20, 20), (True, None), ('233', None)])
def test_camera_discovery_reads_valid_domain(monkeypatch, reported, expected):
    link = discovery.CameraLink('usb-wrist', 7, '169.254.20.2')
    data = {
        'camera-config': {'cameraNamespace': 'insight3_a'},
        'ip-config': {'masterIp': '169.254.20.1', 'slaveIp': link.address},
        'ros-domain-id': {'rosDomainId': reported},
    }
    monkeypatch.setattr(discovery, 'build_opener', lambda *_: SimpleNamespace(
        open=lambda url, **_: BytesIO(json.dumps({'success': True, 'data': data[url.rsplit('/', 1)[1]]}).encode())
    ))
    camera = discovery.discover_camera(link, host='169.254.20.1')
    assert camera['namespace'] == 'insight3_a'
    assert camera.get('ros_domain_id') == expected


def test_repeated_usb_address_cannot_claim_a_role_on_another_port(monkeypatch, tmp_path):
    head = discovery.CameraLink('head', 7, '10.3.1.2')
    wrist = discovery.CameraLink('other', 8, head.address)
    left = discovery.CameraLink('left', 9, '10.3.2.2')
    links = {head, wrist, left}
    probes = []

    def probe(link):
        probes.append(link)
        return vars(link)

    monkeypatch.setattr(discovery, 'camera_links', lambda: links)
    monkeypatch.setattr(discovery, 'discover_camera', probe)
    cameras, errors = discovery.discover_cameras()
    assert probes == [left] and cameras == [vars(left)]
    assert {item['interface'] for item in errors} == {'head', 'other'}
    snapshot = tmp_path / 'before-reconnect.json'
    snapshot.write_text(json.dumps({'monotonic_s': discovery.time.monotonic(),
                                    'cameras': [vars(head), vars(left)]}))
    assert discovery.resolved_cameras(snapshot) == [vars(left)]
    read_snapshot = discovery.resolved_cameras
    monkeypatch.setattr(discovery, 'resolved_cameras', lambda: [
        dict(row, namespace=row['name'], host='10.3.2.1') for row in read_snapshot(snapshot)])
    monkeypatch.setattr(discovery, 'camera_link_generations', lambda live: {(item, 1) for item in live})
    previous = {'head': ((head, 1, '10.3.1.1'), dict(vars(head), namespace='head', host='10.3.1.1'))}
    assert set(discovery.resolved_camera_peers(previous)) == {'left'}
    assert discovery.retain_verified_links({}, links, {'head': head}, {'head'}) == {}
    links.remove(wrist)
    assert read_snapshot(snapshot) == [vars(head), vars(left)]
    assert not discovery.discover_cameras()[1]


def test_retains_detected_domain_only_on_the_same_usb_generation(monkeypatch):
    link = discovery.CameraLink('usb-wrist', 7, '169.254.20.2')
    peer = dict(vars(link), host='169.254.20.1', namespace='insight3_a', ros_domain_id=0)
    scans = iter([[peer], [], []])
    carriers = iter([1, 1, 2])
    monkeypatch.setattr(discovery, 'resolved_cameras', lambda: next(scans))
    monkeypatch.setattr(discovery, 'camera_links', lambda: {link})
    monkeypatch.setattr(discovery, 'camera_link_generations', lambda _: {(link, next(carriers))})
    previous = {}
    assert discovery.resolved_camera_peers(previous)['insight3_a']['ros_domain_id'] == 0
    assert discovery.resolved_camera_peers(previous)['insight3_a']['ros_domain_id'] == 0
    assert discovery.resolved_camera_peers(previous) == {}


def test_relays_only_cameras_outside_the_capture_domain(monkeypatch):
    cameras = [dict(namespace='egohalo', ros_domain_id=0), dict(namespace='insight3_a'),
               dict(namespace='insight3_b'), dict(namespace='missing')]
    peers = {
        name: {'name': name, 'index': index, 'address': f'169.254.{index}.2', 'ros_domain_id': domain}
        for index, (name, domain) in enumerate([('egohalo', 0), ('insight3_a', 0), ('insight3_b', 20)], 1)
    }
    monkeypatch.setattr(domain_relay, 'camera_link_generations', frozenset)
    groups, links = domain_relay._detected_sources({'ros_domain_id': 20, 'cameras': cameras}, peers)
    assert groups == {0: cameras[:2]}
    assert {link.name for link in links[0]} == {'egohalo', 'insight3_a'}
    peers['insight3_b']['ros_domain_id'] = 0
    assert domain_relay._detected_sources({'ros_domain_id': 0, 'cameras': cameras}, peers) == ({}, {})


def test_preview_rebinds_to_the_detected_domain_and_restores_viewers(monkeypatch):
    pytest.importorskip('aiohttp')
    from insight_capture.media import webrtc_worker

    monkeypatch.setattr(webrtc_worker, '_die_with_parent', lambda: None)
    scans = iter([{'egohalo': {'ros_domain_id': 0}}, {'egohalo': {'ros_domain_id': 20}}])
    monkeypatch.setattr(discovery, 'resolved_camera_peers', lambda *_: next(scans))
    observed = []

    class Reader:
        def __init__(self, cameras, *_):
            observed.append(('open', cameras[0]['ros_domain_id']))

        def set_demand(self, name, fps):
            observed.append((name, fps))

        def close(self):
            observed.append('close')

    monkeypatch.setattr(webrtc_worker, '_H264Reader', Reader)
    commands = iter([('head', 30), None])
    connection = SimpleNamespace(poll=lambda _: True, recv=lambda: next(commands), close=lambda: None)
    webrtc_worker._read_h264([{'name': 'head', 'namespace': 'egohalo', 'ros_domain_id': 0}], False,
                             'reliable', connection, webrtc_worker.os.getppid(), auto=True)
    assert observed == [('open', 0), ('head', 30), 'close', ('open', 20), ('head', 30), 'close']
