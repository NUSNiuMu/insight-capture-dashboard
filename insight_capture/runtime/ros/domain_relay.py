"""Relay configured device topics between ROS domains without rewriting clocks."""

import argparse
import json
import os
import signal
import time
import multiprocessing
from pathlib import Path

from insight_capture.core.config import dashboard_streams, enabled_cameras
from insight_capture.runtime.discovery import (
    CameraLink, camera_link_generations, camera_links, resolved_camera_peers, resolved_cameras, retain_verified_links,
)
from insight_capture.runtime.ros.network import local_ipv4_addresses


def _active_sources(groups, verified_links, peers=None):
    addresses = local_ipv4_addresses()
    links = camera_links()
    if peers is None:
        try:
            peers = resolved_cameras()
        except (OSError, ValueError, KeyError):
            peers = []
    discovered = {peer["namespace"]: CameraLink(peer["name"], peer["index"], peer["address"])
                  for peer in peers}
    namespaces = {camera.get("namespace") for cameras in groups.values() for camera in cameras
                  if camera.get("relay_host_address")}
    retained = retain_verified_links(discovered, links, verified_links, namespaces)
    verified_links.clear()
    verified_links.update(retained)
    addresses_by_namespace = {name: link.address for name, link in retained.items()}
    active = {}
    for source, cameras in groups.items():
        required = {addresses_by_namespace.get(camera.get("namespace"), camera["relay_host_address"])
                    for camera in cameras if camera.get("relay_host_address")}
        if required <= addresses:
            active[source] = camera_link_generations(link for link in links if link.address in required)
    return active


def relay_topics(camera):
    base = f"/{camera['namespace']}/camera"
    topics = {}
    for stream in dashboard_streams(camera):
        topics[stream["topic"]] = (
            "sensor_msgs/msg/Image" if stream["type"] == "image"
            else "sensor_msgs/msg/CompressedImage"
        )
        topics[stream["camera_info_topic"]] = "sensor_msgs/msg/CameraInfo"
    topics.update({
        base + "/vio_100hz": "geometry_msgs/msg/PoseStamped",
        base + "/vio_image": "geometry_msgs/msg/PoseStamped",
        base + "/imu": "sensor_msgs/msg/Imu",
        base + "/vio_status": "std_msgs/msg/String",
    })
    return topics


def _relay_domain(domain, source, cameras):
    """Give each source domain its own interpreter so high-rate streams cannot starve peers."""
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    import rclpy
    from rclpy.context import Context
    from rclpy.signals import SignalHandlerOptions
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from tf2_msgs.msg import TFMessage

    contexts, nodes, executors = [], [], []
    output_context = Context()
    rclpy.init(context=output_context, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    contexts.append(output_context)
    output = rclpy.create_node("device_domain_relay_output", context=output_context)
    nodes.append(output)
    last_data, states = {}, {}
    pending = set()

    def forward(publisher, topic):
        def receive(data):
            publisher.publish(data)
            last_data[topic] = time.monotonic()
        return receive

    try:
        context = Context()
        rclpy.init(context=context, domain_id=source, signal_handler_options=SignalHandlerOptions.NO)
        contexts.append(context)
        node = rclpy.create_node(f"device_domain_relay_{source}", context=context)
        nodes.append(node)

        def subscribe(topic, kind):
            cls = get_message(kind)
            publisher = output.create_publisher(cls, topic, 30)
            # Image publishers are reliable; preserve complete encoded AUs.
            qos = 30 if kind.endswith(("Image", "CameraInfo")) else qos_profile_sensor_data
            callback = publisher.publish
            if kind.endswith("Image") or topic.endswith("/vio_100hz"):
                last_data[topic] = None
                callback = forward(publisher, topic)
            node.create_subscription(cls, topic, callback, qos, raw=True)

        for camera in cameras:
            topics = relay_topics(camera)
            for topic, kind in topics.items():
                subscribe(topic, kind)
            pending.update(topic for topic in camera.get("record_topics", [])
                           if topic.startswith(f"/{camera['namespace']}/camera/") and topic not in topics)
        prefixes = tuple(str(c["namespace"]) + "_" for c in cameras)
        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = output.create_publisher(TFMessage, "/tf_static", static_qos)
        cache = {}
        def forward_tf(message, prefixes=prefixes, publisher=publisher, cache=cache):
            for transform in message.transforms:
                if transform.child_frame_id.startswith(prefixes):
                    cache[transform.child_frame_id] = transform
            if cache:
                publisher.publish(TFMessage(transforms=list(cache.values())))
        node.create_subscription(
            TFMessage, "/tf_static", forward_tf,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        executors.append(executor)
        print(f"Relaying device topics from domain {source} to {domain}", flush=True)
        next_check = time.monotonic() + 2
        while context.ok():
            executor.spin_once(timeout_sec=.1)
            now = time.monotonic()
            if now < next_check:
                continue
            next_check = now + 2
            if pending:
                for topic, types in node.get_topic_names_and_types():
                    if topic in pending and len(types) == 1:
                        subscribe(topic, types[0])
                        pending.remove(topic)
            for topic, last in last_data.items():
                publishers = node.count_publishers(topic)
                if last is not None and now - last <= 2:
                    state = "forwarding"
                elif publishers:
                    state = "publishers visible, no recent samples"
                else:
                    state = "no source publisher discovered"
                if states.get(topic) != state:
                    print(f"ROS domain {source} -> {domain} {topic}: {state} (source publishers={publishers})",
                          flush=True)
                    states[topic] = state
    except KeyboardInterrupt:
        pass
    finally:
        for executor in executors:
            executor.shutdown(timeout_sec=2)
        for node in nodes:
            node.destroy_node()
        for context in contexts:
            rclpy.try_shutdown(context=context)


def _detected_sources(config, peers):
    domain = int(config['ros_domain_id'])
    groups, links = {}, {}
    for camera in enabled_cameras(config):
        peer = peers.get(camera.get('namespace'))
        if peer is None:
            continue
        source = peer.get('ros_domain_id', int(camera.get('ros_domain_id', domain)))
        if source != domain:
            groups.setdefault(source, []).append(camera)
            links.setdefault(source, set()).add(CameraLink(peer['name'], peer['index'], peer['address']))
    return groups, {source: camera_link_generations(items) for source, items in links.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    args = parser.parse_args()
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    config = json.loads(args.config.read_text())
    domain = int(config["ros_domain_id"])
    groups = {}
    for camera in enabled_cameras(config):
        source = int(camera.get("ros_domain_id", domain))
        if source != domain:
            groups.setdefault(source, []).append(camera)
    # Do not fork an initialized DDS runtime; children construct their own contexts.
    context = multiprocessing.get_context("spawn")
    workers = {}
    verified_links = {}
    verified_peers = {}
    auto = config.get("ros_transport", {}).get("camera_usb_only", False)
    if not groups and not auto:
        return
    configured_groups = groups
    for source, cameras in configured_groups.items():
        required = sorted({camera["relay_host_address"] for camera in cameras if camera.get("relay_host_address")})
        if required:
            print(f"Source domain {source}: configured USB addresses {', '.join(required)}; "
                  "verified discovery takes precedence", flush=True)
    try:
        while True:
            if auto:
                peers = resolved_camera_peers(verified_peers)
                groups, active = _detected_sources(config, peers)
                addresses = {peer["address"] for peer in peers.values()}
                fallback = {
                    source: [camera for camera in cameras
                             if camera.get("namespace") not in peers
                             and camera.get("relay_host_address") not in addresses]
                    for source, cameras in configured_groups.items()
                }
                fallback = {source: cameras for source, cameras in fallback.items() if cameras}
                for source, links in _active_sources(fallback, verified_links, peers.values()).items():
                    groups.setdefault(source, []).extend(fallback[source])
                    active[source] = active.get(source, frozenset()) | links
            else:
                active = _active_sources(groups, verified_links)
            for source, (worker, links, cameras) in list(workers.items()):
                if active.get(source) == links and groups.get(source) == cameras:
                    if worker.exitcode is not None:
                        raise RuntimeError(f"Device relay exited unexpectedly: {worker.exitcode}")
                    continue
                del workers[source]
                if worker.is_alive():
                    worker.terminate()
                worker.join(timeout=6)
                if worker.is_alive():
                    worker.kill()
                    worker.join()
                reason = "changed" if source in active else "absent"
                print(f"Source domain {source} USB link {reason}; relay disposed", flush=True)
            for source in active.keys() - workers.keys():
                worker = context.Process(target=_relay_domain, args=(domain, source, groups[source]))
                worker.start()
                workers[source] = (worker, active[source], groups[source])
            # Disposing a removed link also withdraws its target-domain locators.
            time.sleep(.5)
    except KeyboardInterrupt:
        pass
    finally:
        for worker, _, _ in workers.values():
            if worker.is_alive():
                worker.terminate()
        for worker, _, _ in workers.values():
            worker.join(timeout=6)
            if worker.is_alive():
                worker.kill()
                worker.join()


if __name__ == "__main__":
    main()
