"""One renewable ROS participant for camera inputs, retaining application state."""

import os
import threading
import traceback

from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from insight_capture.runtime.discovery import camera_link_generations
from insight_capture.runtime.ros.network import camera_transport_links, refresh_ros_network


class CameraInputs:
    def __init__(self, owner, *, before_reconnect=None, on_failure=None):
        self.owner = owner
        self.on_failure = on_failure
        self.before_reconnect = before_reconnect
        self.domain = owner.context.get_domain_id()
        self.specs = []
        self.preview_fallbacks = {}
        self.lock = threading.RLock()
        self.closed = threading.Event()
        self.generation = 0
        self.threads = []
        self.links = camera_transport_links()
        self._link_generations = camera_link_generations(self.links)
        self._create_node(self.links)

    def _create_node(self, links):
        refresh_ros_network(links)
        self.context = Context()
        self.context.init(domain_id=self.domain)
        self.node, self.executor = self._make_endpoint("_inputs")
        self.raw_input = None

    def _make_endpoint(self, suffix):
        node = Node(self.owner.get_name() + suffix, context=self.context)
        executor = SingleThreadedExecutor(context=self.context)
        executor.add_node(node)
        return node, executor

    def create_subscription(self, *args, **kwargs):
        subscription = self._subscribe(args, kwargs)
        self.specs.append((args, kwargs))
        return subscription

    def _subscribe(self, args, kwargs):
        if not kwargs.get("raw"):
            return self.node.create_subscription(*args, **kwargs)
        # Let ordered encoded frames drain even when raw image callbacks are busy.
        if self.raw_input is None:
            self.raw_input = self._make_endpoint("_encoded_inputs")
        return self.raw_input[0].create_subscription(*args, **kwargs)

    def set_preview_fallback(self, topic, args=None, kwargs=None):
        with self.lock:
            if self.closed.is_set():
                return
            if args is None:
                previous = self.preview_fallbacks.pop(topic, None)
                if previous is not None:
                    self.node.destroy_subscription(previous[2])
            elif topic not in self.preview_fallbacks:
                self.preview_fallbacks[topic] = (args, kwargs, self.node.create_subscription(*args, **kwargs))

    def published_topics(self, *, with_types=False):
        """Read the live input participant, including after a USB/IP renewal."""
        with self.lock:
            if self.closed.is_set():
                raise RuntimeError("Camera input participant is closed")
            topics = {name: types for name, types in self.node.get_topic_names_and_types()
                      if self.node.count_publishers(name) > 0}
            return topics if with_types else list(topics)

    def _fail(self, message):
        if self.closed.is_set():
            return
        self.owner.get_logger().fatal(message + ":\n" + traceback.format_exc())
        if self.on_failure is None:
            # Standalone workers have no recorder to drain.
            os._exit(1)
        else:
            self.on_failure()

    def _spin(self, executor):
        try:
            executor.spin()
        except Exception:
            self._fail("Camera input executor failed")

    def _start_executor(self):
        for node, executor in self._endpoints():
            thread = threading.Thread(target=self._spin, args=(executor,), name=node.get_name(), daemon=True)
            self.threads.append(thread)
            thread.start()

    def _endpoints(self):
        yield self.node, self.executor
        if self.raw_input is not None:
            yield self.raw_input

    def start(self):
        self._start_executor()
        threading.Thread(target=self._monitor, name="camera_network", daemon=True).start()

    def _stop_executor(self):
        for _, executor in self._endpoints():
            executor.shutdown()
        for thread in self.threads:
            thread.join()
        self.threads.clear()
        for node, _ in self._endpoints():
            node.destroy_node()
        self.context.try_shutdown()

    def refresh(self, links):
        with self.lock:
            if self.closed.is_set():
                return
            self._stop_executor()
            if self.before_reconnect is not None:
                self.before_reconnect()
            self._create_node(links)
            for args, kwargs in self.specs:
                self._subscribe(args, kwargs)
            for topic, (args, kwargs, _) in self.preview_fallbacks.items():
                self.preview_fallbacks[topic] = (args, kwargs, self.node.create_subscription(*args, **kwargs))
            self.generation += 1
            self.links = links
            self._link_generations = camera_link_generations(links)
            self._start_executor()
            self.owner.events.changed("camera_transport", self.owner.get_name(), "reconnected",
                f"Input participant renewed, generation={self.generation}",
                ros_domain_id=self.domain, camera_links=[vars(link) for link in sorted(self.links, key=lambda x:x.name)])

    def _monitor(self):
        while not self.closed.wait(5.):
            try:
                links = camera_transport_links()
            except OSError as exc:
                self.owner.events.changed("camera_transport", self.owner.get_name(), "scan_failed", str(exc), level="warning")
                continue
            if camera_link_generations(links) != self._link_generations:
                try:
                    self.refresh(links)
                except Exception:
                    self._fail("Camera input reconnection failed")
                    return

    def close(self):
        if self.closed.is_set():
            return
        self.closed.set()
        with self.lock:
            self._stop_executor()
