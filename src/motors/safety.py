"""ROS safety events for standalone owners, without taking motor or serial ownership.

Callbacks run on the caller thread for local requests and on the ROS thread for
received requests. They MUST only signal thread-safe events/queues; motor access
and recovery belong to the existing owner thread. Stop callbacks are idempotent
because DDS may also deliver the immediate local stop's own publication.
"""
from __future__ import annotations

import threading
import time
import uuid

ESTOP_TOPIC = '/safety/estop'
RECONNECT_TOPIC = '/safety/reconnect'
LIGHT_TOPIC = '/arm/signal_light'


class SafetyEventOrder:
    """Reject stale/duplicate recovery across the two live ROS event topics.

    DDS orders a writer's samples, not callbacks across these two topics. The
    source timestamps share the host clock on the supported single-NUC setup.
    This is not clock synchronization for distributed hosts. Stops always apply;
    unknown remote recovery timestamps fail closed. ``None`` denotes a direct
    local call, not missing metadata from a ROS subscription.
    """
    def __init__(self, *, clock=time.time_ns):
        self.clock = clock
        self.lock = threading.Lock()
        self.last_stop_ns = 0
        self.last_reconnect_ns = 0

    @staticmethod
    def source_timestamp(info):
        stamp = info.get('source_timestamp') if isinstance(info, dict) else getattr(info, 'source_timestamp', None)
        return stamp if type(stamp) is int and stamp > 0 else None

    def stop(self, info=None):
        stamp = self.clock() if info is None else self.source_timestamp(info)
        # An unidentifiable STOP is still authoritative from receipt onward.
        if stamp is None:
            stamp = self.clock()
        with self.lock:
            self.last_stop_ns = max(self.last_stop_ns, stamp)

    def reconnect(self, info=None):
        stamp = self.clock() if info is None else self.source_timestamp(info)
        if stamp is None:
            return False
        with self.lock:
            if stamp <= max(self.last_stop_ns, self.last_reconnect_ns):
                return False
            self.last_reconnect_ns = stamp
            return True


class SafetyLink:
    """A private ROS context and executor for live safety events.

    ``connected`` means this local ROS participant is running, not that another
    process has acknowledged a stop. All participants must share a ROS domain.
    Reconnect is volatile: a newly started owner never replays an old request.
    The owner must latch E-stop itself and give it priority over reconnect.

    Start/close belong to the owner thread. This module imports ROS only in
    start(), so an optional link can be used in offline simulation without ROS.
    """

    def __init__(self, on_estop, on_reconnect, *, required=False):
        if not callable(on_estop) or not callable(on_reconnect):
            raise TypeError('Safety callbacks must be callable event/queue signals')
        self.on_estop = on_estop
        self.on_reconnect = on_reconnect
        self.required = required
        self._lock = threading.RLock()
        self.order = SafetyEventOrder()
        self._stop = threading.Event()
        self._connected = False
        self._error = None
        self._context = self._node = self._executor = self._thread = None
        self._estop_publisher = self._reconnect_publisher = self._light_publisher = None
        self._empty = self._string = None

    @property
    def connected(self):
        with self._lock:
            return self._connected

    @property
    def error(self):
        with self._lock:
            return self._error

    def start(self):
        """Start ROS, or return False for an unavailable optional simulation link."""
        if self.connected:
            return True
        self.close()
        self._stop.clear()
        self._error = None
        try:
            from rclpy.context import Context
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from std_msgs.msg import Empty, String

            self._context = Context()
            # Do not parse a standalone app's CLI or alter the default context.
            self._context.init(args=[])
            self._node = Node('forge_safety_' + uuid.uuid4().hex,
                              context=self._context, use_global_arguments=False)
            qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self._empty, self._string = Empty, String
            self._estop_publisher = self._node.create_publisher(Empty, ESTOP_TOPIC, qos)
            self._reconnect_publisher = self._node.create_publisher(Empty, RECONNECT_TOPIC, qos)
            self._light_publisher = self._node.create_publisher(String, LIGHT_TOPIC, qos)
            self._node.create_subscription(Empty, ESTOP_TOPIC, self._receive_estop, qos)
            self._node.create_subscription(Empty, RECONNECT_TOPIC, self._receive_reconnect, qos)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            self._connected = True
            self._thread = threading.Thread(target=self._spin, name='forge-safety', daemon=True)
            self._thread.start()
            if self.required and not self.connected:
                raise RuntimeError(self.error or 'ROS executor did not start')
            return self.connected
        except Exception as exc:
            self._error = f'ROS safety link unavailable: {exc}'
            self.close()
            if self.required:
                raise RuntimeError(self._error) from exc
            return False

    def _receive_estop(self, _message, info):
        self.order.stop(info)
        self.on_estop()

    def _receive_reconnect(self, _message, info):
        if self.order.reconnect(info):
            self.on_reconnect()

    def _failed(self, exc):
        with self._lock:
            self._error = f'ROS safety link failed: {exc}'
            self._connected = False
            self._stop.set()
        # Losing this communication path must notify the motor-owning thread.
        try:
            self.order.stop()
            self.on_estop()
        except Exception as callback_error:
            with self._lock:
                self._error += f'; stop notification failed: {callback_error}'

    def _spin(self):
        try:
            while not self._stop.is_set():
                if not self._context.ok():
                    raise RuntimeError('private ROS context stopped')
                self._executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            if not self._stop.is_set():
                self._failed(exc)

    def _publish(self, attribute, message):
        try:
            with self._lock:
                publisher = getattr(self, attribute)
                if not self._connected or publisher is None:
                    return False
                publisher.publish(message)
            return True
        except Exception as exc:
            self._failed(exc)
            return False

    def estop(self):
        """Signal the local owner first, then notify other live owners."""
        self.order.stop()
        try:
            self.on_estop()
        finally:
            if self._empty is not None:
                self._publish('_estop_publisher', self._empty())

    def reconnect(self):
        """Request disabled recovery once, via ROS self-delivery when connected.

        Unlike stop, recovery is not latency-critical. Using one receive path
        avoids running local recovery a second time when its own publication
        arrives. Jazzy's callback metadata does not expose the writer GID, so
        time/count-based echo suppression could discard another owner's event.
        """
        if self.required and not self.connected:
            raise RuntimeError(self.error or 'ROS safety link is not running')
        if self.connected:
            self._publish('_reconnect_publisher', self._empty())
        elif self.order.reconnect():
            self.on_reconnect()

    def publish_light(self, color):
        if color not in ('R', 'Y', 'G'):
            raise ValueError('Signal light color must be R, Y or G')
        if self._string is None:
            return False
        return self._publish('_light_publisher', self._string(data=color))

    def close(self):
        """Join this executor and destroy only this link's private ROS resources."""
        with self._lock:
            self._connected = False
            self._stop.set()
            executor, thread = self._executor, self._thread
        if executor is not None:
            executor.wake()
        if thread is not None and thread.is_alive():
            if thread is threading.current_thread():
                raise RuntimeError('Close SafetyLink from its owner thread, not a callback')
            thread.join(timeout=2.)
            if thread.is_alive():
                raise RuntimeError('Safety callback did not return; ROS resources remain owned')
        if executor is not None:
            executor.shutdown(timeout_sec=1.)
        if self._node is not None:
            self._node.destroy_node()
        if self._context is not None:
            self._context.try_shutdown()
            self._context.destroy()
        self._context = self._node = self._executor = self._thread = None
        self._estop_publisher = self._reconnect_publisher = self._light_publisher = None
        self._empty = self._string = None
