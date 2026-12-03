"""Safety bridge event delivery and lifecycle, without motors or serial ports."""
import source_paths
import sys
import threading
import time
import inspect
import types
import unittest
from unittest.mock import patch

from motors.safety import ESTOP_TOPIC, LIGHT_TOPIC, RECONNECT_TOPIC, SafetyEventOrder, SafetyLink


class FakeRos:
    def __init__(self):
        self.contexts = []
        self.nodes = []
        self.executors = []
        self.publications = []
        self.fail_publish = False
        self.fail_spin = False
        runtime = self

        class Context:
            def __init__(self):
                self.running = False
                self.destroyed = False
                runtime.contexts.append(self)
            def init(self, args):
                self.args = args
                self.running = True
            def ok(self):
                return self.running
            def try_shutdown(self):
                self.running = False
            def destroy(self):
                self.destroyed = True

        class Publisher:
            def __init__(self, topic):
                self.topic = topic
            def publish(self, message):
                if runtime.fail_publish:
                    raise RuntimeError('publish failed')
                runtime.publications.append((self.topic, message))

        class Node:
            def __init__(self, name, *, context, use_global_arguments):
                self.context = context
                self.global_args = use_global_arguments
                self.subscriptions = {}
                self.qos = []
                self.destroyed = False
                runtime.nodes.append(self)
            def create_publisher(self, message_type, topic, qos):
                self.qos.append(qos)
                return Publisher(topic)
            def create_subscription(self, message_type, topic, callback, qos):
                self.qos.append(qos)
                self.subscriptions[topic] = callback
            def destroy_node(self):
                self.destroyed = True

        class Executor:
            def __init__(self, *, context):
                self.context = context
                self.woken = threading.Event()
                self.stopped = False
                runtime.executors.append(self)
            def add_node(self, node):
                self.node = node
            def spin_once(self, timeout_sec):
                self.woken.wait(min(timeout_sec, .01))
                self.woken.clear()
                if runtime.fail_spin:
                    raise RuntimeError('executor failed')
            def wake(self):
                self.woken.set()
            def shutdown(self, timeout_sec):
                self.stopped = True

        class Empty:
            pass

        class String:
            def __init__(self, *, data):
                self.data = data

        def module(name, **members):
            result = types.ModuleType(name)
            result.__dict__.update(members)
            return result

        self.modules = {
            'rclpy': module('rclpy'),
            'rclpy.context': module('rclpy.context', Context=Context),
            'rclpy.node': module('rclpy.node', Node=Node),
            'rclpy.executors': module('rclpy.executors', SingleThreadedExecutor=Executor),
            'rclpy.qos': module('rclpy.qos', QoSProfile=lambda **kwargs: kwargs,
                                DurabilityPolicy=types.SimpleNamespace(VOLATILE='volatile'),
                                ReliabilityPolicy=types.SimpleNamespace(RELIABLE='reliable')),
            'std_msgs': module('std_msgs'),
            'std_msgs.msg': module('std_msgs.msg', Empty=Empty, String=String),
        }


class SafetyEventOrderTests(unittest.TestCase):
    def test_reconnect_published_before_newer_stop_cannot_clear_it(self):
        order = SafetyEventOrder(clock=lambda: 1000)
        order.stop({'source_timestamp': 200})
        self.assertFalse(order.reconnect({'source_timestamp': 150}))
        self.assertFalse(order.reconnect({'source_timestamp': 200}))
        self.assertTrue(order.reconnect({'source_timestamp': 201}))
        self.assertFalse(order.reconnect({'source_timestamp': 201}))
        self.assertFalse(order.reconnect({'source_timestamp': 199}))
        order.stop({'source_timestamp': 250})
        order.stop({'source_timestamp': 240})
        self.assertEqual(order.last_stop_ns, 250)
        self.assertFalse(order.reconnect({'source_timestamp': 249}))
        self.assertTrue(order.reconnect(types.SimpleNamespace(source_timestamp=251)))

    def test_invalid_remote_reconnect_fails_closed_and_stop_uses_receipt_fence(self):
        order = SafetyEventOrder(clock=lambda: 1000)
        for info in ({}, {'source_timestamp': 0}, {'source_timestamp': -1},
                     {'source_timestamp': True}, {'source_timestamp': 1.2},
                     {'source_timestamp': '2000'}, types.SimpleNamespace()):
            self.assertFalse(order.reconnect(info))
        self.assertEqual(order.last_reconnect_ns, 0)
        order.stop({})
        self.assertEqual(order.last_stop_ns, 1000)
        self.assertFalse(order.reconnect({'source_timestamp': 999}))
        self.assertTrue(order.reconnect({'source_timestamp': 1001}))

    def test_local_calls_use_host_time_and_stop_is_never_deduplicated(self):
        now = [100]
        order = SafetyEventOrder(clock=lambda: now[0])
        order.stop()
        self.assertEqual(order.last_stop_ns, 100)
        self.assertFalse(order.reconnect())
        now[0] = 101
        self.assertTrue(order.reconnect())
        self.assertFalse(order.reconnect())
        now[0] = 102
        order.stop()
        self.assertEqual(order.last_stop_ns, 102)


class SafetyLinkTests(unittest.TestCase):
    def test_missing_ros_optional_and_required(self):
        events = []
        with patch.dict(sys.modules, {'rclpy.context': None}):
            optional = SafetyLink(lambda: events.append('stop'), lambda: events.append('recover'))
            self.assertFalse(optional.start())
            self.assertIn('unavailable', optional.error)
            optional.estop()
            optional.reconnect()
            self.assertEqual(events, ['stop', 'recover'])
            self.assertFalse(optional.publish_light('R'))
            required = SafetyLink(lambda: None, lambda: None, required=True)
            with self.assertRaisesRegex(RuntimeError, 'unavailable'):
                required.start()
            with self.assertRaises(RuntimeError):
                required.reconnect()
            optional.close()
            required.close()

    def test_local_stop_precedes_publication_and_received_events_do_not_republish(self):
        ros = FakeRos()
        events = []
        with patch.dict(sys.modules, ros.modules):
            link = SafetyLink(lambda: events.append(('stop', len(ros.publications))),
                              lambda: events.append(('recover', len(ros.publications))))
            self.addCleanup(link.close)
            self.assertTrue(link.start())
            self.assertTrue(link.start())
            self.assertEqual(len(ros.contexts), 1)
            link.estop()
            link.reconnect()
            self.assertEqual(events, [('stop', 0)])
            self.assertEqual([topic for topic, _ in ros.publications], [ESTOP_TOPIC, RECONNECT_TOPIC])
            node = ros.nodes[0]
            node.subscriptions[ESTOP_TOPIC](object(), {'source_timestamp': time.time_ns()})
            node.subscriptions[RECONNECT_TOPIC](object(), {'source_timestamp': time.time_ns()})
            self.assertEqual(len(ros.publications), 2)
            self.assertEqual([event for event, _ in events], ['stop', 'stop', 'recover'])
            self.assertTrue(link.publish_light('R'))
            self.assertEqual(ros.publications[-1][0], LIGHT_TOPIC)
            self.assertEqual(ros.publications[-1][1].data, 'R')
            with self.assertRaises(ValueError):
                link.publish_light('blue')
            self.assertTrue(all(q['reliability'] == 'reliable' and q['durability'] == 'volatile'
                                for q in node.qos))
            self.assertFalse(node.global_args)

    def test_close_is_idempotent_and_does_not_stop_another_context(self):
        ros = FakeRos()
        with patch.dict(sys.modules, ros.modules):
            Context = ros.modules['rclpy.context'].Context
            other = Context()
            other.init(args=[])
            link = SafetyLink(lambda: None, lambda: None)
            self.assertTrue(link.start())
            own = ros.contexts[1]
            thread = link._thread
            link.close()
            link.close()
            self.assertFalse(thread.is_alive())
            self.assertFalse(link.connected)
            self.assertFalse(own.running)
            self.assertTrue(own.destroyed)
            self.assertTrue(other.running)
            self.assertFalse(other.destroyed)
            self.assertTrue(ros.nodes[0].destroyed)
            self.assertTrue(ros.executors[0].stopped)

    def test_local_reconnect_runs_only_when_ros_delivers_its_request(self):
        ros = FakeRos()
        recovered = []
        with patch.dict(sys.modules, ros.modules):
            link = SafetyLink(lambda: None, lambda: recovered.append(True), required=True)
            self.addCleanup(link.close)
            link.start()
            link.reconnect()
            self.assertEqual(recovered, [])
            ros.nodes[0].subscriptions[RECONNECT_TOPIC](ros.publications[0][1], {'source_timestamp': time.time_ns()})
            self.assertEqual(recovered, [True])

    def test_received_metadata_rejects_reordered_and_duplicate_recovery(self):
        ros = FakeRos()
        events = []
        with patch.dict(sys.modules, ros.modules):
            link = SafetyLink(lambda: events.append('stop'), lambda: events.append('recover'))
            self.addCleanup(link.close)
            link.start()
            callbacks = ros.nodes[0].subscriptions
            # rclpy chooses a one-argument callback if that signature can bind;
            # both callbacks must require the second metadata argument.
            for callback in callbacks.values():
                with self.assertRaises(TypeError):
                    inspect.signature(callback).bind(object())
            callbacks[ESTOP_TOPIC](object(), {'source_timestamp': 200})
            for stamp in (150, 200, 0):
                callbacks[RECONNECT_TOPIC](object(), {'source_timestamp': stamp})
            self.assertEqual(events, ['stop'])
            callbacks[RECONNECT_TOPIC](object(), {'source_timestamp': 201})
            callbacks[RECONNECT_TOPIC](object(), {'source_timestamp': 201})
            self.assertEqual(events, ['stop', 'recover'])
            callbacks[ESTOP_TOPIC](object(), {'source_timestamp': 199})
            self.assertEqual(events, ['stop', 'recover', 'stop'])

    def test_publish_failure_requests_local_stop_and_blocks_required_reconnect(self):
        ros = FakeRos()
        stopped = threading.Event()
        with patch.dict(sys.modules, ros.modules):
            link = SafetyLink(stopped.set, lambda: None, required=True)
            self.addCleanup(link.close)
            link.start()
            ros.fail_publish = True
            self.assertFalse(link.publish_light('G'))
            self.assertTrue(stopped.is_set())
            self.assertFalse(link.connected)
            self.assertIn('publish failed', link.error)
            with self.assertRaises(RuntimeError):
                link.reconnect()

    def test_executor_failure_notifies_the_owner(self):
        ros = FakeRos()
        stopped = threading.Event()
        with patch.dict(sys.modules, ros.modules):
            link = SafetyLink(stopped.set, lambda: None, required=True)
            self.addCleanup(link.close)
            link.start()
            ros.fail_spin = True
            self.assertTrue(stopped.wait(1.))
            self.assertFalse(link.connected)
            self.assertIn('executor failed', link.error)


if __name__ == '__main__':
    unittest.main()
