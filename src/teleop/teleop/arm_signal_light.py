"""Forward ROS arm status over USB to a standalone ESP32 signal light."""
import time

from motor_control.arm_signal import ARM_LIGHT_COLORS, ARM_LIGHT_TOPIC
from .radio_stream import RadioStream
from motors.safety import ESTOP_TOPIC, RECONNECT_TOPIC, SafetyEventOrder


def main(args=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String, Empty

    class SignalLight(Node):
        def __init__(self):
            super().__init__("arm_signal_light")
            self.declare_parameter("serial_port", "")
            port = self.get_parameter("serial_port").value
            if not port:
                raise ValueError("Set serial_port to the ESP32 USB device")
            self.color, self.last_status = "R", float("-inf")
            self.estopped = False
            self.safety_order = SafetyEventOrder()
            self.create_subscription(Empty, ESTOP_TOPIC, lambda msg, info: self.stop(msg, info), 10)
            self.create_subscription(Empty, RECONNECT_TOPIC, lambda msg, info: self.reconnect(msg, info), 10)
            self.stream = RadioStream(port)
            self.create_subscription(String, ARM_LIGHT_TOPIC, self.update, 1)
            self.create_timer(0.05, self.send, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def stop(self, _message, info=None):
            self.safety_order.stop(info)
            self.estopped = True
            self.stream.write_light('R')

        def reconnect(self, _message, info=None):
            if not self.safety_order.reconnect(info):
                return
            self.estopped = False
            self.color, self.last_status = 'R', float('-inf')

        def update(self, message):
            self.color = message.data if message.data in ARM_LIGHT_COLORS else "R"
            self.last_status = time.monotonic()

        def send(self):
            now = time.monotonic()
            self.stream.poll(now)  # Drain radio CSV if the combined sketch is installed.
            self.stream.write_light(self.color if not self.estopped and now - self.last_status < 0.25 else "R")

    rclpy.init(args=args)
    node = None
    try:
        node = SignalLight()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.stream.write_light("R")
            node.stream.close()
            node.destroy_node()
        rclpy.try_shutdown()
