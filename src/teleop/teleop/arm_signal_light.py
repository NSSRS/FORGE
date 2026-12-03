"""Forward ROS arm status over USB to a standalone ESP32 signal light."""
import time

from motor_control.arm_signal import ARM_LIGHT_COLORS, ARM_LIGHT_TOPIC
from .radio_stream import RadioStream


def main(args=None):
    import rclpy
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from std_msgs.msg import String

    class SignalLight(Node):
        def __init__(self):
            super().__init__("arm_signal_light")
            self.declare_parameter("serial_port", "")
            port = self.get_parameter("serial_port").value
            if not port:
                raise ValueError("Set serial_port to the ESP32 USB device")
            self.color, self.last_status = "R", float("-inf")
            self.stream = RadioStream(port)
            self.create_subscription(String, ARM_LIGHT_TOPIC, self.update, 1)
            self.create_timer(0.05, self.send, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def update(self, message):
            self.color = message.data if message.data in ARM_LIGHT_COLORS else "R"
            self.last_status = time.monotonic()

        def send(self):
            now = time.monotonic()
            self.stream.poll(now)  # Drain radio CSV if the combined sketch is installed.
            self.stream.write_light(self.color if now - self.last_status < 0.25 else "R")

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
