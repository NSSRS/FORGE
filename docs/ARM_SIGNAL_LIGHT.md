# FORGE arm signal light

The MC02 connects to the NUC over its existing USB connection. Its active arm
owner publishes status on `/arm/signal_light`. The NUC sends the
light state over the ESP32's USB connection, which also powers the board.
Lamp wiring is pending identification of the lamp's power and control
terminals. The Arduino code reserves the three light pins by default.

| Planned light state | Meaning |
| --- | --- |
| Steady red | Latched E-stop, recovery/fault lockout, lost or stale status, or no valid USB light frame for 300 ms. |
| Flashing yellow | Arm motion at 1 Hz. The ROS MIT driver also indicates a commanded move and a pending stop. |
| Steady green | The active owner reports healthy idle, including a stationary hold; simulation reports simulated state. |

The light takes status from the ROS MIT arm driver or the Pocket ROS node.
The standalone keyboard and weld applications retain separate arm owners and
now publish through the shared ROS safety link. X requests red and latches
E-stop; R requests recovery without restarting motion. See
[software E-stop and reconnect](EMERGENCY_STOP.md) for setup and limitations.

## Wiring

![MC02 and ESP32 on separate NUC USB ports, with the lamp and 12 V supply reserved for later wiring](diagrams/arm-signal-light-wiring.svg)

Connect the MC02 and ESP32 to separate NUC USB ports. Use a USB data cable
for the ESP32. Set the existing 12 V DC supply aside for the lamp. Leave its
leads and the three light GPIOs open until you identify the lamp terminals.
The ESP32 pins are 3.3 V logic. Keep 12 V on the lamp power side.

### ESP32 header pins

Match the GPIO labels printed next to the header on your ESP32 board. The
radio documentation leaves the exact board variant open. Use the physical
header positions below only for an Espressif **ESP32-DevKitC V4**. [Espressif header pinout](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32/esp32-devkitc/user_guide.html#header-block)

| ESP32 header label | Assignment | DevKitC V4 reference |
| --- | --- | --- |
| `IO25` or `25` (GPIO25) | Red logic output reserved. Leave open. | J2 pin 9 |
| `IO32` or `32` (GPIO32) | Yellow logic output reserved. Leave open. | J2 pin 7 |
| `IO33` or `33` (GPIO33) | Green logic output reserved. Leave open. | J2 pin 8 |
| `GND` | Existing ER12 signal ground | J2 pin 14, or another `GND` pad |
| `IO27` or `27` (GPIO27) | Existing ER12 CRSF TX wire. This is radio RX on the ESP32. | J2 pin 11 |
| `IO26` or `26` (GPIO26) | Configured as radio TX. Leave this pad unwired. | J2 pin 10 |
| Board USB socket | NUC USB for power, radio data, and light commands | Onboard USB |

On DevKitC V4, the header pads marked `TX` (GPIO1) and `RX` (GPIO3) are
UART0. Use the onboard USB socket for this connection. The radio wiring and
USB serial assignments are documented separately. [FORGE radio wiring](RADIO_CONTROL.md#working-serial-contract)

## Install the Arduino code

On a dedicated ESP32, open
[`arm_signal_light.ino`](../src/arduino/arm_signal_light/arm_signal_light.ino)
in Arduino IDE and select the board for your ESP32 module. Keep
`ArmSignalLight.h` in the same sketch folder.

On the radio ESP32, copy `ArmSignalLight.h` next to your existing
`er12_to_pc.ino` and add this beside the globals.

```cpp
#include "ArmSignalLight.h"

ArmSignalLight signalLight(Serial);
```

Call `signalLight.begin();` after the existing `Serial.begin(115200);`.
Call `signalLight.update();` on each pass of `loop()` before any early returns.
The light reads incoming USB bytes. The radio sketch keeps sending its existing
USB CSV and using GPIO27/26 for the CRSF receiver.

This setup leaves IO25, IO32, and IO33 untouched. If the lamp documentation
confirms separate **3.3 V-compatible active-high control inputs**, follow its
power, signal, and reference-ground diagram. Once that wiring is verified,
enable the outputs in the Arduino sketch.

```cpp
ArmSignalLight signalLight(Serial, ArmSignalLight::OutputMode::ActiveHigh3V3);
```

If the color leads switch 12 V lamp current, leave the GPIO pins open until
a compatible driver is available.

## Run from ROS 2

Rebuild the ROS workspace with the normal colcon command. On an existing
[Pocket launch](POCKET_ARM_CONTROL.md), append `arm_signal_light:=true`.
Pocket publishes its arm state and sends the light frames through its existing
ESP32 serial owner. Use the normal hardware flags for a physical run. A
simulation launch displays simulated arm state when the light is enabled.

When using the ROS MIT `arm_driver`, standalone keyboard or weld panel, start
the USB light bridge in the same sourced ROS environment and `ROS_DOMAIN_ID`.
Use this bridge only when the ESP32 USB port is free, such as with the standalone
light sketch. Do not start it beside Pocket's existing serial owner.

```bash
ros2 run teleop arm_signal_light --ros-args -p serial_port:=/dev/serial/by-path/YOUR_ESP32
```

The bridge subscribes to `/arm/signal_light` (`std_msgs/msg/String` with data
`R`, `Y`, or `G`) and the live `/safety/estop` and `/safety/reconnect` events.
E-stop immediately sends red and overrides subsequent normal status. Reconnect
clears the bridge's event latch and waits for fresh owner status; it is not
confirmation that motor recovery succeeded. Owner lockout status requests red;
the bridge also sends red after 250 ms without fresh ROS status, including while
a recovery operation is not publishing updates. When output mode is enabled,
the ESP32 selects red after 300 ms without a valid USB frame. At 115200 baud the binary frame is
`A5 <ASCII color> <bitwise complement of color>`. The indicator reports software
state, not independent motor standstill or torque-disable feedback.

With drives disabled and the ROS arm publishers off, test the USB bridge
with a temporary status publisher in a test ROS domain.

```bash
ros2 topic pub -r 20 /arm/signal_light std_msgs/msg/String '{data: Y}'
```

The bridge can be tested with the lamp disconnected. After verifying and
enabling the lamp outputs, expect flashing yellow while the publisher runs
and steady red after it stops. Check green by sending `G`.

Physical wiring and output verification remain under
[SIGNAL-01](ARM_LAYER_TODOS.md#signal-01--arm-signal-light-wiring-and-testing).
