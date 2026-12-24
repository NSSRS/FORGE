# FORGE arm signal light

The MC02 connects to the NUC over its existing USB connection. Its active arm
owner publishes status on `/arm/signal_light`. The NUC sends the
light state over the ESP32's USB connection, which also powers the board.
The supplied CL50S seller diagram identifies the five lamp leads. The
four-channel MOS interface below is prepared for the reported 24 V
unit; output-terminal confirmation and physical wiring/output checks remain
pending. The Arduino code reserves the three light GPIOs by default until the
interface is installed and checked.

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

The selected lamp is **`CL50S-WT-折叠底座-可调音量-LW`** (folding base,
adjustable volume), [Taobao item 580310040178](https://item.taobao.com/item.htm?id=580310040178).
The operator supplied a screenshot of this listing's LWEI CL50S wiring diagram
on Dec 4, 2026. The following is a transcription of that seller diagram:

| Seller lead number | Wire | Function |
| --- | --- | --- |
| 1 | Red | Red light |
| 2 | Yellow | Yellow light |
| 3 | Green | Green light |
| 4 | White | Buzzer, independently controlled |
| 5 | Black | Common terminal |

The seller specifies polarity-independent NPN/PNP switching, with independent
color and buzzer inputs. It also says the lamp is **factory-set for DC12V or
DC24V**: these are separate voltage versions, not a universal 12–24 V input.
The operator confirmed on **2026-12-07 that this unit is 24 V DC**; use a 24 V DC
supply for the lamp. The table lists 35 mA / 70 mA without defining
per-channel versus total current; do not treat it as a measured current budget.
The earlier 12 V supply reference is superseded by this diagram and the
operator's selected voltage.

### Selected MOS module

Use the **海葵星 four-channel MOS module, `3.3V信号` option**:
[Taobao item 724932566921, SKU 6085986397086](https://item.taobao.com/item.htm?id=724932566921&skuId=6085986397086).
Its listing title is `4路mos管模块单片机PLC场效应管光耦隔离 PWM工控板四路mos驱动板`.
The listing was inspected in the signed-in browser on **2026-12-07**. Seller
specifications are **DC 5–36 V load supply**, 3.3 V control for this SKU,
2–3 mA input current per channel, selectable H/L triggering and PWM up to
10 kHz. The 3.3 V version has **no input indicator LEDs**. These are seller
specifications, not measured results. This is a separate wired board,
**66 × 50.5 mm**, not a socketed ESP32 extension.

Set all four channel jumpers to **H** (center pin connected to H), with both
supplies off. The prepared firmware uses HIGH = on and LOW = off. It needs
only on/off switching and a 1 Hz yellow blink; it does not PWM the lamp.

**Confirm the output topology before connecting the lamp.** The product photo
labels output pairs `-OUT1+` through `-OUT4+`, while the seller's generic output
description is ambiguous. The circuit below requires a common-positive,
low-side board. With the board completely disconnected, check that `VIN` and
each `OUT+` have near-zero resistance, like the meter leads shorted together.
Each `OUT−` must be a separate switched output, not a permanent short to load
`GND`. A diode-mode reading alone does not prove a copper connection. If the
terminal layout or these checks differ, obtain the board schematic before
using this wiring. This check establishes the required wiring topology; it
does not qualify the board's ratings or isolation.

### Connections after output-topology confirmation

Make connections with USB and 24 V power disconnected. `VCC` belongs to the
3.3 V control connector; `VIN` belongs to the separate 24 V load connector.

| From | To |
| --- | --- |
| ESP32 `3V3` | MOS control-side `VCC` |
| ESP32 `GND` | MOS control-side `GND`, beside `IN1`–`IN4` |
| ESP32 `D25` (GPIO25) | MOS `IN1` — red |
| ESP32 `D32` (GPIO32) | MOS `IN2` — yellow |
| ESP32 `D33` (GPIO33) | MOS `IN3` — green |
| MOS `IN4` | Control-side `GND` — unused channel held off with H jumper |
| 24 V supply positive | MOS load-side `VIN` and lamp **black** common wire |
| 24 V supply negative / 0 V | MOS load-side `GND`, beside `VIN` |
| Lamp red wire | Channel 1 **`OUT−`** |
| Lamp yellow wire | Channel 2 **`OUT−`** |
| Lamp green wire | Channel 3 **`OUT−`** |
| Lamp white wire | Disconnected; insulate separately — buzzer unused |
| Channel 1–4 `OUT+`, channel 4 `OUT−` | No external connection needed for this lamp wiring |

Add **10 kΩ from each IN1/IN2/IN3 to control-side GND** so H-trigger inputs
remain low while ESP32 pins are inputs during reset. Power the ESP32 from the
NUC USB data cable. **Never connect 24 V to ESP32 VIN, 3V3 or GPIOs, or to MOS
control VCC.** Connect the two GND terminals to their respective supplies as
listed; an external bridge between the control and load grounds is not part of
this optocoupled arrangement. Actual isolation has not been measured.
Use a current-limited or appropriately fused 24 V lamp supply.

![Prepared CL50S wiring through the selected MOS module](diagrams/arm-signal-light-wiring.svg)

The SVG is a FORGE wiring proposal, conditional on the topology check above.
It is not the original vendor schematic or evidence of completed wiring.
GPIO HIGH turns a channel on with its jumper at H. The firmware and host
protocol control only red/yellow/green. The fourth MOS channel is available
physically, but buzzer control has no assigned GPIO or firmware/host command.

### ESP32 header pins

The operator's product screenshot identifies a **HUABLOCK ESP32-WROOM-32E,
USB-C, 30-pin board (15 pins per side)**, selected option
`TYPEC+32E模块开发板+已焊排针` from
[Taobao item 649001401041](https://item.taobao.com/item.htm?id=649001401041).
Use its printed labels below. The seller's DevKitC name does not establish the
38-pin Espressif DevKitC V4 header positions, and row spacing is unmeasured.

| ESP32 header label | Assignment |
| --- | --- |
| `D25` (GPIO25) | Red MOS input IN1 |
| `D32` (GPIO32) | Yellow MOS input IN2 |
| `D33` (GPIO33) | Green MOS input IN3 |
| `3V3`, `GND` | MOS control-side supply; existing ER12 ground remains on GND |
| `D27` (GPIO27) | Existing ER12 CRSF TX wire: receiver input on the ESP32 |
| `D26` (GPIO26) | Configured as radio TX; keep unwired |
| USB-C | NUC USB for board power, radio data and light commands |

The header pads marked `TX0` (GPIO1) and `RX0` (GPIO3) are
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

The default constructor leaves GPIO25, GPIO32 and GPIO33 untouched. Once the
MOS wiring above is checked and its jumpers are at H, enable its active-high
**3.3 V inputs** with this constructor in the combined radio sketch:

```cpp
ArmSignalLight signalLight(Serial, ArmSignalLight::OutputMode::ActiveHigh3V3);
```

For the dedicated checked-in sketch, change its `outputMode` constant from
`Reserved` to `ActiveHigh3V3` instead, then upload. It preloads all three GPIO
outputs LOW before enabling them and selects red at startup. Pins are inputs
during reset, so firmware alone cannot guarantee a lit red lamp while booting.

`ActiveHigh3V3` describes the GPIO side of the driver; it does not change the
lamp voltage or make a 24 V lamp directly compatible with ESP32 GPIOs. Keep
the default `Reserved` mode until the interface is ready. The agent has not
uploaded a sketch or changed hardware.

## Quick USB test without ROS

Use the existing sketch above on a **dedicated light ESP32**, or add its header
and update call to the radio sketch. Do not replace the radio sketch with the
standalone sketch if the board still needs to deliver radio data. The checked-in
sketch defaults to `Reserved`: it parses frames but does **not** drive the pins.
After confirming the interface, select `ActiveHigh3V3` as shown above and upload
the sketch yourself. Opening USB can reset some boards; this test sends red
for two seconds before the color sequence.

Run on an idle bench with the drives disabled. The ESP32 port must be free of
Pocket, the ROS light bridge and Arduino Serial Monitor. Do not interrupt a
powered motor session to free its radio port. This program uses one explicit
ESP32 port and does not connect to MC02, EtherCAT or ROS.

From the repository root:

```bash
# Inspect the sequence without opening any device.
python3 scripts/test_arm_signal_light.py --dry-run

# Identify the ESP32; do not substitute the MC02 or IMU port.
ls -l /dev/serial/by-id/

# Replace YOUR_ESP32 with the actual device name. Requires pyserial.
python3 scripts/test_arm_signal_light.py --port /dev/serial/by-id/YOUR_ESP32

# Optional: hold just one test color for five seconds, then request red.
python3 scripts/test_arm_signal_light.py --port /dev/serial/by-id/YOUR_ESP32 --color Y --seconds 5
```

Use `.venv/bin/python` if pyserial is installed only in the workspace environment;
on the deployment Ubuntu host it is also available as `python3-serial`.
The [thin launcher](../scripts/test_arm_signal_light.py) runs
[`teleop.arm_signal_light_test`](../src/teleop/teleop/arm_signal_light_test.py).
It sends at 20 Hz: red for 3 s, green for 3 s, yellow for 3 s, then green for
1 s followed by **1 s without frames**. Expect yellow to blink at 1 Hz and the
last green to become steady red after 300 ms of silence. Keep USB power
connected during the silence check; unplugging USB also removes board power.
Normal exit and Ctrl+C request red before closing the port. A disconnected or
unpowered ESP32 cannot guarantee a visible red lamp.

This is a transmission/visual check: the protocol has no acknowledgement or
lamp feedback. It does not test ROS E-stop precedence, reconnect behavior or
motor stopping; those remain in the separate integrated procedure and TODOs.

Offline verification on 2026-12-07 passed five USB CLI tests, one host-compiled
Arduino sketch/header harness and two ROS policy/virtual-serial tests. The
harness covers boot, color switching, blink timing, frame validation and timeout,
including clock rollover. The ESP32 toolchain was unavailable; an ESP32 build,
upload and physical lamp check remain operator work. See [test commands](../tests/README.md).

## Run from ROS 2

Rebuild the ROS workspace with the normal colcon command. On an existing
[Pocket launch](POCKET_ARM_CONTROL.md), append `arm_signal_light:=true`.
Pocket publishes its arm state and sends the light frames through its existing
ESP32 serial owner. Use the normal hardware flags for a physical run. A
simulation launch displays simulated arm state when the light is enabled.

When using the ROS MIT `arm_driver`, standalone keyboard or main program, start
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
