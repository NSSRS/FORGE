# Software E-stop and explicit motor reconnect

The [primary Main 3](MAIN_PROGRAM.md) simulated welder clears E01/E02 and all
service flags on X, with disarmed explicit recovery. This is a simulated gun
hook only; the physical hook described below remains unconfigured. The
operator's robot power cut includes the NUC: software cannot send a final
Modbus clear after that cut, and its effect on the welder supply is unknown.

**X** or **E-STOP** latches motion off in the keyboard, Pocket dashboard and weld
panel. It requests Damiao arm disable and ENCOS output shutdown through their
existing owners, cancels welding motion, and requests red indication. The gun
stop hook runs only when configured; it is currently `None`. Physical arc-off,
ENCOS torque removal and lamp output are not established by these requests.

**R** or **Reconnect / Reset** requests explicit recovery. Success leaves arm
motion disarmed and the chassis owner query-only; it does not restore old
commands or resume welding. Release motion keys and center both sticks first.
Use the normal selection/arming procedure afterward. The main program also requires
new output selections, a new plan and explicit starts.

| Input | E-stop | Reconnect |
| --- | --- | --- |
| Keyboard / Pocket dashboard | X or E-STOP button | R or Reconnect button |
| Main Program | X or E-STOP button | R or Reconnect / Reset button |
| RadioMaster Pocket switches | SA proposed; unconfigured and inactive | SD proposed; unconfigured and inactive |

Space retains each application's ordinary stop or Pause / Hold behavior. In arm
holding modes it can retain torque. It does not substitute for X. See the
[manual arm controls](ARM_POSITION_JOG.md#run),
[Pocket dashboard](POCKET_ARM_CONTROL.md#pocket-desktop-dashboard) and
[weld-panel controls](WELD_MOTION.md#emergency-stop-and-reconnect).

## Pocket switch setup is pending

The manufacturer's [Pocket manual](https://cdn.shopify.com/s/files/1/0701/8066/7584/files/Pocket_A1.8.pdf?v=1770617495),
linked from its [product page](https://radiomasterrc.com/products/pocket-radio-controller-m2),
identifies SA and SD as self-locking switches and SE as momentary. Existing
FORGE measurements cover SB on CH6, SC on CH7 and SE on CH8. There is no saved
measurement establishing SA or SD's channel or polarity.

Accordingly, the mapping's `safety.estop` and `safety.reconnect` fields start
as `null`. By operator request, blank safety mappings leave the existing Pocket
controls available and the SA/SD handlers inactive, with an explicit startup
notice. Keyboard/dashboard X/R remain available. Do not describe SA/SD as
working until their EdgeTX mixes and received raw positions have been verified.

Use the calibration tool's `--safety-only` workflow to record SA in released
and stop positions, then SD in released and reconnect positions. It preserves
the existing measured sticks and SB/SC/SE mapping. Read-only calibration opens
the radio serial stream, not motors. Stop the existing radio reader first.

Configure direct mixes with no conditional switch, delay or slow transition.
The [EdgeTX mixes reference](https://manual.edgetx.org/bw-radios/model-select/inputs-mixes-and-outputs/mixes)
explains source and channel assignment. Verify the radio's channel monitor and
the PC readings rather than assuming physical switches are already transmitted.

Channel availability depends on the actual ExpressLRS mode. In Hybrid/Wide,
CH5 is a two-position channel sent every packet; CH6-12 use round-robin updates.
ExpressLRS 4 Full Res 8ch carries CH1-8, so a proposed SD assignment on CH9 will
not work in that mode. Use a supported configuration and record its measured
values. See [ExpressLRS switch configurations](https://www.expresslrs.org/software/switch-config/).
The current USB CSV does not prove RF health when a receiver continually sends
held values after transmitter loss; the existing [radio limitations](RADIO_CONTROL.md)
still apply.

## Cross-process delivery and motor ownership

Standalone keyboard and weld owners use `motors.safety.SafetyLink`. Hardware
startup requires the ROS safety link before opening motor owners. Source
`scripts/ros2_env.sh` and use the same `ROS_DOMAIN_ID` and user account for
participants and the light bridge. Simulation can use local X/R without ROS,
but then cross-process delivery is absent.

`/safety/estop` and `/safety/reconnect` carry `std_msgs/msg/Empty` with reliable,
volatile delivery. Requests affect currently running subscribers; reconnect
requests are not retained for later owners. Each owner retains its own stop
latch. A functioning local ROS participant does not establish that every peer
has received a request; discovery and delivery are asynchronous. Release motion
inputs before requesting recovery. New stops take priority over pending recovery,
and failures leave the affected owner stopped. Reconnect is not permission to move.

`SafetyEventOrder` compares DDS source timestamps so reconnect requests at or
before the latest stop cannot clear it. Duplicate, malformed or missing-timestamp
remote reconnect requests are rejected; stops still latch. This ordering assumes
the participants share the same host clock. It does not establish ordering across
independently synchronized computers or acknowledge that every owner stopped.

The bridge uses a private ROS context and one executor thread. Its callbacks
only signal thread-safe events for the existing owner thread. They never open
a second MC02/ENCOS/radio connection. Receive callbacks do not republish events.
Stop callbacks are idempotent because an owner may receive its own DDS stop
publication after the immediate local stop. Reconnect uses only the ROS receive
path when connected, so its local handler runs once when its own request arrives.
There is no time/count-based suppression that could drop another owner's stop.

`/arm/signal_light` carries `R`, `Y` or `G`. Red is requested while E-stop or
recovery lockout is active. The ESP32 is still accessed by its existing serial
owner or the separate light bridge when that serial port is free.

## Hardware boundaries

The welding-gun stop hook is intentionally unconfigured. The Dec 24 outgoing
Megmeet map has a standalone [Modbus tester](../src/welding_machine/COMMANDS.md),
but the installed interface, scaling, feedback and physical stop behavior are
not yet verified. The application can cancel its weld
trajectory, but cannot claim to turn off the physical arc/gas/wire feeder until
that hook has a verified implementation. An unconfigured gun hook must remain
visible as such; no guessed register, pin or process name is used.

ENCOS `MotorBus.emergency_stop()` inhibits commands and closes the existing
bridge owner. Native close requests zero speed for 0.5 s and clears outputs;
`reconnect()` reopens query-only without replaying commands. The available
protocol does not verify torque-disable or a brake. Ordinary `stop()` only
requests zero speed, and output shutdown is not proof of torque removal.
Damiao's existing owner supplies the arm-disable and explicit recovery path.
Physical disable and stop-time qualification remain separate from offline tests.

The [signal-light wiring](ARM_SIGNAL_LIGHT.md) now specifies the seller-identified
CL50S leads and the selected 3.3 V Haikui MOS interface; output-topology,
assembly and physical output checks remain
pending, and Arduino output mode is disabled by default. Software red
requests do not establish that a physical red lamp is connected or energized.
This host/ROS/radio path is a software stop feature; it does not replace an
independent hardware E-stop or demonstrate safety-rated stopping performance.

Current automated coverage and commands are in
[the safety test guide](../tests/README.md#software-e-stop-and-reconnect).
Remaining integration belongs to [SAFETY-01](ARM_LAYER_TODOS.md#safety-01--software-e-stop-integration),
the physical gun interface to [WELDER-01](ARM_LAYER_TODOS.md#welder-01--welding-machine-modbus-api),
and lamp wiring/output verification to [SIGNAL-01](ARM_LAYER_TODOS.md#signal-01--arm-signal-light-wiring-and-testing).
