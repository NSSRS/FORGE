# FORGE Main Program

For wall crawl/arm commissioning and WASD override, see [MAIN 3.0](MAIN_3.md).

For the experimental welding controller interface, see [MAIN 2.0](MAIN_2.md).
It is a separate simulation-only entry point; this guide retains the existing
physical motion launch and ownership procedures.

The combined arm/chassis application is called **Main Program** from December
24, 2026. Its window title is **FORGE Main Program**. It includes the existing
weld planning, arm recovery, chassis feed, tool selection, preview and software
stop/reconnect controls. Welding remains the name of the motion operation.

Use `scripts/main_program.sh` (sources ROS), `scripts/main_program.py`, or
`ros2 run controls main_program`. The implementation is
`src/controls/controls/hardware/main_app.py`. The former `control_weld` launchers,
ROS entry point and `weld_app` module remain compatibility aliases.

## Main 1.0 quick start

The combined Main Program is also referred to as **Main 1.0**. Its quick launcher
is `scripts/main_1.sh`; it selects both subsystems and the welding profile.
At the operator's request, this launcher now defaults to **hardware execution**
with `--execute --supported --mapping-confirmed`. When not already root, it
uses sudo with `DISPLAY,XAUTHORITY,ROS_DOMAIN_ID` preserved; enter the normal
sudo password if prompted. Both output selections still start off.

Physical mounted rig, after supporting the arm and closing the previous owner:

```bash
cd /home/forge2/forge2_ws && bash scripts/main_1.sh
```

Simulation, without motor connections or sudo:

```bash
cd /home/forge2/forge2_ws && bash scripts/main_1.sh --simulate
```

`--audit`, `--plan-only`, `--help` and `--check-environment` also bypass
automatic hardware flags and sudo. The generic `main_program.sh` and MAIN 2.0
retain their previous startup policies. The Main 1.0 preset assumes the mounted
rig is supported and its wheel mapping is confirmed, as requested by the operator.

On the operator's December 24 request, **Main 1.0 with `--profile weld` now
defaults to a 30 deg/s preparation request**, up from 5 deg/s. This applies to
recovery and approach, with a 10-second preparation goal. The goal is advisory,
not a timeout or a promise of completion in ten seconds. Acceleration remains
at most 30 deg/s², with the existing torque, tracking, feedback and mechanical
guards. Model limits and tracking can reduce the actual speed. The special
resting-stop retreat retains its independent 1 deg/s limit.

The existing standby/recovery targets and route policy are retained; faster
preparation does not enable optimized staging automatically. Welding-profile
weave/feed settings remain separate. Main 2.0 and the debug profile keep their
5 deg/s defaults. Explicit `--max-speed-deg-s` and `--prep-seconds` values take
precedence. Both output checkboxes still start off.

The launch/configuration, preparation/constraint and Main 2.0 regression checks
passed (62 tests). All 14 launcher tests subsequently passed for the new hardware
defaults, offline overrides, sudo environment preservation/failure, root startup
and custom speed arguments. Tests use fake sudo/Python and open no hardware.
No physical faster-recovery trial was performed by the agent.

## Start with both subsystems available

Simulation, with no hardware connection:

```bash
cd /home/forge2/forge2_ws
bash scripts/main_program.sh --simulate --arm --chassis --profile weld
```

For the mounted rig, support the arm before disabling and closing any current
owner. Close standalone chassis drivers/viewers as well. Then launch one Main
Program instance:

```bash
cd /home/forge2/forge2_ws
sudo --preserve-env=DISPLAY,XAUTHORITY,ROS_DOMAIN_ID bash scripts/main_program.sh \
  --execute --supported --arm --chassis --mapping-confirmed --profile weld
```

The defaults select the 1.75 kg APG35F air tool, Dec 18 mounted calibration and
its derived air standby, `arm_rig_weld_125_percent.json`, and the commissioned
four-wheel split-bus profile. The wheel profile retains slots 0/1/3/4, forward
signs +,+,-,- and the 5 RPM / 2 A limits. The already deployed MC02
`1629f1d3` supports the arm profile; this launch requires no further flash.
`sudo` supplies the EtherCAT raw-socket permission; the shell launcher sources
ROS after elevation. `--check-environment` checks imports without opening owners.

Append `--a2-rest-recovery` only when the supported arm is still resting at the
recorded A2 clockwise stop and the bounded inward retreat is needed. See
[the resting-stop procedure](ARM_RIG_TEST.md#supported-a2-resting-stop-recovery).

Both **Arm output** and **Chassis feed** begin unchecked. Select the desired
outputs, **Calculate path**, inspect the preview, then **Start recovery**.
The wheels stay inactive through recovery and Ready. **Start welding** begins
the selected feed at the accepted plan's rate. Motion repeats until
**Pause / Hold**; pause requests zero wheel speed and retains the arm-hold
behavior. **Disable arm torque** and closing remove arm torque, so mechanical
support must carry the load.

## Why chassis feed can be unavailable

`--arm` and `--chassis` choose the subsystem owners available in that session;
the checkboxes choose which available outputs participate. A session started
with `--arm` alone has no chassis connection, so its feed checkbox is disabled.
The Main Program displays this reason and identifies the combined launch above.
It cannot add a hardware owner to an already running arm-only session.

Fault, reset and E-stop states also disable selection. Their displayed cause
must be resolved through the existing reconnect procedure, which stays
disarmed. Do not bypass these states by forcing a checkbox enabled.

The December 24 missing-checkbox report came from the arm-only test launcher.
The combined launch above fixes that configuration error. Offline Qt checks
cover selectable combined output, arm-only explanations, disarmed startup and
retained stop behavior; a physical combined run remains operator verification.

See [weld planning and execution](WELD_MOTION.md), [gun selection](WELDING_GUN_SELECTION.md),
and [the current handoff](ARM_SESSION_HANDOFF.md) for the detailed behavior.
