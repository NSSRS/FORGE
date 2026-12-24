# Keyboard remote control

Use this workspace for manual chassis driving and individual arm joints. The
Main Program remains the coordinated weld application. Keyboard mode uses the
existing chassis terminal and arm desktop window; no Pocket radio is required.

## Launch

Run as the normal desktop user, without putting sudo before the launcher:

```bash
cd /home/forge2/forge2_ws
bash scripts/remote_control.sh --simulate --domain 95
```

This opens simulated owners on ROS domain 95, a five-pane Terminator window,
the arm joint window and the read-only wheel viewer. The test domain must have
no physical drivers. Simulation does not verify physical movement.

For hardware, mechanically support the arm before disabling and closing the
Main Program or another arm owner. Close any previous remote preview, chassis
driver, keyboard, relay and viewer. Then run:

```bash
cd /home/forge2/forge2_ws
bash scripts/remote_control.sh --supported
```

The launcher requests sudo once. The chassis driver, keyboard, relay and arm
owner share the same account and ROS domain 44, including E-stop/reconnect.
ROS is sourced after elevation, and the arm window uses the workspace Python.
The launcher refuses a conflicting Main Program or manual owner. It does not
close or stop an existing session. Use `--supported --dry-run` to inspect commands.

The chassis uses all four motors on slots 0/1/3/4, signs +,+,-,- and unchanged
5 RPM / 2 A limits. The arm uses the documented manual profile
`arm_rig_gun_a2_a6_load.json`, supported manual travel, all-joint holding and
10 deg/s smoothed jog. This profile has the same deployed feedback ranges as
MC02 1629f1d3; its original manual torque trips are retained. Startup is
disarmed. No new flash, calibration or physical qualification is implied.

## Keyboard controls

Focus **2. W/S/A/D keyboard** for the chassis. Wait for the driver to report
Ready with all four IDs. Hold W/S for forward/reverse and A/D for left/right
pivot. A second matching terminal key event begins motion; repeat events renew
the 0.15 s lease. Space requests zero speed. Q/Escape exits the chassis input.
The terminal has no key-release event; release stops after lease expiry.

Focus the **arm joint window** for the arm. Press H to activate all-joint hold,
1–6 to select a joint, E to arm the selection, then hold an arrow to jog.
Right/Up is raw positive rotation; Left/Down is raw negative. Release, Space
or focus loss stops jogging and retains the configured hold. D disables arm
torque. A fresh E is required after a pause or focus loss. The separate windows
deliberately retain their own D meanings; W/S/A/D does not drive from the arm
window, and arrows do not jog from the chassis terminal.

X in either input requests the shared latched E-stop; R requests reconnect.
Recovery stays disarmed and does not replay old commands. Inspect the reported
cause before reconnecting, then use fresh H/E/arrow or chassis key input.
Mechanical support must carry the arm when E-stop, disable, fault or close
removes holding torque.

Keep the launching terminal open. Closing the full Terminator workspace ends
its remaining owners. Closing only the arm window disables/closes that arm
owner; closing only the wheel viewer does not stop the chassis. Stop motion
before ending the session. The wheel viewer shows chassis feedback only; the
arm window shows the live arm joints.

See [arm keyboard behavior](ARM_POSITION_JOG.md),
[chassis operation](ROS2_MOTOR_CONTROL_STATUS.md), and
[software E-stop limits](EMERGENCY_STOP.md).
