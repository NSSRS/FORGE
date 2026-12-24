# MAIN 2.0 — experimental welding controller

MAIN 2.0 adds a welding sequencer to the existing Main Program's checked arm
and chassis motion. This first version is **simulation-only**: it opens no
physical welder, arm or chassis transport. The launcher rejects `--execute`.
The existing `main_program.sh` remains the commissioned motion entry point.

## Launch

```bash
cd /home/forge2/forge2_ws
bash scripts/main_2.sh
```

No sudo is needed. The thin Python entry is `.venv/bin/python scripts/main_2.py`;
the ROS executable is `main_2` after rebuilding controls. Both MAIN 2.0 launchers
use ROS domain **96**, separate from the existing physical session. Do not put
physical control participants on domain 96 while experimenting with this UI.
`--no-preview` omits the 3D renderer. `--chassis` alone provides a quick
chassis-only simulated sequence. Normal arm/chassis simulation starts with
both output selections off, using the current APG35F model and existing limits.

## Recovering a startup log-permission failure

MAIN 2.0 now stores both tools' sessions under
`~/.local/state/forge/main2/<tool>/sessions/<unique-session>/` by default,
or under an absolute `XDG_STATE_HOME` when configured. Each session has a
`session.jsonl` journal and `session.json` final report. An explicit `--output`
still selects the initial location. Main 1.0's existing log paths are unchanged.

The December 24 screenshot showed `Permission denied` under the shared
`build/weld/apg35f_air/sessions` tree. That directory was owned by root after
sudo use; normal-user MAIN 2.0 could not create a session there. Previously the
worker exited before creating the controller, leaving Reset unavailable.

Startup storage failures now show **Session storage unavailable** and keep the
worker/interface alive, with no arm/chassis owner created yet:

1. Press **R / Recover session** to retry with a fresh session in your user log
   folder. This works even when no motion controller could be initialized.
2. If the user folder is also unavailable, use **Choose log folder** to select
   another writable location. A separate `main2/<tool>/sessions/...` tree is
   created below it. Repeated failures remain blocked and can be retried.
3. Successful recovery leaves Arm output, Chassis feed and welder arming off,
   with no plan. Begin the normal workflow explicitly; old commands are discarded.

Permission denial, read-only/full storage and protected existing evidence are
covered. No directory ownership or permissions are changed, and no existing
report or journal is overwritten. A new E-stop interrupts an in-flight retry;
wait for that attempt to finish before requesting another reset. Closing while
waiting for recovery remains responsive.

The first error remains under Diagnostics/evidence. Recovered journals and
reports include the failed paths, errors and successful recovery location.
The final report is saved at the recovered location. This is startup storage
recovery, separate from the existing motor fault/E-stop recovery procedure.

A window already running the old code needs one close/reopen with
`bash scripts/main_2.sh` (without sudo) to load this update.

## Operator workflow

1. Open the **Welding / MAIN 2.0** tab and **Connect / Reset simulator**.
2. Choose the work mode and raw register values, or JOB 0–30, then **Apply recipe**.
   Values are unsigned register words; no amp/volt conversion is assumed.
3. Select Arm output and/or Chassis feed, **Calculate path**, then **Start recovery**.
   The existing controller validates and reaches the checked weld start.
4. At motion **Ready**, explicitly press **Arm welding / E02**. The simulator must
   acknowledge E02 before **Start welding** becomes available.
5. **Start welding** requests E01 with E02. Motion waits for command acknowledgement
   and synthetic arc feedback. The measured motion start is rechecked before moving.
6. **Space**, Escape, Pause/Hold or focus loss clears E01/E02 and disarms welding.
   Chassis feed stops; an existing arm hold is retained by the original controller.
   Paused travel requires recalculation. A preserved Ready hold still requires
   an explicit welding re-arm and Start.
7. **X / E-STOP** latches the software stop, clears all welder action/ready flags,
   and requests the existing arm-disable/chassis shutdown path. **R** explicitly
   resets the motion owners and simulator; success stays disarmed with no plan.

There is no automatic weld restart on reconnect, focus return or fault removal.
Normal welding repeats until Pause/Hold, as in the existing Main Program.

## Command map and feedback

| Outgoing register | MAIN 2.0 behavior |
| --- | --- |
| R0 / E01 | Start welding; enabled only after explicit arm/start |
| R0 / E02 | Robot ready; explicit arm at checked motion Ready, retained while welding |
| R0 / E03–E05 | Mode: 0 DC synergic, 1 pulse synergic, 2 JOB, 3 intermittent |
| R0 / E09–E13 | Gas test, wire forward, wire reverse, reset pulse, touch-sense enable |
| R1 | Zero in normal modes; JOB 0–30 in low byte in JOB mode |
| R2 / R3 | Raw primary/secondary words; not written in JOB mode |

Normal mode displays four 16-bit words (64 bits). JOB writes the two defined
words only. The simulator uses its own address 0 and E01=bit0; these are not
confirmation of the installed interface's addresses or bit numbering.

The screen separately shows **desired command**, **last acknowledged words**,
and **simulated ready/fault/arc feedback**, including stale/unavailable feedback.
A Modbus write acknowledgement is not proof of physical arc state. Physical
feedback registers and the physical E-stop input remain unconfigured.

Gas, wire forward/reverse and touch-sense controls are mutually exclusive,
hold-to-run, disarmed service commands with a two-second maximum per press.
E12 is a maximum 0.25-second reset pulse. Release and focus loss clear them;
a queued press cannot survive a newer release. They are simulated outputs,
not completed touch-search or welding-process procedures.

## Failure handling and evidence

- Inject communication loss, welder fault or missing arc feedback from the tab.
  Clear the injected cause, then explicitly reconnect/reset. No automatic recovery.
- Arc confirmation has a two-second simulation deadline. Loss of arc or welder
  readiness pauses motion and clears the outgoing welding flags.
- The motion-owner lease and feedback freshness limit are 150 ms. Telemetry
  display cannot renew the lease. These are software thresholds, not measured
  physical stopping times.
- One worker owns the simulated transport. Commands and acknowledgements have
  generations; a late reply cannot re-arm a stopped session. An uncertain active
  write is never replayed. A distinct all-off image is attempted once; failure
  remains visible as unknown output state. Close attempts a final clear.
- The existing JSONL session journal includes welder events. The final session
  JSON includes the last command, acknowledgement, fault and simulated status.
  Log paths are printed at launch and close; records explicitly identify simulation.

## Physical integration still required

The operator can cut robot power, including the NUC. With NUC power removed,
software cannot send a final Modbus clear. Whether that action also removes
welder energy is unknown. MAIN 2.0's X button is a software stop and does not
establish an independent hardware E-stop or verified physical arc-off.

Live integration needs the actual Megmeet model/interface, transport parameters,
confirmed outgoing PDU base/bit order/scaling, incoming ready/fault/arc map,
and verified stop behavior independent of the NUC. No receive addresses or
hardware-stop wiring have been invented. Use the existing
[standalone Modbus tester](../src/welding_machine/COMMANDS.md) for operator-led
communication commissioning. A real feedback adapter and bounded transport
timeouts must be implemented and tested before live MAIN 2.0 output is enabled.
Gas pre/post-flow, burnback, crater fill and JOB process timing are not inferred
from the supplied outgoing map; the power source's actual process behavior
must be documented before adding host sequencing for them.

## Code and offline checks

- `src/controls/controls/tools/session_paths.py`: unique per-user MAIN 2.0 log locations.
- `src/welding_machine/cell.py`: welding lifecycle, simulator, exclusive transport worker.
- `src/controls/controls/hardware/main2_panel.py`: new tab and cached diagnostics.
- `src/controls/controls/hardware/main_app.py`: optional MAIN 2.0 integration, existing owners.
- `scripts/main_2.sh` / `.py`: simulation launchers; no duplicate motor drivers.

```bash
PYTHONPATH=tests .venv/bin/python -m unittest test_main2 test_main2_panel test_main2_storage -v
```

Tests cover E02/E01 order, delayed arc confirmation, cancellation, owner heartbeat,
uncertain/late acknowledgements, service limits, raw/JOB images, fault latching,
E-stop/reset, arm hold and chassis stop through the actual Qt owner path.
Simulation and fake-motor results are not physical qualification.

Verified December 24: all **165 tests passed** in the combined MAIN 2.0,
existing motion/Qt/safety, native fake-bridge and Modbus TCP/RTU suites. The
actual simulation window opened, displayed the APG35F standby preview and
closed without a motion or welder fault. No physical hardware was opened.

Storage recovery update: all **128 affected regression tests passed**, including
12 new storage/path tests. An actual normal-user offscreen simulation reproduced
EACCES in the root-owned directory, recovered using R to writable user storage,
kept every output disarmed, and saved/closed successfully. No hardware was opened.
