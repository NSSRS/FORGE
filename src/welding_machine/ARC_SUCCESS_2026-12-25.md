# Dec 25 successful operator arc tests: V6

The operator confirmed successful ignition. They reported that the earlier
no-arc condition was caused by the wire not contacting the workpiece; after
establishing contact, ignition worked. This is an operator attribution, not
an isolated causal experiment. The same V6 also has a preceding no-arc trial,
so do not attribute recovery solely to the 15 s timers or full cyclic frame.

The latest successful session is `welder-arc-session-20261225-155202-781707.jsonl`.
Original logs remain under `/home/forge2/.local/state/forge/welder/`. The user
archive includes byte-identical copies of all four adjacent V6 sessions and
an exact standalone code snapshot with SHA-256 manifest. The structured
record is [here](measurements/2026-12-25-arc-success.json).

## Observed results (Asia/Shanghai)

| Session start | Outcome | First A01+A03 after Start ACK | E01 ACK interval | Stop ACK to DONE |
| --- | --- | ---: | ---: | ---: |
| 15:47:54 | No arc; operator stopped | None | 5.494 s | 0.309 s |
| 15:49:53 | Arc observed; operator stopped; inactive feedback | 0.309 s | 2.789 s | 1.959 s |
| 15:51:34 | Arc observed, then arc_feedback_lost | 0.307 s | 0.618 s | 1.828 s |
| 15:52:02 | Arc observed; operator stopped; inactive feedback | 0.513 s | 2.092 s | 1.852 s |

The latest session transitions STARTING -> WELDING -> STOPPING -> DONE.
A01 and A03 were simultaneously high and raw current was nonzero. The
operator stopped manually; `failure` is null and final clear echoed
`[0,0,23847,32768]`. This is evidence of an established arc and observed
normal stopping, not an independently measured physical shutdown latency.
The configured 15 s window was not used in full and is not the actual arc
duration. Raw current peak 16973 and voltage peak 32899 are unscaled words;
do not label them amperes or tenths-of-volts physical measurements.

The 15:51:34 interruption remains a separate failed trial with
`arc_feedback_lost`, despite having established an arc. The operator's
relative phrase about a prior log is not used to assign a unique filename
to the contact issue or overwrite that trial's recorded failure.

## Preserved working configuration

- Version: `2026-12-25-arc-test-v6-cyclic-setpoints-15s`.
- Checkout `/home/forge2/forge_ws`, branch `nathan`, Git HEAD
  `df14022d736df0cf93bab78fcbebe9283be92272` plus the snapshotted local changes.
- Standalone launcher: `scripts/welder_arc_test.py`.
- Endpoint: TCP `192.168.9.9:502`, unit 255, control/feedback base 0.
- DC, N08=Cre, N11=OFF; N10=OFF and 2-step control are operator-confirmed.
- Requested current 200 A; synergic voltage correction 0%.
- Initial and cyclic active FC16 image `[3,0,23847,32768]`, nominal 100 ms.
  All 21 active writes in the latest successful session used this image.
- Start/arc/stop-feedback deadlines: 15/15/15 s. Stop sends E01=0 immediately,
  retains Ready; Quit subsequently clears Ready. E09/E10/E12 stay off while
  the arc command is active. Err28/31 recovery remains bounded and disarmed.
- 8 mm steel, 1.2 mm wire (grade not recorded), CO2.
- P64 last read 0.2 s; current advance-wire C01 read 1.0 cm. Same-page C03
  remains unrecorded. The program neither reads nor writes these menu values.
- Python 3.12.3, PyModbus 3.16.3, pyserial 3.5 in the checkout virtualenv.

The runtime code and arc tests match the V6 files previously verified with
206 offline tests (80 arc tests). This archival update changes documentation
and measurement records only; it does not alter control logic, operate the
welder or restart an owner.

## Remaining scope

First ignition is demonstrated; do not list it or independent inch-wire
motion as never achieved. Repeatability/stability, the separate arc-loss
trial, physical A/V feedback scaling, independent stopping qualification
and MAIN integration remain separate work. Preserve the successful baseline
before changing welding behavior.
