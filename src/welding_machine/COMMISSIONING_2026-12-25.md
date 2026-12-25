# Dec 25 welder commissioning: debugging and panel coefficients

For the complete day through successful ignition and the experimental V7
follow-up, read [HANDOFF_2026-12-25.md](HANDOFF_2026-12-25.md). The sections
below preserve the earlier panel-measurement phase and its then-next tasks.

Later software follow-up: the operator requested a standalone arc program.
See [ARC_TEST.md](ARC_TEST.md) for the implemented controller and field-test
procedure. The measurement history and observations below are retained;
statements about pending software describe the end of the measurement task.
Subsequent operator field trials established an arc with V6 on the same day;
see [the successful baseline](ARC_SUCCESS_2026-12-25.md). The original panel
measurement phase below involved no arc; independent stop qualification
remains separate.

## Outcome and next task

The planned no-arc panel measurements are complete for the operator's current
EVO500HP(R) setup in DC, N08=Cre, N11=OFF, with P02=DF and P46=DF reported on
the panel. N11=OFF means synergic operation: R3 represents signed correction
percent, not a separately commanded voltage in V.

The user explicitly selected **arc testing as the next stage** after saving
this record. No arc was started during these measurements or this documentation
update. The current Ready console still has no E01 command; an arc-capable
owner, signed-percent integration and physical start/stop qualification remain
open work in [TODO.md](TODO.md).

Application conversion for the measured setup is:

```text
R2 = floor(current_A * 119.23655237495701 + 0.5)
R3 = floor((correction_percent + 30) * 1092.25 + 0.5)
```

Accept current requests only in 30..500 A and correction requests only in
-30..+30 percentage points. Reject nonfinite/out-of-range requests; do not
silently clamp. These are measured panel-setpoint approximations, not a
calibration of physical arc current/voltage or a recommended welding recipe.

See [the structured measurement record](measurements/2026-12-25-panel-coefficients.json).

## Environment and dependency repair

- Checkout: `/home/forge2/forge_ws`, branch `nathan`, pulled to
  `df14022d736df0cf93bab78fcbebe9283be92272` before local commissioning edits.
- Operator endpoint: `192.168.9.9:502`, unit 255, command/feedback PDU base 0.
- The first system-Python run failed because the welder dependency was absent.
  A checkout-local `.venv` was created and the declared `.[welder]` extra was
  installed. Subsequent runs used `.venv/bin/python`, not system `python3`.
- The observed module is Anybus CompactCom 40 Ethernet Modbus-TCP, firmware
  1.16.01. Module identity does not establish all welder-side semantics.

## Ready, Err31 and Err28 investigation

1. V10's Dec 25 10:54:56 session sent and echoed E02 as its first Modbus
   request. The following FC04 image was all zero, including A07=0. The
   console treated this as fatal, exited and cleared E02. Repeated restarts
   were therefore a poor way to investigate a welder requiring continuous
   Ready.
2. Read-only diagnosis at 10:56:48 obtained five successful FC04 replies with
   `[0x1F60,0x0900,0,0]`: A07=1 and fault code 31. Reply times were approximately
   0.3..0.7 ms. The module's process timeout read as 1000 ms, idle mode off;
   neither setting was changed. These reads did not establish the cause of
   the earlier zero image or prove that every downstream communication layer
   was healthy.
3. V11 preserves the approximately 100 ms E02 refresh through valid A07=0,
   all-zero feedback and Err28 while transport ACK/echo and timing checks hold.
   These are Ready-only diagnostic states: gas/wire are cancelled and new
   services, setpoints, samples and resets are blocked. Healthy recovery never
   resumes a cancelled action automatically.
4. The operator reported that pressing the panel Clear button resolved the
   current alarm. The previously successful recovery was to keep Ready
   asserted, clear on the panel, and continue Ready through any Err31 until
   the fault code returned to zero. The earlier history included Err28 then
   Err31 before clearing. Continuous Ready alone had also left code 28 latched
   in a recorded session; it is not a proven sole cause or complete cure.
5. The manual identifies Err28 as external communication abnormal and Err31
   as robot host not ready. The roughly one-second E12 reset was validated for
   Err31, not Err28. V11 does not automatically reset Err28 or replay uncertain
   writes. I/O/echo/deadline failures, unexpected output, range/other faults
   and explicit exit retain their existing clear/close paths.
6. Normal observed A06 was 1. `--fault-active-level 0` resolved an auxiliary
   console software block, while preserving raw A06 and fault codes. This is
   an operator-selected commissioning polarity, not vendor-verified arc
   permission. The A06/N06 relationship and A28 interpretation remain open.

The v11 change passed the existing six welder suites plus new regression cases
(126 tests at the time of the code change). That is offline software evidence,
separate from panel recovery, physical output and stop behavior.

## Why the first setpoint tests appeared ineffective

`raw2 100` and `raw3 240` both received ACKs and full register echoes. A
read-only HTTP ADI inspection also contained command words `[2,0,100,240]`.
The A/V panel nevertheless displayed 10 A / 0.0 V. This established arrival
in the module command image, not a physical-unit conversion or panel match.

The operator confirmed P02=DF and P46=DF, so the panel reported robot control
and robot capability. Increasing R2 to 4096 produced 34 A; R3=32768 produced
25.0 V in the then-selected separate mode. Raw words were plainly not literal
amperes or tenths of volts in this setup. The low-value behavior suggested a
display/minimum region, but its complete clamping function was not measured.
It was not necessary to replace selective register writes with an assumed
full-block protocol to obtain panel response.

A separate input issue occurred when two pasted commands became
`raw3 31545raw3 31545`. The parser rejected the whole line with no action sent;
the old voltage remained displayed. A single command followed by Enter
resolved this. A command's text appearing in the terminal is not its ACK.

## Separate-voltage experiment and change of scope

The initial N11=ON experiment collected current points 4096->34 A,
8192->68 A and 16384->137 A at R3=32768. At R2=16384, R3 values 16384,
32768 and 49152 displayed 12.4, 25.0 and 37.4 V. Its affine fit had maximum
training residuals approximately 0.2143 A and 0.0667 V. A separate 100 A /
24.0 V target also matched the panel.

Those were sparse preliminary measurements. The assistant initially described
them too broadly as completed calibration; the operator correctly challenged
that conclusion. Three points are the fitting tool's minimum, not evidence
that the full range, repeatability and all combinations have been qualified.
The resulting full-range separate-voltage test plan was then superseded before
execution by new instructions from the supplier engineer.

The engineer instructed the operator to enable synergic mode, use the panel's
signed +/- percent display below V, and determine a basically linear
coefficient. The operator confirmed N11=OFF and the requested panel settings.
The manual distinguishes the panel's lit synergic button from the network
parameter: **N11 OFF is synergic; N11 ON is separate**. N08 remained Cre.

The previous R3-to-volts fit was retained as historical N11=ON evidence and was
not relabeled or reused as a percent fit. Current response was checked again
in the new context rather than assumed identical without observations.

## Synergic correction: center, signs, independent points and endpoints

| R3 | Observed correction | Observed current | Role |
| ---: | ---: | ---: | --- |
| 32768 | 0% | 100 A | Initial center |
| 49152 | +15% | 100 A | Positive point |
| 16384 | -15% | 100 A | Negative point |
| 43691 | +10% | 100 A | Independent intermediate check |
| 32768 | 0% | 100 A | Return to center |
| 32768 | 0% | 206 A | Second-current center |
| 21845 | -10% | 206 A | Independent negative check |
| 0 | -30% | 206 A | Lower endpoint |
| 65535 | +30% | 206 A | Upper endpoint |
| 32768 | 0% | 206 A | Return after endpoint checks |
| 27306 | -5% | 80 A | Final independent combination |

The center-based initial fit was `percent = (R3-32768)*15/16384`. Directly
inverting that approximation at +30% would request 65536, outside a 16-bit
word. The application mapping therefore uses the observed endpoints:

```text
percent = R3 * 60 / 65535 - 30
R3 = floor((requested_percent + 30) * 65535 / 60 + 0.5)
```

This yields 0, 32768 and 65535 for -30%, 0% and +30%. The old midpoint fit and
endpoint mapping differ by less than 0.001 percentage point at these samples;
the operator-reported display precision cannot distinguish their exact
internal implementations. Do not present that numerical residual as a
measurement of sub-0.001% hardware accuracy. The endpoint observations define
the final normalization; the intermediate observations check it.

## Current range and coefficient selection

With R3 held at 32768 (observed 0%), the following six distinct raw settings
were used for a proportional least-squares fit through the origin. Repeated
raw settings have equal weight to other distinct settings.

| R2 | Observed panel A |
| ---: | ---: |
| 3584 | 30 |
| 11981 | 100 |
| 24576 | 206 |
| 49152 | 412 |
| 59500 | 499 |
| 59578 | 500 |

The fitted coefficient is `0.008386689987943896 A/raw`; its inverse is
`119.23655237495701 raw/A`. Maximum training residual is 0.4809327456 A and
RMS residual is 0.2616428900 A, within the provisional 1 A panel check
criterion. An affine comparison was also retained in the structured report;
the single coefficient was sufficient for this test criterion. No origin or
low-raw clamping behavior was physically measured in the synergic context.

The following target conversions were held out of the current fit:

| Requested A / percent | R2 / R3 | Operator-reported panel |
| --- | --- | --- |
| 300 / 0 | 35771 / 32768 | 300 / 0 |
| 30 / 0 | 3577 / 32768 | 30 / 0 |
| 500 / 0 | 59618 / 32768 | 500 / 0 |
| 80 / 0 | 9539 / 32768 | 80 / 0 |
| 80 / -5 | 9539 / 27306 | 80 / -5 |

The calculated 30 A and 500 A words differ from the manually probed training
endpoints, so they were explicitly tested. The application current request
interval is 30..500 A with checked encoding bounds R2=3577..59618. Do not
confuse these bounds with the training raw interval 3584..59578.

## Evidence provenance and existing software limits

There are 19 separately recorded synergic observations. Main measurements
belong to `welder-ready-session-20261225-110540-691317.jsonl`. The last 80 A / 0%
and 80 A / -5% checks belong to the new
`welder-ready-session-20261225-123236-130874.jsonl` after the earlier session
closed. The original session must not be described as uninterrupted through
the final pair.

Both console starts retained `--n11 on` as their metadata label; the actual
panel OFF setting was operator-confirmed. Because the live v11 process could
not change that metadata, signed-percent readings were kept in a separate
operator-observation file and matched to exact register echoes. Original
console labels were not rewritten and percent values were not fabricated as
native voltage samples. The standalone report has its own phase identity,
`evo500hpr-dc-synergic-setup1`.

Local artifacts under
`/home/forge2/Documents/Codex/2026-12-25/new-chat/outputs/` include:

- `evo500hpr-dc-synergic-observations.jsonl`: 19 chat readings with raw echoes.
- `evo500hpr-dc-synergic-coefficients.json`: detailed results and validation.
- `welder_synergic_preview.py`: offline A/percent-to-raw preview only.
- `welder-synergic-results.md`: Chinese result and usage summary.
- `welder-readonly-20261225-105648.json`: communication diagnosis.
- `welder-setpoint-adi-20261225.json`: read-only module setpoint evidence.

Original console logs remain under `~/.local/state/forge/welder/`. No private
manual originals, full extracted text or page images are added to this public
repository. Manual locators are in [MANUALS.md](MANUALS.md): PDF pp.36, 38,
61-62 and 75-76 support the panel Clear, synergic selection, N08/N11 and fault
interpretations used here; their other-interface curves are not substitutes
for these measured Modbus coefficients.

The current `SetpointCalibration` loader and `amps`/`volts`/`set A V` profile
remain an N11=ON A/V feature. They do not load this N11=OFF report as a live
percent calibration. `raw2`/`raw3` were used throughout this phase. The offline
preview checked six conversion cases and rejected six invalid input cases;
it sends no hardware requests. No runtime source code was changed by this
recording task.

## Next stage: arc test preparation and execution

The next task is an operator-run arc test, not further repetitions of the
completed panel-coefficient sequence. Preparation must make the current
signed-percent context explicit, select the actual test recipe and implement
or select a deliberate start/stop path. The v11 Ready console's E01-disabled
guard is not removed by this record. A tested panel range is not a choice of
appropriate arc current or correction for a particular joint.

The arc-test record should distinguish commanded E01/E02 and ACK/echo from
observed arc establishment, actual output feedback and verified physical
termination. Existing unqualified fault/stop/communication-loss semantics
remain part of the preparation; auxiliary Ready eligibility is not promoted
to an arc interlock. Normal-session Ready is retained as required, while
the fault/emergency shutdown policy needs explicit physical qualification.
MAIN/arm/chassis motion and `gun_stop` integration remain separate work.

Long-term drift, exhaustive raw-value/combination coverage, low-current
clamping, other modes/recipes and actual arc-output accuracy are not claimed
by these finite panel observations. Recording the next stage did not transmit
E01 or start an arc.
