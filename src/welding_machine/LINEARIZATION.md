# Panel-setpoint linearization

## Active Dec 25 result: current and synergic percent

The current measured setup is DC, N08=Cre, N11=OFF, with signed percent on
the right panel display. The planned measurements and independent checks are
complete; arc testing is the next stage. See
[the commissioning handoff](COMMISSIONING_2026-12-25.md) and
[coefficient data](measurements/2026-12-25-panel-coefficients.json).

Measured application conversion is R2=round(A*119.23655237495701), 30..500 A;
R3=round((percent+30)*1092.25), -30..+30%, using positive half-up rounding.
These empirical panel mappings are not an actual arc-output calibration.
The current runtime loader below still supports **N11=ON A/V only**; the
signed-percent report is not a compatible `--calibration` file. The separate
`synergic.py` mapping is now used by the [arc test](ARC_TEST.md), with strict
range/context checks and the measured constants. Do not reuse the earlier voltage
fit as a percent fit or repeat the finished panel sequence without cause.

## Existing separate-mode A/V implementation

The standalone Ready console v10 and later accepts `amps A`, `volts V`, and `set A V`
with an explicitly loaded measured calibration. It keeps E01 unavailable.
This corrects the command-to-panel mapping; it does not tune arc stability or
establish actual welding-output accuracy. No real coefficients ship with the
code. The existing `raw2`, `raw3`, `sample`, `restore`, continuous Ready,
Err31 policy and shutdown behavior remain available.

## Source basis and scope

The four operator-supplied sources are indexed in [MANUALS.md](MANUALS.md).
The Modbus spreadsheet's outgoing sheet F19/F20 and the DOCX's outgoing table
identify R2 as current for N08=Cre and R3 as separate voltage for N11=ON.
They specify 16-bit input words and physical ranges, but do not provide an
unambiguous raw-to-panel equation. This implementation uses 30-500 A and
12-45 V as outer bounds, further restricted to the measured interval.
The brochure's page 4 independently lists those physical setpoint ranges.

Nova/Evo V1.0 printed pages 51-52 (PDF 61-62) explain N08/N11. Printed
pages 60-63 (PDF 70-73) show analog/FANUC and DeviceNet curves, not a confirmed
transfer function for this installed Modbus module. Their 0-10 V endpoints
are not substituted for register calibration. Incoming actual-output voltage
and current are separate values; idle zeros are not panel setpoint samples.

## Collect panel samples without arc

Use the existing operator-run [Ready console procedure](COMMANDS.md#standalone-continuous-ready-setpoint-commissioning-v9).
Add `--setup-id` with a meaningful identifier for the machine/interface,
wire material/diameter, gas and recipe. Keep that setup and selected mode
unchanged for a calibration. N08/N11 flags describe settings checked on the
panel; they do not change or read those settings. No automatic sweep is added.

1. With N08=Cre and N11=ON, vary R2 manually while holding R3 fixed. At each
   point wait for `setpoint_verified` and stable panel A/V readings, then
   record `sample <actual amps> <actual volts>`. Collect at least three
   distinct R2 settings over the intended operating interval.
2. Vary R3 with R2 held fixed and collect at least three distinct R3 settings.
   Record both panel numbers at every point. The common intersection can
   serve both sweeps. Repeat points if needed to assess repeatability.
3. Keep both sweeps in one session log. Choose a settling interval long enough
   for the panel; the fit tool enforces at least its `--min-settle-seconds`
   after echo (default 1 s), but cannot observe whether the panel is stable.
4. If a range clamps, reverses, or changing one register changes the other
   displayed quantity, investigate that configuration before fitting. Do not
   omit inconvenient observations just to make a fit pass.

Raw commands are words, not amperes or volts. `setpoint_verified` proves an
echo, not a panel match. `restore` returns opening R2/R3; exit clears command
flags but retains the last setpoints, as in v9. The operator owns physical tests.

## Fit and inspect offline

From the repository root, fill these arguments with actual observations and
operator-selected acceptable panel errors. The identifiers below are shell
variables, not supplied machine values.

```bash
.venv/bin/python scripts/calibrate_welder.py fit \
  --log "$SESSION_JSONL" --output "$CALIBRATION_JSON" \
  --setup-id "$SETUP_ID" --mode dc \
  --current-at-raw3 "$FIXED_R3" --voltage-at-raw2 "$FIXED_R2" \
  --current-tolerance-a "$CURRENT_TOLERANCE_A" \
  --voltage-tolerance-v "$VOLTAGE_TOLERANCE_V"
```

The fit uses each distinct raw setting with equal weight and checks every
sample, including repeats. It reports slope, offset, RMS/maximum residual,
raw bounds and usable A/V bounds. It rejects fewer than three distinct points,
nonfinite/out-of-range observations, flat or decreasing data, excessive fit
error, insufficient raw-word resolution, mixed settings, early samples and
observable cross-coupling. No output file is overwritten on a rerun.

For each channel independently:

```text
panel = slope * raw + intercept
raw = nearest_integer((requested_panel - intercept) / slope)
```

Coefficients are recomputed and checked from the saved samples whenever the
profile is loaded. Requests outside the measured interval are rejected;
there is no silent clamping or extrapolation. A profile records the source-log
checksum and is explicitly bound to setup ID, mode, N08=Cre and N11=ON.
The setup ID is an operator assertion, not automatic hardware identification.
Re-measure after changes that affect that identity. JOB, wire-speed and
synergic percentage conversion are not supported by this A/V profile.

Preview both words without any serial/network access:

```bash
.venv/bin/python scripts/calibrate_welder.py preview \
  --calibration "$CALIBRATION_JSON" --setup-id "$SETUP_ID" --mode dc \
  --current-a "$TARGET_CURRENT_A" --voltage-v "$TARGET_VOLTAGE_V"
```

## Use the fitted mapping

Add `--calibration "$CALIBRATION_JSON" --setup-id "$SETUP_ID"` to the
existing Ready console command, with explicit matching `--startup-mode dc
--n08 cre --n11 on`. Preview remains the default; the operator's interactive
hardware session still requires `--execute`.

Inside that console:

| Command | Behavior |
| --- | --- |
| `amps <A>` | Convert and write only R2 |
| `volts <V>` | Convert and write only R3 |
| `set <A> <V>` | Validate both, then write R2/R3 together using one FC16 |
| `sample <panel A> <panel V>` | Record actual stable panel readings |
| `restore` | Restore both opening raw setpoints |

Use intermediate values not used for fitting to check panel agreement before
relying on the conversion. A/V requests retain the healthy Ready-only guard;
gas/wire/reset activity or fault blocks them. Missing/mismatched calibration
is rejected before connecting at startup. Bad interactive requests are rejected
while the existing Ready cycle continues. Both setpoints are validated before
any pair write; R1 and mode are preserved. Lost ACK or mismatched echo stops
without retry. Logs distinguish requested A/V, converted raw values, profile
checksum, write ACK, register echo and unverified panel output.

Main Program/MAIN 2.0 and the generic raw command tester are unchanged. This
console conversion does not configure their physical welder or gun-stop hooks.

## Offline verification

```bash
PYTHONPATH=tests .venv/bin/python -m unittest \
  test_welder_linearization test_welder_ready_console test_welder_commands \
  test_welder_feedback test_welder_ready_probe test_welding_machine -v
```

Fixtures use synthetic curves and fake I/O or localhost transports. They are
not installed-machine measurements and must not be used as production profiles.
