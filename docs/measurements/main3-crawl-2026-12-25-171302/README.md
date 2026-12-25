# Native MAIN 3 crawl review — 2026-12-25 17:13 CST

The command ran for 14.261 s. After excluding the first second, all four average wheel-rim feedback speeds match the 3 mm/s target. This does not establish actual chassis translation because no independent travel/slip measurement is recorded.

| Wheel | Mean wheel-rim speed (mm/s) | Feedback range (mm/s) | Mean current (A) | Valid-sample estimated mean torque (Nm) | Estimated peak torque (Nm) | Torque coverage |
|---|---:|---:|---:|---:|---:|---:|
| W1 | 2.9962 | 2.11–4.10 | 2.916 | 4.13 | 5.35 | 100.0% |
| W2 | 2.9987 | 2.31–4.19 | 2.601 | 3.49 | 4.65 | 100.0% |
| W3 | 3.0006 | 2.12–4.14 | 1.137 | 1.69 | 2.76 | 94.8% |
| W4 | 3.0019 | 2.21–4.17 | 0.866 | 1.20 | 2.50 | 56.8% |

Torque is a current-curve estimate, not a torque-sensor measurement. W3/W4 low-current values fall below the existing mapping; missing samples are not zero and their mapped-sample means are not full-window means. The profile curve begins at 0.84 A; floating-point feedback at nominal 0.84 A can also fall just below that boundary. No extrapolation or coefficient edits were made.

Instantaneous wheel feedback spans about 2.11–4.19 mm/s. Average speed matches the target; no instantaneous stability pass/fail tolerance was specified. Position-change checks independently agree with approximately 3.000 mm/s at the encoder.

The session records no controller fault, zero dropped records, zero failed exchanges and matching working counters. Host-observed data freshness is recorded; independent CAN freshness is not verified.

A manual Pause precedes Ctrl+C. The final report records signal 2, owner closed and commanded feed zero. This does not measure a Ctrl+C stop from moving state or establish mechanical braking.

Files: `raw/` preserves the journal, report, motor CSV and original torque summary. `analysis.json` and this report are derived using `analyze.py`. `source-manifest.json` identifies the original files and their SHA-256 hashes.

## Published evidence and reproduction

[Download the original session archive](session-evidence.zip). It contains the
unchanged JSONL journal, report, motor CSV, original torque summary, analysis
and then-current source snapshot, with a per-file SHA-256 manifest.
The snapshot predates this publication commit and retains its original dirty-tree
provenance; source changes in this commit provide the maintained implementation.

Archive SHA-256:
`b66fd87c45e19dfec8568a2de7d27dd1e5c6e60292a2b87d28906be107c91949`.

```bash
python3 -m zipfile -e session-evidence.zip /tmp/forge-main3-review
python3 /tmp/forge-main3-review/main3-crawl-20261225-171302/analyze.py
```

This is an offline archive analysis and opens no device. Read the
[structured review](../main3-crawl-2026-12-25-171302.json),
[startup regression log](validation/startup-regression.txt),
[complete GUI simulation results](validation/gui-simulations.txt), and
[native Qt backtrace](validation/qt-native-backtrace.txt).

## Continue from here

- Preserve the successful average-wheel-speed result; do not repeat startup
  debugging or classify the Qt plugin path alone as the fix. Install the
  pinned `src/controls/gui-requirements.txt`.
- Measure chassis displacement independently before claiming wall travel
  speed or absence of slip. Specify an instantaneous speed tolerance before
  judging the observed feedback ripple.
- W3/W4 low-current torque is outside the existing curve. Keep it unknown;
  establish additional calibration before publishing full-run torque means.
- This field run paused before Ctrl+C. A stop from moving, loss of communication,
  mechanical braking and sustained powered hold remain separate qualifications.
- Actual welding integration and experimental V7 ignition retries remain
  separate from this chassis-only test.
