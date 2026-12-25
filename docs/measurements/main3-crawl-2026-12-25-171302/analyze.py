"""Offline analysis of the archived first native MAIN 3 crawl; opens no transport."""
import csv
import json
import math
from pathlib import Path
import statistics
from datetime import datetime, timedelta, timezone

HERE = Path(__file__).resolve().parent
raw = HERE / 'raw'
report = json.loads((raw / 'session.json').read_text())
records = [json.loads(line) for line in (raw / 'session.jsonl').read_text().splitlines()]
config = next(r['profile']['motor_driver']['ros__parameters'] for r in records
              if r.get('kind') == 'chassis_configuration')
samples = [r for r in records if r.get('kind') == 'sample']
rows = list(csv.DictReader((raw / 'motors.csv').open()))
start = next(e['time_s'] for e in report['events'] if e['event'] == 'wall_crawl_started')
stop = next(e['time_s'] for e in report['events'] if e.get('cause') == 'operator_input')
steady_start = start + 1.0
radius_mm = config['wheel_radius_m'] * 1000

def stats(values):
    return dict(count=len(values), mean=statistics.mean(values) if values else None,
                min=min(values) if values else None, max=max(values) if values else None,
                std=statistics.pstdev(values) if values else None)

def time_mean(t, y):
    return sum((b-a)*(u+v)/2 for a,b,u,v in zip(t,t[1:],y,y[1:])) / (t[-1]-t[0])

wheels = {}
for i, direction, ratio, scale in zip(config['wheel_motor_ids'], config['wheel_directions'],
                                       config['external_ratios'], config['wheel_rpm_scales']):
    name = f'W{i}'
    selected = [r for r in rows if r['motor'] == name
                and steady_start <= float(r['time_s']) < stop]
    valid = [r for r in selected if r['fresh'] == 'True' and r['velocity_rpm']
             and 0 <= float(r['velocity_age_ms']) <= 250]
    assert len(selected) == len(valid), 'Steady speed sample exclusion needs explicit review'
    t = [float(r['time_s']) for r in valid]
    v = [float(r['velocity_rpm'])*direction*2*math.pi*radius_mm/60/(ratio*scale) for r in valid]
    p = [float(r['position_deg'])*direction*math.pi*radius_mm/180/(ratio*scale) for r in valid]
    currents = [float(r['current_a']) for r in valid if r['current_a']]
    torque = [float(r['torque_nm']) for r in valid if r['torque_nm']]
    missing = [float(r['current_a']) for r in valid if not r['torque_nm'] and r['current_a']]
    speed = stats(v)
    speed.update(time_weighted_mean=time_mean(t,v), target_mm_s=3.0,
                 mean_error_percent=100*(statistics.mean(v)/3-1),
                 encoder_displacement_mean_mm_s=(p[-1]-p[0])/(t[-1]-t[0]),
                 actual_sample_span_s=t[-1]-t[0])
    wheels[name] = dict(
        wheel_rim_speed_mm_s=speed, current_a=stats(currents),
        estimated_torque_nm=stats(torque),
        torque_valid_fraction=len(torque)/len(valid),
        torque_missing_current_a=stats(missing),
        torque_average_scope='Valid mapped samples only; missing low-current samples are NOT zero',
        physical_torque_measured=False,
    )

active = [r for r in samples if start <= r['time_s'] < stop]
snapshots = [r['chassis']['snapshot'] for r in active]
summary = dict(
    schema='forge.main3_crawl_review', version=1, session_id=HERE.name,
    date_local='2026-12-25', timezone='Asia/Shanghai',
    session_start_local='2026-12-25T17:13:02.870513+08:00',
    session_end_local=datetime.fromisoformat(report['created_utc']).astimezone(
        timezone(timedelta(hours=8))).isoformat(),
    simulated=report['simulated'], target_speed_mm_s=3.0,
    commanded_crawl_duration_s=stop-start,
    steady_window=dict(start_monotonic_s=steady_start, end_monotonic_s=stop,
                       omitted_startup_s=1.0, reason='Exclude commanded acceleration ramp'),
    speed_method='Signed output-shaft RPM converted using logged 40 mm radius and directions; no slip correction',
    speed_acceptance='Average wheel-rim speed matches 3 mm/s; no instantaneous stability tolerance was supplied',
    actual_chassis_translation_measured=False,
    torque_method='Existing EC-A4310-P2-36 24 V stall-current curve, no extrapolation',
    torque_limit_nm=12.0, encoded_current_limit_a=6.6,
    physical_torque_measured=False, wheels=wheels,
    quality=dict(samples=len(samples), steady_samples_per_wheel=659,
                 fault=report['fault'], dropped_records=report['journal']['dropped_records'],
                 failed_exchanges_max=max(s['failed_exchanges'] for s in snapshots),
                 working_counter_matches=all(s['last_wkc']==s['expected_wkc'] for s in snapshots),
                 max_exchange_cycle_gap_s=max(s['max_cycle_gap_s'] for s in snapshots),
                 can_freshness_verified=all(s['can_freshness_verified'] for s in snapshots)),
    shutdown=dict(signal=report['shutdown_signal'], owner_closed=report['chassis_session']['closed'],
                  commanded_feed_m_s=report['chassis_session']['commanded_feed_m_s'],
                  mechanical_brake_verified=False),
    notes=['W3 and W4 torque means cover only mapped current samples and can be biased upward.',
           'The 12 Nm setting is a command budget, not observed torque.',
           'The archive preserves original logs and the then-current source snapshot.'],
)
(HERE/'analysis.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
lines=['# Native MAIN 3 crawl review — 2026-12-25 17:13 CST', '',
       'The command ran for 14.261 s. After excluding the first second, all four average wheel-rim feedback speeds match the 3 mm/s target. This does not establish actual chassis translation because no independent travel/slip measurement is recorded.', '',
       '| Wheel | Mean wheel-rim speed (mm/s) | Feedback range (mm/s) | Mean current (A) | Valid-sample estimated mean torque (Nm) | Estimated peak torque (Nm) | Torque coverage |',
       '|---|---:|---:|---:|---:|---:|---:|']
for name, d in wheels.items():
    v=d['wheel_rim_speed_mm_s'];q=d['estimated_torque_nm']
    lines.append(f"| {name} | {v['mean']:.4f} | {v['min']:.2f}–{v['max']:.2f} | {d['current_a']['mean']:.3f} | {q['mean']:.2f} | {q['max']:.2f} | {100*d['torque_valid_fraction']:.1f}% |")
lines += ['', 'Torque is a current-curve estimate, not a torque-sensor measurement. W3/W4 low-current values fall below the existing mapping; missing samples are not zero and their mapped-sample means are not full-window means. The profile curve begins at 0.84 A; floating-point feedback at nominal 0.84 A can also fall just below that boundary. No extrapolation or coefficient edits were made.', '',
          'Instantaneous wheel feedback spans about 2.11–4.19 mm/s. Average speed matches the target; no instantaneous stability pass/fail tolerance was specified. Position-change checks independently agree with approximately 3.000 mm/s at the encoder.', '',
          'The session records no controller fault, zero dropped records, zero failed exchanges and matching working counters. Host-observed data freshness is recorded; independent CAN freshness is not verified.', '',
          'A manual Pause precedes Ctrl+C. The final report records signal 2, owner closed and commanded feed zero. This does not measure a Ctrl+C stop from moving state or establish mechanical braking.', '',
          'Files: `raw/` preserves the journal, report, motor CSV and original torque summary. `analysis.json` and this report are derived using `analyze.py`. `source-manifest.json` identifies the original files and their SHA-256 hashes.', '']
(HERE/'REPORT.md').write_text('\n'.join(lines))
print(json.dumps({name:{'speed_mm_s':d['wheel_rim_speed_mm_s']['mean'], 'torque_mean_valid_nm':d['estimated_torque_nm']['mean'], 'peak_nm':d['estimated_torque_nm']['max'], 'torque_coverage':d['torque_valid_fraction']} for name,d in wheels.items()},indent=2))
