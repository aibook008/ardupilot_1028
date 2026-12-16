#!/usr/bin/env python3
"""Trace TECS idle throttle, actuator handover and elevator response from a BIN."""
import argparse
import collections
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from pymavlink import mavutil


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--log', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    source_hash = hashlib.sha256(args.log.read_bytes()).hexdigest()
    kinds = {'MSG', 'MODE', 'TECS', 'TEC2', 'TEC3', 'TEC4', 'CTUN', 'ATT',
             'PIDP', 'AETR', 'RCOU', 'ARSP', 'POS', 'QTUN', 'TILT', 'RATE', 'AOA', 'STAT'}
    rows = collections.defaultdict(list)
    params = collections.defaultdict(list)
    counts = collections.Counter()
    fields = {}
    log = mavutil.mavlink_connection(str(args.log))
    while True:
        m = log.recv_match()
        if m is None:
            break
        k = m.get_type()
        counts[k] += 1
        if k == 'PARM':
            history = params[m.Name]
            if not history or history[-1]['value'] != m.Value:
                history.append({'boot_s': m.TimeUS / 1e6, 'value': m.Value})
        elif k in kinds:
            rows[k].append(m.to_dict())
            fields.setdefault(k, m.get_fieldnames())
    log.close()
    assert hashlib.sha256(args.log.read_bytes()).hexdigest() == source_hash, 'BIN changed during analysis'
    events = rows['MSG']
    def event(prefix):
        return next(r['TimeUS']/1e6 for r in events if r['Message'].startswith(prefix))
    start = event('Transition started')
    reached = event('Transition airspeed reached')
    done = event('Transition FW done')
    def series(k, f):
        return (np.array([r['TimeUS']/1e6 for r in rows[k]]),
                np.array([r[f] for r in rows[k]], dtype=float))
    def near(k, t):
        a = min(rows[k], key=lambda r: abs(r['TimeUS']/1e6-t))
        offset = a['TimeUS']/1e6-t
        return {'offset_s': offset, 'row': a} if abs(offset) <= .15 else {'missing_within_150ms': True}
    def intervals(k, f, maximum):
        segments, current = [], []
        for r in rows[k]:
            t = r['TimeUS']/1e6
            if not reached <= t <= done+25:
                continue
            if current and t-current[-1]['TimeUS']/1e6 > .3:
                segments.append(current); current = []
            if r[f] <= maximum:
                current.append(r)
            elif current:
                segments.append(current); current = []
        if current:
            segments.append(current)
        return [{'first_boot_s': g[0]['TimeUS']/1e6, 'last_boot_s': g[-1]['TimeUS']/1e6,
                 'sample_span_s': (g[-1]['TimeUS']-g[0]['TimeUS'])/1e6, 'n': len(g)} for g in segments]
    zero = intervals('TECS', 'th', 1e-6)
    primary_zero = max(zero, key=lambda g: g['sample_span_s'])
    phase_bounds = {'timer': (reached, done), 'fw_first_5s': (done, done+5),
                    'fw_5_to_15s': (done+5, done+15), 'fw_15_to_25s': (done+15, done+25)}
    stages = {}
    for name, (lo, hi) in phase_bounds.items():
        stats = {}
        for k, fs in {'POS': ['RelHomeAlt'], 'ARSP': ['Airspeed'], 'TECS': ['dh', 'th', 'sp', 'spdem'],
                      'ATT': ['Pitch', 'DesPitch'], 'AETR': ['Elev'], 'RCOU': ['C2', 'C9'],
                      'PIDP': ['Tar', 'Act']}.items():
            for f in fs:
                t, v = series(k, f)
                mask = (t >= lo) & (t <= hi)
                a, tt = v[mask], t[mask]
                if len(a):
                    stats[k+'.'+f] = {'n': len(a), 'min': float(a.min()), 'max': float(a.max()),
                                         'mean': float(a.mean()), 'min_boot_s': float(tt[a.argmin()]),
                                         'max_boot_s': float(tt[a.argmax()])}
        for k, target, actual in [('PIDP', 'Tar', 'Act'), ('ATT', 'DesPitch', 'Pitch')]:
            t, v = series(k, target); _, a = series(k, actual)
            e = (v-a)[(t >= lo) & (t <= hi)]
            if len(e):
                stats[k+'_tracking'] = {'rms': float(np.sqrt(np.mean(e*e))),
                                         'p95_abs': float(np.percentile(abs(e), 95))}
        stages[name] = {'boot_s': [lo, hi], 'statistics': stats,
                        'parameters': {k: next((p['value'] for p in reversed(v) if p['boot_s'] <= lo), None)
                                       for k, v in params.items()}}
    snapshot_times = [primary_zero['first_boot_s'], done-1, done, done+.5, done+1, done+2,
                      done+4, primary_zero['last_boot_s'], done+8, done+12, done+18]
    for name in ['fw_first_5s', 'fw_5_to_15s']:
        stat = stages[name]['statistics']['POS.RelHomeAlt']
        snapshot_times.extend([stat['min_boot_s'], stat['max_boot_s']])
    snapshot_times = sorted(set(snapshot_times))
    snapshots = [{'boot_s': t, 'seconds_from_fw_done': t-done,
                  'messages': {k: near(k, t) for k in ['TECS', 'TEC2', 'TEC3', 'TEC4', 'ATT', 'PIDP', 'POS', 'ARSP', 'AETR', 'RCOU']}}
                 for t in snapshot_times]
    evidence = {'source': str(args.log.resolve()), 'sha256': source_hash, 'size': args.log.stat().st_size,
                'events': events, 'modes': rows['MODE'], 'counts': counts, 'fields': fields,
                'parameters': params, 'stages': stages, 'snapshots': snapshots,
                'start_boot_s': start, 'reached_boot_s': reached, 'done_boot_s': done,
                'first_rate_boot_s': rows['RATE'][0]['TimeUS']/1e6 if rows['RATE'] else None,
                'first_observed_armed': next((r for r in rows['STAT'] if r['Armed']), None),
                'zero_intervals': {'TECS.th_le_1e-6': zero, 'CTUN.ThO_le_0.01': intervals('CTUN', 'ThO', .01),
                                   **{'RCOU.C'+str(ch)+'_le_1100.5us': intervals('RCOU', 'C'+str(ch), 1100.5)
                                      for ch in range(9, 13)}},
                'sampling': {k: {'first_boot_s': v[0]['TimeUS']/1e6, 'last_boot_s': v[-1]['TimeUS']/1e6,
                                'median_dt_s': float(np.median(np.diff([r['TimeUS']/1e6 for r in v]))),
                                'max_gap_s': float(max(np.diff([r['TimeUS']/1e6 for r in v]), default=0))}
                             for k, v in rows.items() if k not in ['MODE', 'MSG'] and v},
                'notes': ['Boot seconds; graph zero is FW done, not arming or PlotJuggler zero.',
                          'Raw unsmoothed samples, no error-based filtering. Inter-message snapshots require <=150 ms.',
                          'PIDP.Tar/Act are deg/s; PIDP.Err retains scaled internal rad/s and is not Tar-Act.',
                          'TECS.ph radians; CTUN.ThO percent; TECS.th normalized. PWM is command, not measured thrust.',
                          'First PARM observation is not extrapolated backwards; zero interval ends are sampled bounds.']}
    (args.output/'evidence.json').write_text(json.dumps(evidence, indent=2, ensure_ascii=False)+'\n')
    fig, axes = plt.subplots(8, 1, figsize=(13, 19), sharex=True)
    def draw(ax, k, f, scale=1):
        t, v = series(k, f); mask = (t >= reached-2) & (t <= done+25)
        t, v = t[mask], v[mask]*scale
        if len(t): v[np.r_[False, np.diff(t) > .5]] = np.nan
        ax.plot(t-done, v, lw=1, label=k+'.'+f)
    for k, f in [('POS','RelHomeAlt'), ('TECS','hdem')]: draw(axes[0], k, f)
    for f in ['sp','spdem']: draw(axes[1], 'TECS', f)
    draw(axes[2], 'TECS', 'th'); draw(axes[2], 'CTUN', 'ThO', .01); draw(axes[2], 'QTUN', 'ThO')
    for f in ['C5','C7','C9','C11']: draw(axes[3], 'RCOU', f)
    for f in ['DesPitch','Pitch']: draw(axes[4], 'ATT', f)
    draw(axes[4], 'TECS', 'ph', 180/np.pi)
    for f in ['Tar','Act']: draw(axes[5], 'PIDP', f)
    draw(axes[6], 'AETR', 'Elev', .01)
    for f in ['P','I','FF','D']: draw(axes[6], 'PIDP', f)
    draw(axes[7], 'TEC3', 'TEE'); draw(axes[7], 'TEC3', 'TEDE')
    units = ['Height (m)', 'TECS TAS (m/s)', 'Throttle (0..1)', 'Motor PWM (us)',
             'Pitch (deg)', 'Pitch rate (deg/s)', 'Controller deflection (deg)', 'Energy error (J/kg; rate W/kg)']
    for ax, unit in zip(axes, units):
        ax.set_ylabel(unit); ax.grid(alpha=.3); ax.legend(loc='upper right', fontsize=8, ncol=3)
        ax.axvspan(primary_zero['first_boot_s']-done, primary_zero['last_boot_s']-done, color='gray', alpha=.12)
        ax.axvline(0, color='green', ls='--'); ax.axvline(reached-done, color='orange', ls='--')
    axes[-1].set_xlabel(f'Seconds from FW done (boot {done:.6f} s); shaded: TECS idle demand')
    fig.tight_layout(); fig.savefig(args.output/'handover.png', dpi=150); plt.close(fig)
    print(json.dumps({'done_boot_s': done, 'zero_intervals': evidence['zero_intervals'],
                      'source_sha256': source_hash}, indent=2))


if __name__ == '__main__':
    main()
