#!/usr/bin/env python3
"""Summarize saved DF200 phase evidence; verify BIN identities before reuse."""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--evidence', type=Path, required=True)
    ap.add_argument('--case', action='append', required=True,
                    help='evidence_label=trial_directory')
    args = ap.parse_args()
    output = []
    fig, axes = plt.subplots(3, 1, figsize=(12, 11), sharex=True)
    for case in args.case:
        label, trial = case.split('=', 1)
        trial = Path(trial)
        ev = json.loads((args.evidence / (label + '_evidence.json')).read_text())
        assert hashlib.sha256(Path(ev['source']).read_bytes()).hexdigest() == ev['sha256'], ev['source']
        result = json.loads((trial / 'result.json').read_text())
        start, done = ev['start_boot_s'], ev['done_boot_s']
        end = done + 25
        samples = [r for r in result['samples'] if start <= r['boot'] <= end]
        phases = {}
        for stage in ['airspeed_wait', 'timer', 'early_cruise', 'cruise_10_25s']:
            st = ev['stages'][stage]
            phases[stage] = {'boot_s': st['boot_s']}
            for signal in ['POS.RelHomeAlt', 'ARSP.Airspeed', 'ATT.Pitch', 'TECS.th', 'QTUN.ThO']:
                stat = st['statistics'][signal]
                if stat['n']:
                    phases[stage][signal] = {k: stat[k] for k in ['min', 'max', 'mean']}
                    phases[stage][signal]['peak_to_peak'] = stat['max'] - stat['min']
        names = ['Q_TRAN_PIT_MAX', 'Q_TRANSITION_MS', 'Q_TILT_RATE_UP', 'Q_TILT_RATE_DN',
                 'AIRSPEED_CRUISE', 'AIRSPEED_MIN', 'AIRSPEED_MAX', 'TECS_TIME_CONST', 'TECS_PTCH_DAMP']
        parameters = ev['stages']['transition']['effective_parameters']
        landing = next(x['boot'] for x in result['texts'] if 'VTOLLand' in x['text'])
        back = [r['alt'] for r in result['samples'] if landing <= r['boot'] <= result['last_boot']]
        output.append({'label': label, 'BIN_sha256': ev['sha256'],
                       'binary_sha256': result['binary_sha256'], 'status': result['status'],
                       'transition_s': done - start, 'phases': phases,
                       'effective_parameters': {k: parameters[k] for k in names},
                       'back_transition_max_height_m': max(back),
                       'first_25s_cruise_height_m': [min(r['alt'] for r in samples if r['boot'] >= done),
                                                   max(r['alt'] for r in samples if r['boot'] >= done)],
                       'statistics_note': 'Phase statistics from raw BIN; overview and landing maximum from 10 Hz MAVLink. No smoothing or error-based exclusions.'})
        t = np.array([r['boot'] - start for r in samples])
        for ax, key in zip(axes, ['alt', 'airspeed', 'pitch']):
            v = np.array([r[key] for r in samples])
            if key == 'alt': v -= result['altitude']
            v[np.r_[False, np.diff(t) > 0.5]] = np.nan
            line, = ax.plot(t, v, lw=1, label=label)
            ax.axvline(done-start, color=line.get_color(), ls=':', alpha=.5)
    for ax, unit in zip(axes, ['Height error (m)', 'Indicated airspeed (m/s)', 'Pitch (deg)']):
        ax.set_ylabel(unit)
        ax.grid(alpha=.3)
        ax.legend(fontsize=8)
    axes[0].axhline(0, color='black', ls='--', lw=.7)
    axes[1].axhline(175/3.6, color='black', ls='--', lw=.7, label='175 km/h')
    axes[2].set_xlabel('Seconds from transition start; dotted lines: FW handover')
    fig.tight_layout()
    fig.savefig(args.evidence / 'energy_comparison.png', dpi=160)
    (args.evidence / 'energy_summary.json').write_text(json.dumps(output, indent=2) + '\n')
    print(json.dumps([{k: row[k] for k in ['label', 'status', 'transition_s', 'first_25s_cruise_height_m', 'back_transition_max_height_m']} for row in output], indent=2))


if __name__ == '__main__':
    main()
