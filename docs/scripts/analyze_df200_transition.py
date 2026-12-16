#!/usr/bin/env python3
'''Recompute DF200 transition evidence and plots from immutable DataFlash logs.'''
import argparse
import hashlib
import json
from pathlib import Path
import collections

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from pymavlink import mavutil


def analyze(path, name, out):
    kinds = ['MSG', 'MODE', 'STAT', 'ARM', 'CMD', 'ATT', 'ANG', 'RATE', 'QTUN',
             'TILT', 'RCOU', 'ARSP', 'POS', 'SIM', 'PSCD', 'PIQR', 'PIQP', 'PIQY', 'VER',
             'TECS', 'TEC2', 'CTUN', 'PIDP']
    rows = collections.defaultdict(list)
    params = collections.defaultdict(list)
    counts = collections.Counter()
    fields = {}
    log = mavutil.mavlink_connection(str(path))
    while True:
        msg = log.recv_match()
        if msg is None: break
        kind = msg.get_type()
        counts[kind] += 1
        if kind not in fields: fields[kind] = msg.get_fieldnames()
        if kind == 'PARM':
            values = params[msg.Name]
            if not values or values[-1]['value'] != msg.Value:
                values.append({'boot_s': msg.TimeUS / 1e6, 'value': msg.Value})
        elif kind in kinds:
            rows[kind].append(msg.to_dict())
    log.close()
    events = rows['MSG']
    start = next(x['TimeUS']/1e6 for x in events if x['Message'].startswith('Transition started'))
    done = next((x['TimeUS']/1e6 for x in events if x['Message'] in ('Transition FW done', 'Transition done')), None)
    impact = next((x['TimeUS']/1e6 for x in events if 'SIM Hit ground' in x['Message']), None)
    end = done or impact or rows['POS'][-1]['TimeUS']/1e6
    def series(kind, field):
        a = rows[kind]
        return np.array([x['TimeUS']/1e6 for x in a]), np.array([x[field] for x in a], dtype=float)
    def near(kind, field, boot):
        t, v = series(kind, field)
        i = np.argmin(abs(t-boot))
        return {'value': float(v[i]), 'sample_boot_s': float(t[i]), 'offset_s': float(t[i]-boot)}
    def extent(kind, field, lo, hi):
        t, v = series(kind, field); mask = (t >= lo) & (t <= hi); a=v[mask]; tt=t[mask]
        if not len(a): return {'n':0,'note':'No samples in this stage'}
        return {'n': int(len(a)), 'min': float(a.min()), 'max': float(a.max()),
                'mean': float(a.mean()), 'min_boot_s': float(tt[a.argmin()]),
                'max_boot_s': float(tt[a.argmax()]), 'median_dt_s': float(np.median(np.diff(tt))) if len(tt)>1 else None}
    def window(lo, hi):
        stats = {}
        for kind, field in [('POS','RelHomeAlt'), ('ATT','Roll'), ('ATT','Pitch'),
                            ('QTUN','ThO'), ('QTUN','CRt'), ('ARSP','Airspeed'), ('TILT','Tilt'),
                            ('ATT','DesPitch'), ('CTUN','ThO'), ('CTUN','NavPitch'),
                            ('TECS','th'), ('TECS','ph'), ('TECS','spdem'), ('TECS','sp'),
                            ('TECS','dh'), ('TECS','hdem'), ('PIDP','Tar'), ('PIDP','Act')]:
            stats[kind+'.'+field] = extent(kind, field, lo, hi)
        for axis, actual, desired in [('roll','R','RDes'),('pitch','P','PDes'),('yaw','Y','YDes')]:
            t, a = series('RATE',actual); _, d = series('RATE',desired)
            err=(d-a)[(t>=lo)&(t<=hi)]
            if not len(err):
                stats['rate_error_'+axis]={'n':0,'note':'No RATE samples in this stage'}
                continue
            stats['rate_error_'+axis]={'rms_dps': float(np.sqrt(np.mean(err**2))), 'p95_abs_dps':float(np.percentile(abs(err),95)), 'peak_abs_dps':float(max(abs(err)))}
        # ANG supplies the multirotor shaped attitude target; ATT target switches context.
        for axis in ['Roll','Pitch']:
            kind='ANG' if rows['ANG'] else 'ATT'
            t,a=series(kind,axis); _,d=series(kind,'Des'+axis); err=(d-a)[(t>=lo)&(t<=hi)]
            if not len(err):
                stats['shaped_angle_error_'+axis]={'source':kind,'n':0,'note':'No multirotor shaped target samples in this stage'}
                continue
            stats['shaped_angle_error_'+axis]={'source':kind,'rms_deg':float(np.sqrt(np.mean(err**2))), 'p95_abs_deg':float(np.percentile(abs(err),95))}
        for instance in range(5,15):
            stats['RCOU.C'+str(instance)]=extent('RCOU','C'+str(instance),lo,hi)
        return stats
    snapshots=[]
    for dt in [0,1,2,3,5,10,12,15,20,30,40,60]:
        if start+dt>end:continue
        snapshots.append({'transition_s':dt, **{kind+'.'+field:near(kind,field,start+dt) for kind,field in [('POS','RelHomeAlt'),('ATT','Pitch'),('ATT','Roll'),('TILT','Tilt'),('ARSP','Airspeed'),('QTUN','ThO'),('QTUN','CRt')]}})
    sample_times={kind:{'first_boot_s':rows[kind][0]['TimeUS']/1e6,'last_boot_s':rows[kind][-1]['TimeUS']/1e6,'max_gap_s':float(max(np.diff([r['TimeUS']/1e6 for r in rows[kind]]),default=0))} for kind in ['ATT','RATE','QTUN','TILT','RCOU','ARSP','POS']}
    stages={'pre_transition':(max(start-5,rows['POS'][0]['TimeUS']/1e6),start), 'transition':(start,end)}
    reached = next((x['TimeUS']/1e6 for x in events if x['Message'].startswith('Transition airspeed reached')), None)
    if reached:
        stages['airspeed_wait']=(start,reached)
        stages['timer']=(reached,end)
    if done:
        stages['early_cruise']=(done,min(done+10,rows['POS'][-1]['TimeUS']/1e6))
        stages['cruise_10_25s']=(done+10,min(done+25,rows['POS'][-1]['TimeUS']/1e6))
    evidence={'name':name,'source':str(path.resolve()),'size':path.stat().st_size,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
              'counts':dict(counts),'fields':fields,'sample_times':sample_times,'parameters':dict(params),
              'parameter_coverage_note':'First observation only; no extrapolation before first PARM. Parameter changes retain boot timestamps.',
              'events':events,'modes':rows['MODE'],'mission':rows['CMD'],'firmware':rows['VER'],
              'armed_first_observation':next((x for x in rows['STAT'] if x['Armed']),None),
              'start_boot_s':start,'done_boot_s':done,'impact_boot_s':impact,'end_boot_s':end,
              'first_rate_boot_s':rows['RATE'][0]['TimeUS']/1e6,'start_altitude':near('POS','RelHomeAlt',start),
              'snapshots':snapshots,'stages':{key:{'boot_s':[lo,hi],'statistics':window(lo,hi),
              'effective_parameters':{k:next((x['value'] for x in reversed(v) if x['boot_s']<=lo),None) for k,v in params.items()}}
              for key,(lo,hi) in stages.items()}}
    (out/(name+'_evidence.json')).write_text(json.dumps(evidence,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
    fig,axes=plt.subplots(8,1,figsize=(12,19),sharex=True)
    def draw(ax,kind,field,label=None):
        t,v=series(kind,field);mask=(t>=start-6)&(t<=end+25);tt=t[mask]-start;vv=v[mask].copy()
        if len(tt)>1: vv[np.r_[False,np.diff(tt)>0.5]]=np.nan
        ax.plot(tt,vv,label=label or kind+'.'+field,lw=1)
    draw(axes[0],'POS','RelHomeAlt'); draw(axes[0],'QTUN','DAlt');axes[0].set_ylabel('Height (m)')
    draw(axes[1],'ARSP','Airspeed'); axes[1].axhline(params['AIRSPEED_MIN'][0]['value'],ls='--',color='gray',label='AIRSPEED_MIN');axes[1].set_ylabel('Airspeed (m/s)')
    draw(axes[2],'TILT','Tilt');axes[2].set_ylabel('Tilt (deg)')
    for f in ['Pitch','Roll','DesPitch']:draw(axes[3],'ATT',f)
    axes[3].set_ylabel('Attitude (deg)')
    for f in ['PDes','P']:draw(axes[4],'RATE',f)
    axes[4].set_ylabel('Pitch rate (deg/s)')
    for i in range(5,13):draw(axes[5],'RCOU','C'+str(i),'M'+str(i-4))
    axes[5].set_ylabel('Motor PWM (us)')
    for f in ['th']:draw(axes[6],'TECS',f)
    draw(axes[6],'QTUN','ThO');axes[6].set_ylabel('Throttle (0..1)')
    for f in ['sp','spdem']:draw(axes[7],'TECS',f)
    axes[7].set_ylabel('TECS TAS (m/s)');axes[7].set_xlabel('Seconds from transition start (boot %.3f s)'%start)
    for ax in axes:
        ax.axvline(0,color='black',ls=':');ax.grid(alpha=.3);ax.legend(loc='upper left',ncol=4,fontsize=8)
        if reached: ax.axvline(reached-start,color='orange',ls='--')
        if done: ax.axvline(done-start,color='green',ls='--')
    fig.suptitle(name+' | Raw, unsmoothed SITL log | AUTO transition')
    fig.tight_layout();fig.savefig(out/(name+'_transition.png'),dpi=160);plt.close(fig)
    return evidence


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--log',action='append',required=True,help='label=path')
    ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    summary=[]
    for item in args.log:
        name,path=item.split('=',1);e=analyze(Path(path),name,args.output)
        st=e['stages']['transition']['statistics']
        summary.append({'name':name,'start_boot_s':e['start_boot_s'],'done_boot_s':e['done_boot_s'],
                        'start_alt_m':e['start_altitude']['value'],'min_alt_m':st['POS.RelHomeAlt']['min'],
                        'height_loss_m':e['start_altitude']['value']-st['POS.RelHomeAlt']['min'],
                        'min_pitch_deg':st['ATT.Pitch']['min'],'min_climb_mps':st['QTUN.CRt']['min'],
                        'transition_s':e['end_boot_s']-e['start_boot_s'],
                        'Q_TRANSITION_MS':e['parameters']['Q_TRANSITION_MS'][0]['value'],
                        'Q_TILT_RATE_UP':e['parameters']['Q_TILT_RATE_UP'][0]['value'],
                        'Q_TILT_RATE_DN':e['parameters']['Q_TILT_RATE_DN'][0]['value']})
    (args.output/'comparison.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':main()
