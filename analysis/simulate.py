#!/usr/bin/env python3
"""Reproducible discrete-time acceleration-limited P velocity controller.
Modeling tool for lab 3. Run with Python3 + numpy/matplotlib (optional)."""
from __future__ import annotations
import csv, json, math, argparse
from pathlib import Path


def simulate(kp=5.0, dt=0.05, actuation_delay=0.0, feedback_delay=0.0,
             compensate=False, duration=30.0, target=0.05, amax=0.5):
    for delay in (actuation_delay, feedback_delay):
        if delay < 0 or abs((delay / dt) - round(delay / dt)) > 1e-8:
            raise ValueError('Delays must be nonnegative integer multiples of dt')
    n = int(round(duration / dt))
    act_steps = round(actuation_delay / dt)
    fb_steps = round(feedback_delay / dt)
    x, v = 0.0, 0.0
    states = [(x, v)]
    commands = []
    rows = []
    for k in range(n+1):
        t = k*dt
        ix = max(0, k-fb_steps)
        measured_x, measured_v = states[ix]
        tau = actuation_delay + feedback_delay
        x_pred = measured_x + measured_v*tau if compensate else measured_x
        u_new = kp * (target - x_pred)  # desired angular velocity, rad/s
        commands.append(u_new)
        u_applied = commands[max(0,k-act_steps)] if k>=act_steps else 0.0
        rows.append({'t':t,'x':x,'v':v,'x_meas':measured_x,'v_meas':measured_v,
                     'x_pred':x_pred,'u_command':u_new,'u_applied':u_applied})
        if k < n:
            dv = max(-amax*dt, min(amax*dt, u_applied-v))
            v += dv
            x += v*dt
            states.append((x,v))
    return rows

def metrics(rows, target=0.05, tolerance=0.001):
    vals = [row['x'] for row in rows]
    times = [row['t'] for row in rows]
    dt = times[1] - times[0]
    peak = max(vals)
    overshoot = max(0.0, (peak-target)/target * 100)
    iae = sum(abs(x-target)*dt for x in vals)
    late = [x for t,x in zip(times,vals) if t >= (times[-1]-5)]
    late_rms = math.sqrt(sum((x-target)**2 for x in late)/len(late))
    settling = None
    for i in range(len(vals)):
        if all(abs(z-target) <= tolerance for z in vals[i:]):
            settling = times[i]
            break
    return {'overshoot_pct':round(overshoot,3), 'peak_rad':round(peak,6),
            'iae_rad_s':round(iae,6), 'late_rms_rad':round(late_rms,6),
            'settling_time_s':round(settling,3) if settling is not None else None,
            'final_x_rad':round(vals[-1],6)}

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--out', default='results')
    args=ap.parse_args()
    out=Path(args.out); out.mkdir(parents=True,exist_ok=True)
    scenarios={
      'no_delay':dict(kp=5,dt=0.05,actuation_delay=0,feedback_delay=0,compensate=False),
      'delay_no_comp':dict(kp=5,dt=0.05,actuation_delay=0.1,feedback_delay=0.05,compensate=False),
      'delay_comp':dict(kp=5,dt=0.05,actuation_delay=0.1,feedback_delay=0.05,compensate=True),
    }
    results={}
    for name,kwargs in scenarios.items():
        rows=simulate(**kwargs)
        with (out/f'{name}.csv').open('w',newline='',encoding='utf-8') as f:
            wr=csv.DictWriter(f,fieldnames=list(rows[0].keys()));wr.writeheader();wr.writerows(rows)
        results[name]=metrics(rows)
    sweeps=[]
    for kp in (2.0,5.0,10.0):
      for dt in (0.025,0.05,0.1):
       for delay in (0.0,0.15,0.3):
        steps=round(delay/dt); actual_delay=steps*dt
        act=(steps*2)//3 *dt
        fb=(steps-(steps*2)//3)*dt
        for compensate in (False,True):
          row={'kp':kp,'dt':dt,'actuation_delay':act,'feedback_delay':fb,
               'total_delay':actual_delay,'compensate':compensate}
          row.update(metrics(simulate(kp=kp,dt=dt,actuation_delay=act,feedback_delay=fb,compensate=compensate)))
          sweeps.append(row)
    with (out/'sweep.csv').open('w',newline='',encoding='utf-8') as f:
        wr=csv.DictWriter(f,fieldnames=list(sweeps[0].keys()));wr.writeheader();wr.writerows(sweeps)
    with (out/'metrics.json').open('w',encoding='utf-8') as f: json.dump(results,f,ensure_ascii=False,indent=2)
    print(json.dumps(results,indent=2))
    try:
      import matplotlib
      matplotlib.use('Agg')
      import matplotlib.pyplot as plt
      from matplotlib.ticker import MaxNLocator
      colors={'no_delay':'#23648C','delay_no_comp':'#DF8B28','delay_comp':'#19986D'}
      labels={'no_delay':'No delay','delay_no_comp':'150 ms delay','delay_comp':'150 ms + predictor'}
      for y, ylabel, stem in [('x','Joint position, rad','position'),('v','Angular velocity, rad/s','velocity')]:
        fig,ax=plt.subplots(figsize=(10,4.8),dpi=175)
        for name in scenarios:
          with (out/f'{name}.csv').open() as f: data=list(csv.DictReader(f))
          ax.plot([float(r['t']) for r in data],[float(r[y]) for r in data],label=labels[name],color=colors[name],linewidth=2)
        if y=='x':ax.axhline(0.05,color='#444',linewidth=1,linestyle='--',label='Target = 0.05 rad')
        ax.set_xlabel('Time, s');ax.set_ylabel(ylabel);ax.set_xlim(0,30);ax.grid(alpha=.23);ax.legend(loc='best',fontsize=9)
        fig.tight_layout();fig.savefig(out/f'{stem}.png',bbox_inches='tight');plt.close(fig)
      # Sensitivity to gain at fixed delay
      fig,ax=plt.subplots(figsize=(10,4.8),dpi=175)
      for kp in (2.,5.,10.):
        rows=simulate(kp=kp,dt=.05,actuation_delay=.1,feedback_delay=.05,compensate=False)
        ax.plot([r['t'] for r in rows],[r['x'] for r in rows],label=f'Kp={kp:g}')
      ax.axhline(.05,color='#444',ls='--',lw=1);ax.grid(alpha=.23)
      ax.set(xlabel='Time, s',ylabel='Joint position, rad',xlim=(0,20))
      ax.legend();fig.tight_layout();fig.savefig(out/'sensitivity_kp.png',bbox_inches='tight');plt.close(fig)
    except ImportError:
      print('matplotlib not available; CSV results created.')

if __name__=='__main__': main()
