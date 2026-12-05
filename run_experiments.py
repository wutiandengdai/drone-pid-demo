"""Headless: generate all scenarios, trace CSVs, metrics CSV and comparison plots."""
from pathlib import Path
import argparse
import csv
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from simulator.experiments.lab import SCENARIOS, CONTROLLERS, DEFAULT_PAIR, run, evaluate, save_csv


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--output',default='outputs')
    args=ap.parse_args()
    root=Path(args.output)
    root.mkdir(parents=True,exist_ok=True)
    rows=[]
    for key,scenario in SCENARIOS.items():
        fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True,constrained_layout=True,
                               gridspec_kw={'height_ratios':[2,1,1]})
        for name in DEFAULT_PAIR[key]:
            trace=run(scenario,CONTROLLERS[name]); metrics=evaluate(trace,scenario)
            save_csv(trace,root/f'{key}_{name.replace(" ","_")}.csv')
            rows.append({'scenario':key,'controller':name,**metrics})
            axes[0].plot(trace['time'],trace['angle_deg'],label=name)
            axes[1].plot(trace['time'],trace['torque_nm'],label=name)
            if name in ('PID','PID no AW'):
                axes[2].plot(trace['time'],trace['i_nm'],label=f'{name} integral contribution')
            print(key,name,{k:round(v,4) if math.isfinite(v) else None for k,v in metrics.items()})
        axes[0].axhline(0,color='gray',ls='--')
        axes[0].set_ylabel('Roll angle (deg)')
        axes[1].set_ylabel('Control torque (Nm)')
        axes[2].set_ylabel('Integral term (Nm)')
        axes[2].set_xlabel('Time (s)')
        axes[0].set_title(scenario.title+' — '+scenario.description)
        for ax in axes:
            ax.grid(alpha=.25)
            if ax.get_legend_handles_labels()[0]: ax.legend(loc='best',fontsize=8)
        fig.savefig(root/f'{key}_comparison.png',dpi=150)
        plt.close(fig)
    with (root/'metrics.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    print('Artifacts:',root.resolve())

if __name__=='__main__':main()
