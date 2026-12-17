"""Collect every run, including incomplete attempts. No imputation."""
from pathlib import Path
import csv,json,sys
from collections import Counter
D=Path(__file__).resolve().parent

def read(path,default=None):
    return json.loads(path.read_text()) if path.exists() else default

def collect(folder):
    meta=read(folder/'experiment.json')
    goals=read(folder/'goals.json',[])
    final=read(folder/'summary.json',{})
    decisions=read(folder/'order.json',{}).get('ranking',[])
    stats=Counter()
    gaps=[]
    changes=[]
    results=[]
    checked=0
    for goal in goals:
        sub=folder/('port_goal'+str(goal['number']))
        result=read(sub/'result.json')
        if result: results.append(result)
        checked+=int(read(sub/'vision.json',{}).get('passed',False))
        log=read(sub/'limits.json',[])
        stats.update(v['reason'] for v in log)
        gaps.extend(v['gap'] for v in log if v['gap'] is not None)
        changes.extend(abs(a['out_v']-b['out_v']) for a,b in zip(log,log[1:]))
    def total(key):
        if len(results)==3 and all(key in row for row in results):
            return round(sum(row[key] for row in results),4)
        return ''
    return dict(batch=folder.name,**meta,order=''.join(g['region'] for g in goals),
        status='PASS' if final.get('success') and checked==3 else final.get('reason','INCOMPLETE'),
        confirmed=checked,wall_total_s=final.get('wall_s',''),nav_sim_s=total('sim_s'),
        path_m=total('path_m'),min_laser_gap_m=min(gaps,default=''),
        linear_total_variation_mps=round(sum(changes),5) if changes else '',
        predicted_J=decisions[0]['J'] if decisions else '',limit_counts=json.dumps(stats))

if __name__=='__main__':
    runs=[collect(f.parent) for f in sorted(D.glob('*/experiment.json'))]
    if not runs: sys.exit('No runs found')
    with (D/'comparison.csv').open('w',encoding='utf-8-sig',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=runs[0].keys())
        writer.writeheader()
        writer.writerows(runs)
    print(len(runs),'runs ->',D/'comparison.csv')
