from pathlib import Path
import sys, json, hashlib, shutil, subprocess, csv
from collections import Counter

def backup(root, share, name, mode):
    src=root/name
    if not name.startswith(('mission-', 'burst-', 'gray-')) or Path(name).name!=name:
        raise ValueError('Invalid batch name')
    def read(p):
        return json.loads(p.read_text(encoding='utf-8'))
    meta=read(src/'experiment.json')
    if not name.startswith('mission-') and meta.get('fault')!=name.split('-',1)[0]:
        raise ValueError('Wrong fault type')
    if meta['mode']!=mode:
        raise ValueError('Wrong experiment mode')
    subprocess.run([sys.executable,'compare.py'],cwd=root,check=True)
    with (root/'comparison.csv').open(encoding='utf-8-sig') as f:
        for r in csv.DictReader(f):
            if r['batch']==name or r['mode']=='base':
                print(r['mode'],r['order'],r['status'],'path_m',r['path_m'],'nav_sim_s',r['nav_sim_s'],'gap_m',r['min_laser_gap_m'],'TV',r['linear_total_variation_mps'])
    for p in sorted(src.glob('port_goal*/limits.json')):
        data=read(p)
        print(p.parent.name,'adaptive',dict(Counter(x['adaptive'] for x in data)),'limits',dict(Counter(x['reason'] for x in data)),'linear reductions',sum(abs(x['out_v'])+1e-6<abs(x['v']) for x in data))
    dest=share/'TideScout实验数据'/mode.upper()
    dest.mkdir(exist_ok=True,parents=True)
    def copy_verified(a,b):
        b.parent.mkdir(exist_ok=True,parents=True)
        if not b.exists():
            with a.open('rb') as r,b.open('xb') as w:
                shutil.copyfileobj(r,w)
        if hashlib.sha256(a.read_bytes()).digest()!=hashlib.sha256(b.read_bytes()).digest():
            raise ValueError('Backup mismatch: '+str(b))
    files=[p for p in src.rglob('*') if p.is_file()]
    for p in files:
        copy_verified(p,dest/name/p.relative_to(src))
    copy_verified(root/'comparison.csv',dest/(name+'-comparison-'+hashlib.sha256((root/'comparison.csv').read_bytes()).hexdigest()[:10]+'.csv'))
    print('BACKUP OK',len(files),'files + CSV',dest/name)

if __name__=='__main__':
    backup(Path.cwd(),Path(__file__).resolve().parent,sys.argv[1],sys.argv[2])
