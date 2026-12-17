from pathlib import Path
import csv,json,math,sys
import numpy as np
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
D=Path(__file__).resolve().parent
R=D.parent
lab=R.parent/'tide-lab'
sys.path.insert(0,str(lab))
from control import limit
from routing import rank
mpl.rcParams.update({'font.sans-serif':['Microsoft YaHei'],'axes.unicode_minus':False,'font.size':10,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.spines.bottom':False,'text.color':'#17364b','axes.titleweight':'bold','axes.titlecolor':'#17364b'})
modes=['BASE','SPEED','ORDER','FIRST']
colors=['#235785','#cc591d','#008579','#754e9d']
grid=plt.imread(lab/'harbor.pgm')
def load(p): return json.loads(p.read_text(encoding='utf8'))
def save(fig,name):
 fig.tight_layout(rect=(0,.045,1,.95))
 fig.savefig(D/(name+'.png'),dpi=190)
 plt.close(fig)
def write(name,data):
 with (D/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
  w=csv.DictWriter(f,fieldnames=data[0].keys());w.writeheader();w.writerows(data)
summary=[];details=[]
fm,ma=plt.subplots(2,2,figsize=(11,8))
fv,va=plt.subplots(4,3,figsize=(12,8),sharey=True,sharex='col')
totals=[]
with next((R/'FIRST').glob('*.csv')).open(encoding='utf-8-sig') as f:
 runs={r['mode'].upper():r for r in csv.DictReader(f)}
for i,mode in enumerate(modes):
 row=runs[mode]
 p=R/mode/row['batch']
 assert load(p/'summary.json')['success'] and load(p/'experiment.json')['mode']==mode.lower()
 if i>=2:
  order=load(p/'order.json')
  assert not order['errors'] and len(order['ranking'])==6
  for a,b in zip(rank(order['edges']),order['ranking']):
   assert a['order']==b['order'] and math.isclose(a['J'],b['J'])
  assert order['ranking'][0]['order']==row['order']
 ax=ma.flat[i]
 ax.imshow(grid,extent=(-2,14,-2,8),origin='upper',cmap=ListedColormap(['#617887','#f1f5f7']))
 ax.set_xticks([0,3,6,9,12]);ax.set_yticks([0,3,6]);ax.tick_params(length=0)
 parts=[]
 for j in range(3):
  sub=p/f'port_goal{j+1}'
  r,l,v=[load(sub/(n+'.json')) for n in ('result','limits','vision')]
  region=r['target']['region']
  assert region==row['order'][j] and r['pass'] and v['passed'] and r['stop']['continuous_wall_s']>=1
  pts=np.loadtxt(sub/'trajectory.csv',delimiter=',',skiprows=1,usecols=(2,3))
  path=np.linalg.norm(np.diff(pts,axis=0),axis=1).sum()
  assert math.isclose(path,r['path_m'])
  ax.plot(*pts.T,color=colors[i],lw=2)
  assert all(x['adaptive']==(i in [1,3]) for x in l)
  for x in l:
   out=limit(x['v'],x['w'],x['gap'],x['sigma']) if x['adaptive'] else (x['v'],x['w'],'baseline')
   assert out==(x['out_v'],x['out_w'],x['reason'])
  t=np.array([x['t'] for x in l]);t-=t[0]
  a=va[i,j]
  for key,c,lw in [('v','#bcc7cf',2.8),('out_v',colors[i],1.3)]:
   a.plot(t,[x[key] for x in l],color=c,lw=lw)
  a.set_ylim(-.03,.31);a.set_xlim(0,[46,106,110][j]);a.grid(alpha=.18);a.tick_params(length=0)
  if not i:a.set_title(['S → A','A → B','B → C'][j])
  if not j:a.set_ylabel(mode+'\n(m/s)',color=colors[i],weight='bold')
  parts.append([path,r['sim_s'],min(x['gap'] for x in l if x['gap'] is not None)*100,sum(abs(a['out_v']-b['out_v']) for a,b in zip(l,l[1:])),r['xy_error_m']*100,r['yaw_error_deg'],len(l),sum(abs(x['v'])>abs(x['out_v'])+1e-6 for x in l),sum(x['reason']=='uncertainty' for x in l)])
  keys=['里程_m','导航仿真时间_s','最小雷达净距_cm','线速度指令总变差_mps','位置误差_cm','航向误差_deg','指令样本','线速度降幅超过1e-6的样本','定位不确定性限速样本']
  details.append(dict(组别=mode,站点=region,**dict(zip(keys,parts[-1]))))
 for name,x,y in [('S',0,0),('A',7,0),('B',11,6.5),('C',0,5.8)]:
  ax.text(x,y,name,ha='center',va='center',color='white',weight='bold',bbox=dict(boxstyle='circle,pad=.23',fc=colors[i],ec='white'))
 arr=np.array(parts)
 z=arr.sum(axis=0);z[2]=arr[:,2].min();z[4:6]/=3
 assert np.allclose(z[:4],[float(row['path_m']),float(row['nav_sim_s']),100*float(row['min_laser_gap_m']),float(row['linear_total_variation_mps'])],atol=.00006)
 ax.set_title(f'{mode}    {z[0]:.2f} m',loc='left',color=colors[i])
 totals.append(z)
 keys[4:6]=['平均位置误差_cm','平均航向误差_deg']
 summary.append(dict(组别=mode,批次=p.name,顺序=row['order'],通过站数=3,**dict(zip(keys,np.round(z,6)))))
 print(mode,z)
write('四组汇总',summary);write('逐站数据',details)
fm.suptitle('港区巡检  /  四组定位轨迹',fontsize=17,weight='bold')
fm.text(.05,.02,'底图为港区参考栅格，坐标单位为米。彩线来自 map 坐标系下的定位记录，每组各运行一次。')
save(fm,'定位轨迹')
fv.suptitle('各段线速度指令  /  灰线为限速前，彩线为输出',fontsize=16,weight='bold')
fv.text(.04,.02,'横轴为各段指令记录开始后的仿真秒数。两线重合时彩线覆盖灰线。此图没有使用车轮实测速度。')
save(fv,'速度指令')
fig,axes=plt.subplots(1,2,figsize=(10,3.8))
for a,j,title in zip(axes,[1,2],['三段导航仿真耗时（秒）','最小雷达净距（厘米）']):
 vals=np.array(totals)[:,j]
 a.barh(modes,vals,color=colors,height=.55)
 a.invert_yaxis();a.set_title(title,loc='left');a.set_xlim(0,max(vals)*1.26)
 a.set_axisbelow(True);a.grid(axis='x',alpha=.15);a.tick_params(length=0)
 for k,x in enumerate(vals):a.text(x+max(vals)*.02,k,f'{x:.2f}',va='center')
fig.suptitle('第一阶段首轮  /  四组均按 ABC 完成三站核验',weight='bold',fontsize=15)
fig.text(.03,.02,'耗时不含站点视觉核验及预规划。净距按激光点至车心的距离减去 34 cm 包络半径估算。')
save(fig,'耗时与净距')
