# 在 tidescout 目录下运行 py -3 -B TideScout汇总/分析.py  •  Python 3.10+, matplotlib, pillow
from pathlib import Path
import sys,csv,json,base64,html,hashlib,zipfile
from collections import Counter
out=Path(__file__).resolve().parent
root=out.parent
d=root/'TideScout实验数据'
sys.path.insert(0,str(root/'tide-lab'))
from compare import collect
from routing import rank
read=lambda p:json.loads(p.read_text(encoding='utf8'))
tables={}
def save(name,head,data):
 tables[name]=[head.split(),*data]
 with (out/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:csv.writer(f).writerows(tables[name])
R=sorted([collect(p.parent) for p in d.glob('*/*/experiment.json')],key=lambda r:r['started'])
labels='基准 自适应调速 优化排序 调速＋排序 跟踪① 跟踪② 普通A*① 改进A*① 普通A*② 改进A*② 普通A*③ 视觉V1 视觉V2 短时灰屏 持续灰屏 联合首轮 联合改进'.split()
assert [r['batch'].split('-',1)[1] for r in R]=='7q3dwxzr edkmxyx5 uevr2r7s n2bou1bt a_6o6juw z9erfec5 tx5rmx8c d1g6wik6 ffhzfehu tbc5r0d6 hvcz6tnc 7zk398t1 wi1vyl4e xe6h_cmf a04hzof2 7qg9a2vj y9jexvl6'.split()
snap=0
for f in d.glob('*/*comparison*.csv'):
 for a in csv.DictReader(f.open(encoding='utf-8-sig')):
  r=next(x for x in R if x['batch']==a['batch'])
  for k,v in a.items():
   assert str(r[k])==v or (k=='limit_counts' and json.loads(v)==json.loads(r[k])),(k,v,r[k])
  snap+=1
logs={};lg=[]
for i,pat in [(8,'plain_2'),(9,'astar_2'),(10,'plain_3'),(15,'all_2'),(16,'all_margin')]:
 p,=d.glob('*/'+pat+'*.log')
 s=p.read_text(encoding='utf8',errors='replace')
 seq=s.split('Received a goal')[1:]
 logs[i]=[x.count('collision ahead') for x in seq]
 for j,x in enumerate(seq):
  lg.append([labels[i],R[i]['order'][j],logs[i][j],x.count('Controller patience exceeded'),x.count('Reached the goal'),p.name])
save('05导航日志','实验 目标 碰撞预警条数 控制器耐心耗尽次数 到达次数 文件',lg)
M=[];S=[];V=[];O=[];P=[];L=[];D=[]
def vision(p,label):
 for filename in ['vision.json','retry.json']:
  if not (p/filename).exists():continue
  v=read(p/filename);fr=v['frames'];last=fr[-1]
  V.append([label,v.get('expected','A'),filename,len(fr),*(sum(f.get('state')==k for f in fr) for k in ['stale','no_panel','offset','retry','confirm']),last.get('streak'),last.get('offset'),last.get('confidence'),v.get('delta_rad'),v.get('spin_ok'),v['passed'],str(p.relative_to(d))])
for i,(label,r) in enumerate(zip(labels,R)):
 a=d/r['mode'].upper()/r['batch'];D.append(a)
 status='完成' if r['status']=='PASS' else ('预期停车' if i==14 else '视觉未通过' if i==11 else '导航中止')
 M.append([label,r['mode'],r['order'],status,r['confirmed'],r['nav_sim_s'],r['path_m'],r['min_laser_gap_m'],r['linear_total_variation_mps'],sum(logs[i]) if i in logs else '',r['wall_total_s'],r['predicted_J'],r['batch'],r['planner'],r['fault'],r['status']])
 if (a/'order.json').exists():
  obj=read(a/'order.json')
  for n,(x,y) in enumerate(zip(obj['ranking'],rank(obj['edges'])),1):
   assert x['order']==y['order'] and abs(x['J']-y['J'])<1e-8
   O.append([label,n,x['order'],x['length_m'],x['turn_rad'],x['risk_m'],x['J']])
 l=[]
 for j,b in enumerate(sorted(a.glob('port_goal*'))):
  t=read(b/'result.json');pl=t.get('preflight_plan') or {};q=read(b/'limits.json');l+=q
  S.append([label,j+1,t['target']['region'],t['pass'],t.get('sim_s'),t.get('path_m'),pl.get('length_m'),max(pl.get('costs') or [None]),min(z['gap'] for z in q if z['gap']!=None),t.get('xy_error_m'),t.get('yaw_error_deg'),logs[i][j] if i in logs else '',str(b.relative_to(d))])
  if i>=11:vision(b,label)
 L.append(l)
 c=Counter(z['reason'] for z in l if abs(z['v'])>abs(z['out_v'])+1e-6)
 P.append([label,len(l),sum(z['adaptive'] for z in l),sum(abs(z['v'])>1e-6 for z in l),sum(c.values()),*[c[k] for k in ['uncertainty','clearance','curvature','localization_stop','missing']]])
vision(next(d.glob('VISION_CORRECTION/check-*')),'A单点纠偏')
save('01任务汇总','实验 模式 顺序 结果 确认站数 全程仿真秒 全程米 已行段最小净距米 已行段TV米每秒 预警条数 任务墙钟秒 预测J 批次 规划器 故障模式 原始状态',M)
save('02分段明细','实验 段号 目标 到达 仿真秒 已行米 规划米 规划峰值代价 净距米 位置误差米 朝向误差度 预警条数 来源',S)
save('03调速统计','实验 采样数 自适应开启样本 非零请求 降速样本 定位不确定性 净距 曲率 定位停止 信息缺失',P)
save('04候选排序','实验 排名 顺序 预测长度米 转向弧度 风险积分米 预测J',O)
save('06视觉确认','实验 目标 文件 帧数 过期 无标志 偏离 重试 确认 末帧连续数 末帧偏移 末帧置信度 纠偏指令弧度 旋转成功 含重试最终通过 来源',V)
print(snap,len(S),len(V),P[1],P[-1],Counter(m[3] for m in M))
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
import numpy as np
mpl.rcParams.update({'font.family':'Microsoft YaHei','font.size':11,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,'axes.edgecolor':'#ccd8df','text.color':'#173654','xtick.color':'#526880','ytick.color':'#173654','ytick.major.size':0})
blue,green,orange,grey='#315F98','#068579','#D35D35','#8699B1'
pics=[]
def finish(f,name,title):
 f.suptitle(title,x=.025,ha='left',fontsize=16,weight='bold',y=.98)
 f.tight_layout(rect=(.012,.02,.99,.94),w_pad=2,h_pad=2.5)
 p=out/(name+'.png');f.savefig(p,dpi=210);pics.append(p);plt.close(f)
def bars(ax,names,values,colors,title,digits=2):
 ax.barh(range(len(values)),values,color=colors,height=.57)
 ax.set_yticks(range(len(values)),names);ax.invert_yaxis();ax.set_xlim(0,max(values)*1.29)
 ax.set_title(title,loc='left',pad=12,fontsize=12)
 ax.set_axisbelow(True);ax.grid(axis='x',color='#e2eaf0')
 for j,v in enumerate(values):ax.text(v+max(values)*.025,j,f'{v:.{digits}f}',va='center',size=10)
ids=[i for i,m in enumerate(M) if m[3]=='完成']
f,ax=plt.subplots(1,3,figsize=(13,5.8))
for j,(k,t) in enumerate([(5,'仿真导航时间（秒）'),(7,'最小激光净距（厘米）'),(8,'线速度总变差（米/秒）')]):
 bars(ax[j],[labels[i] if j==0 else '' for i in ids],[M[i][k]*(100 if k==7 else 1) for i in ids],[green if i==16 else blue if i==0 else grey for i in ids],t)
finish(f,'图1_任务表现','完成三站的 10 次任务  /  联合改进的净距最大，耗时也最长')
f,ax=plt.subplots(2,1,figsize=(11,5.7))
for a,i in zip(ax,[1,16]):
 l=L[i];x=[q['t']-l[0]['t'] for q in l]
 for key,c,name in [('v',grey,'请求速度'),('out_v',green,'输出速度')]:
  a.plot(x,[z[key] if n==0 or x[n]-x[n-1]<1 else np.nan for n,z in enumerate(l)],lw=1.1,color=c,label=name)
 a.set_title(f'{labels[i]}   ·   非零请求中 {P[i][4]/P[i][3]:.1%} 被限速',loc='left',size=11)
 a.set_ylabel('米/秒');a.set_xlim(0,max(x));a.grid(color='#e2eaf0');a.legend(loc='lower right',ncol=2,fontsize=9)
ax[1].set_xlabel('相对仿真时间（秒，含站间等待）')
finish(f,'图2_自适应调速','自适应调速  /  请求与输出线速度')
f,ax=plt.subplots(1,2,figsize=(11,4.5))
for a,group in zip(ax,[O[:6],O[-6:]]):
 bars(a,[r[2] for r in group],[r[-1] for r in group],[green]+[grey]*5,group[0][0]+'  ·  预测综合代价 J',3)
finish(f,'图3_顺序优化','巡检顺序  /  两次规划中六种候选顺序的排名')
f,ax=plt.subplots(2,2,figsize=(11,7.6))
for a,i,j,title in zip(ax.flat,[8,9,15,16],[2]*4,['普通 A* ②   ·   A → B','改进 A* ②   ·   A → B','联合首轮   ·   C → A','联合改进   ·   C → A']):
 b=D[i]/'port_goal2';r=read(b/'result.json');p=r['preflight_plan']
 a.imshow(Image.open(root/'tide-lab/harbor.pgm'),cmap='Blues_r',extent=(-2,14,-2,8),alpha=.45)
 xy=np.array(p['poses'])[:,:2];a.plot(*xy.T,'--',color=blue,lw=2.4)
 z=np.array([[float(u['map_x']),float(u['map_y'])] for u in csv.DictReader((b/'trajectory.csv').open())])
 c=green if r['pass'] else orange
 a.plot(*z.T,color=c,lw=1.8);a.scatter(*z[-1],color=c,s=62,marker='o' if r['pass'] else 'X',zorder=4)
 a.scatter(*xy[-1],s=150,edgecolors=blue,facecolors='none',zorder=5)
 a.set_title(title+f"    峰值代价 {max(p['costs'])}",fontsize=11,loc='left');a.set_xticks([]);a.set_yticks([])
finish(f,'图4_路径规划','关键路段  /  蓝虚线为规划，绿线为到达，橙线为中止，圆圈为目标')
f,ax=plt.subplots(1,3,figsize=(12,4))
for a,(i,j,t) in zip(ax,[(12,2,'正常 V2 · B 站纠偏'),(13,1,'短时灰屏 · A 站恢复'),(14,1,'持续灰屏 · A 站停车')]):
 b=D[i]/f'port_goal{j}';v=read(b/'vision.json')['frames']
 if (b/'retry.json').exists():a.axvline(len(v)+.5,color=orange,ls='--');v+=read(b/'retry.json')['frames']
 if i!=12:a.axvspan(.5,10.5 if i==13 else 62.5,color='#dce3e9')
 a.plot(range(1,len(v)+1),[z['streak'] for z in v],color=green,lw=2,marker='o',ms=3)
 a.axhline(5,color=blue,ls=':');a.set_ylim(-.35,5.5);a.set_title(t,fontsize=11);a.xaxis.set_major_locator(mpl.ticker.MaxNLocator(integer=True));a.set_xlabel('观测序号');a.set_xlim(.5,len(v)+.5)
ax[0].set_ylabel('连续确认帧数')
finish(f,'图5_视觉核验','视觉核验  /  连续五帧确认后放行，灰色区域为灰屏，橙线为纠偏')
page="""<!doctype html><html lang=zh-CN><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>TideScout 港区巡检实验</title>
<style>body{margin:0;background:#edf3f6;color:#19364d;font:16px/1.8 'Microsoft YaHei',sans-serif}main{max-width:1130px;margin:auto}header,section{padding:3%;background:white;margin:18px 0;border-radius:12px}header{background:#12344c;color:white}small{letter-spacing:2px;color:#88e5d2}h1,h2{line-height:1.4}h2{font-size:22px}b{color:#04766c}header div{display:flex;gap:3%;flex-wrap:wrap}strong{font-size:22px;color:#94edda}img{width:100%}article{overflow:auto}table{border-collapse:collapse;width:100%;white-space:nowrap;font-size:14px;text-align:right;font-variant-numeric:tabular-nums}td,th{padding:7px 10px;border-bottom:1px solid #e1e8ed}th{background:#274c68;color:white}td:first-child,th:first-child{text-align:left}tr:nth-child(even){background:#f3f7fa}tr:hover{background:#dbf5ed}summary{cursor:pointer;color:#036f69;padding:10px;font-weight:bold}details{margin:8px 0;border:1px solid #dfe8ee}button{padding:7px 14px;margin:4px;background:#eef4f7;border:none;cursor:pointer;color:#173654}button.active{color:white;background:#04766c}footer{font-size:14px;color:#536778} @media print{body{background:white}section{break-inside:avoid;padding:0}header{color:black;background:white}button{display:none}table{font-size:10px}td,th{padding:3px}th{color:black}}</style>
<main><header><small>TIDESCOUT　 /　 港区巡检　　2026.12.17</small><h1>四项算法联合完成巡检，导航耗时接近基准的两倍</h1>
<div><span>巡检顺序　<strong>C → A → B</strong></span><span>最小激光净距　<strong>20.74 cm</strong></span><span>导航仿真时间　<strong>299.50 s</strong></span><span>碰撞预警　<strong>0 条</strong></span></div>
<p>共 17 次任务与 1 次单点纠偏。10 次完成三站，5 次导航中止，1 次视觉未通过，1 次在持续灰屏下按预期停车。实验条件不同，分组解读更有意义。</p></header>"""
def section(title,info,k):
 global page
 page+='<section><h2>'+title+'</h2>'+info+'<img alt="'+title+'" src="data:image/png;base64,'+base64.b64encode(pics[k].read_bytes()).decode()+'"></section>'
section('01　联合方案多走了 0.99 米，多用了 145.37 秒','''<p>基准组按 ABC 行驶 28.42 米，用时 154.13 秒。联合改进组按 CAB 行驶 29.41 米，最小激光净距从 15.36 增至 20.74 厘米（+35.1%）。线速度总变差从 2.41 升至 2.71 米/秒（+12.4%），没有显示出全程更平滑的优势。</p>
<p>两组同时改变了路径、顺序、调速与视觉核验。以下对照分别说明各项机制。联合改进只完成一次，零预警限于该次导航日志。</p>''',0)
section('02　自适应调速增加了最小净距，也拖慢了巡检','''<p>单独启用调速后，路径只增加 0.19 米，净距增加 3.24 厘米（+21.1%），耗时却增加 94.17 秒（+61.1%），线速度总变差上升 15.7%。同样按 ABC 行驶的调速＋排序组净距为 15.95 厘米，只比基准高 0.59 厘米，净距收益存在波动。</p>
<p>联合改进中，11,913 个非零请求有 11,583 个被降速。其中定位不确定性占 9,936 个，净距占 1,567 个，曲率占 80 个。<b>后续优先检查定位不确定性限速曲线</b>，尤其是开阔路段。采样次数不能直接换算为独立减速事件或耗时贡献。</p>''',1)
section('03　排序更偏向低风险路线','''<p>单独启用排序时仍选 ABC，实际比基准多走 0.17 米、多用 2.66 秒，没有观察到提速。联合改进中，CAB 的预测代价比 ABC 低 0.274（0.85%）。预测长度多 0.37 米，风险积分从 1.734 降至 0.232 米，下降 86.6%。最短候选 CBA 长 28.39 米，转向较多，综合排名第三。</p>
<p>J = 路径长度 + 0.18 × 累计转角 + 0.8 × 风险积分。风险积分按栅格代价和路径长度计算，不能解释为碰撞概率。两张图分别使用当次规划结果，联合组的 ABC 仅为候选，没有实际跑过该对照。</p>''',2)
section('04　改进 A* 提高了本场景的通行能力','''<p>普通 A* 三次均在 A→B 中止，实际只前进 2.33～2.50 米。改进 A* 加入栅格代价和转向惩罚后，两次都完成三站，平均 28.50 米、143.10 秒。第二次在 B→C 仍出现 48 条预警，全程最小净距仅 3.90 厘米。普通组没有完整行程，无法比较全程平均耗时。</p>
<p><b>联合复测的关键变化是限制高代价栅格。</b>在相同 CAB 顺序下，将增强搜索的可通行条件从小于 253 收紧到小于 140，C→A 规划长度从 10.16 增至 12.96 米，峰值代价从 164 降至 134。首轮行驶 4.06 米后中止，复测绕行 13.00 米到达。该段碰撞预警由 21 条降为 0 条。预警条数不代表实际碰撞次数。</p>''',3)
section('05　视觉确认能纠偏、等待恢复，也能阻止误放行','''<p>V1 在 A 站连续 58 帧未通过。V2 按最大连通区域识别，单点测试中下发 −0.16 弧度纠偏后，归一化偏移从 +0.285 变为 −0.143。正常巡检 B 站纠偏后从 +0.284 降至 −0.025，连续五帧确认，完成全程。</p>
<p>短时灰屏在 A 站注入 10 帧灰图，恢复后连续 5 帧确认并继续巡检。持续灰屏下 62 帧均未识别，未下发 B 目标，符合保护预期。联合改进的 C、A、B 末帧置信度分别为 0.931、0.964、0.998，均无需纠偏。灰屏为程序内部注入，未覆盖真实相机断流。</p>''',4)
def tab(rows):
 s='<article><table>'
 for j,row in enumerate(rows):
  tag='td' if j else 'th'
  s+='<tr>'+''.join('<'+tag+'>'+html.escape('—' if v in [None,''] else f'{v:.4f}'.rstrip('0').rstrip('.') if isinstance(v,float) else str(v))+'</'+tag+'>' for v in row)+'</tr>'
 return s+'</table></article>'
page+='<section><h2>06　逐次实验记录</h2><p>按启动时间排列。下表净距与总变差仅显示完整任务，未完成段的数据保留在明细中。预警栏空缺表示未取得对应日志。</p>'
for x in ['全部','完成','导航中止','视觉未通过','预期停车']:page+=f'<button onclick="pick(this)">{x}</button>'
page+=tab(['实验 顺序 结果 确认站数 仿真秒 路程/m 净距/cm TV/(m/s) 预警/条'.split()]+[[m[0],*m[2:7],round(m[7]*100,2) if m[3]=='完成' else None,m[8] if m[3]=='完成' else None,m[9]] for m in M])
page+='<p>以下表格可展开并横向滚动，配套 CSV 保留原始精度。</p>'
for name,rows in tables.items():page+='<details><summary>'+name+'　·　'+str(len(rows)-1)+' 条</summary>'+tab(rows)+'</details>'
page+="""<footer>数据来自 TideScout实验数据，按批次去重并用 compare.py 重算。仿真秒为各导航段之和，墙钟秒包含等待和视觉流程。TV 为各段相邻输出线速度差的绝对值之和，不跨站累加差值，受任务时长影响。仅有 5 份导航日志。跟踪组使用 FollowPath，基准组使用 NavigateToPose。视觉表中的初次文件可包含重试后的最终结果。单点测试单列。图中定位轨迹叠加静态地图，峰值代价取自规划时刻。</footer></section></main>
<script>function pick(b){document.querySelectorAll('button').forEach(x=>x.classList.toggle('active',x===b));Array.from(document.querySelector('table').rows).slice(1).forEach(r=>r.hidden=b.innerText!='全部'&&r.cells[2].innerText!=b.innerText)}pick(document.querySelector('button'))</script></html>"""
(out/'巡检实验分析.html').write_text(page,encoding='utf8')
save('07原始文件索引','相对路径 字节数 SHA256',[[str(p.relative_to(d)),p.stat().st_size,hashlib.sha256(p.read_bytes()).hexdigest()] for p in sorted(d.rglob('*')) if p.is_file()])
with zipfile.ZipFile(root/'TideScout实验分析.zip','w',zipfile.ZIP_DEFLATED) as z:
 for p in out.iterdir():
  if p.is_file():z.write(p,p.name)
with zipfile.ZipFile(root/'TideScout实验分析.zip') as z:assert z.testzip() is None;print(z.namelist())

