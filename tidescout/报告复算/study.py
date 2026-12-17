from pathlib import Path
from collections import Counter
from statistics import mean
import csv,math,json
out=Path(__file__).resolve().parent
root=out.parent
def read(f):return json.loads(f.read_text(encoding='utf-8'))
rows=list(csv.DictReader((root/'TideScout汇总/01任务汇总.csv').open(encoding='utf-8-sig')))
D=[root/'TideScout实验数据'/r['模式'].upper()/r['批次'] for r in rows]
def limits(i):return [read(f) for f in sorted(D[i].glob('port_goal*/limits.json'))]
def reduced(x):return abs(x['v'])>abs(x['out_v'])+1e-6
def write(name,head,body):
 with (out/(name+'.csv')).open('w',encoding='utf-8-sig',newline='') as f:
  w=csv.writer(f);w.writerow(head.split());w.writerows(body)
tv=[]
for i,r in enumerate(rows):
 if r['结果']!='完成':continue
 L=limits(i)
 z=sum(abs(x['out_v']-y['out_v']) for l in L for x,y in zip(l,l[1:]))
 assert abs(z-float(r['已行段TV米每秒']))<.00001
 time=float(r['全程仿真秒']);distance=float(r['全程米'])
 tv.append([r['实验'],sum(map(len,L)),z,z/time,z/distance])
write('速度变化量','试验 采样数 TV TV每秒 TV每米',tv)
print(tv[:4],tv[-1])
ls=[x for l in limits(16) for x in l]
print(Counter(x['reason'] for x in ls if reduced(x)))
openroad=[x for x in ls if x['v']>.01 and x['gap']!=None and x['gap']>=.52 and abs(x['w'])<=.05]
ol=[x for x in openroad if x['reason']=='uncertainty' and reduced(x)]
print(len(openroad),len(ol),mean(x['v'] for x in ol),mean(x['out_v'] for x in ol))
q=read(D[-1]/'order.json');edges=q['edges'];rank=q['ranking']
keys=['length_m','turn_rad','risk_m','J']
write('有向边','边 L T R J',[[k,*[e[u] for u in keys]] for k,e in edges.items()])
for e in rank:
 s='S'+e['order']
 for k in keys:assert abs(sum(edges[s[j:j+2]][k] for j in range(3))-e[k])<1e-7
def cost(e,b):return e['length_m']+.18*e['turn_rad']+b*e['risk_m']
c,b=rank[:2];cut=(cost(c,0)-cost(b,0))/(b['risk_m']-c['risk_m'])
for x in (0,.6,cut,.8):print(x,sorted((round(cost(e,x),5),e['order']) for e in rank)[:3])
write('风险权重','权重 '+' '.join(e['order'] for e in rank),[[x,*[cost(e,x) for e in rank]] for x in sorted([i/100 for i in range(101)]+[cut])])
soft=[]
for i in [15,16]:
 p=read(D[i]/'port_goal2/result.json')['preflight_plan']
 s=sum(1.8*math.dist(u,v)*v_cost/252 for u,v,v_cost in zip(p['poses'],p['poses'][1:],p['costs'][1:]))
 soft.append([rows[i]['实验'],p['length_m'],s,max(p['costs']),sum(v>=140 for v in p['costs'])])
print(soft)
write('路径软代价','试验 记录长度 按相邻点复算软代价 峰值 至少140的点数',soft)
pts=[(float(r['全程仿真秒']),100*float(r['已行段最小净距米']),float(r['已行段TV米每秒']),r['实验']) for r in rows if r['结果']=='完成']
front=[p for p in pts if not any((q[0]<=p[0] and q[1]>=p[1] and q[:2]!=p[:2]) for q in pts)]
print([p[-1] for p in sorted(front)])
write('时间净距','仿真秒 净距厘米 TV 试验 二维非支配',[(*p,p in front) for p in pts])

