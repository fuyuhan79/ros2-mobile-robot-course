import math, csv
from study import out,root,read,rank,cut,cost,pts,front,D
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from matplotlib.patches import FancyBboxPatch,Arc,Rectangle
from matplotlib.colors import ListedColormap
B,G,O,K,F='#315F98','#068579','#CE502C','#183754','#637D97'
mpl.rcParams.update({'font.family':'Microsoft YaHei','font.size':11,'axes.unicode_minus':False,'axes.spines.top':False,'axes.spines.right':False,'axes.edgecolor':'#ccd8df','text.color':K,'xtick.color':F,'ytick.color':K,'axes.labelcolor':K})
def save(n):
 plt.savefig(out/(n+'.png'),bbox_inches='tight',dpi=235,pad_inches=.08);plt.close()
def blank(h):
 f,a=plt.subplots(figsize=(10,h));a.set(xlim=(0,10),ylim=(0,h));a.axis('off');f.subplots_adjust(0,0,1,1);return a
def arrow(p,q,c=B):
 a.annotate('',xy=q,xytext=p,arrowprops=dict(arrowstyle='-|>',color=c,lw=1.7,shrinkA=0,shrinkB=0))
def label(x,y,s,c=K,n=11):a.text(x,y,s,ha='center',va='center',color=c,fontsize=n)
a=blank(4.55)
def box(x,y,name,detail,c=B):
 a.add_patch(FancyBboxPatch((x-1.04,y-.41),2.08,.82,boxstyle='round,pad=.03,rounding_size=.07',facecolor=c+'0C',edgecolor=c,lw=1.4))
 label(x,y+.14,name,c,12);label(x,y-.17,detail,K,9.5)
for x,n,dt in [(1.12,'任务与验收','mission.py'),(3.71,'排序与搜索','routing.py / search.py'),(6.29,'局部跟踪','Nav2 · FollowPath'),(8.88,'平滑与速度仲裁','arbiter + control.py')]:box(x,4,n,dt)
for x in [1.12,3.71,6.29]:arrow((x+1.08,4),(x+1.49,4))
box(8.88,2.23,'仿真底盘','Gazebo · TideScout',G);arrow((8.88,3.55),(8.88,2.68));label(9.44,3.11,'/cmd_vel',B,10)
box(1.12,2.23,'到站视觉核验','tide_vision_v2.py',G);arrow((1.12,2.68),(1.12,3.55),G);label(1.85,3.1,'确认 / 停留',G,10)
box(3.71,.55,'地图定位','AMCL · /amcl_pose',G)
box(6.29,2.23,'控制反馈','里程计 / 局部代价地图',G)
arrow((7.8,2.23),(7.37,2.23),G);arrow((6.29,2.68),(6.29,3.55),G)
a.plot([8.88,8.88,4.96,4.96,2.4],[1.79,1.35,1.35,1.35,1.35],color=G,lw=1.6)
a.plot([2.4,2.4],[1.35,2.23],color=G,lw=1.6);arrow((2.4,2.23),(2.2,2.23),G);label(3.04,1.66,'/camera',G)
a.plot([8.88,8.88],[1.35,.55],color=G,lw=1.6);arrow((8.88,.55),(4.8,.55),G);label(6.83,.87,'/scan、/odom',G)
arrow((3.71,1),(3.71,3.55),G);label(4.37,2.75,'起点位姿',G,10)
a.plot([4.81,4.96,4.96,7.54],[.34,.34,3.19,3.19],color=O,lw=1.3);arrow((7.54,3.19),(7.86,3.56),O)
label(5.56,1.85,'',O);label(5.61,2.98,'协方差',O,9);label(7.1,2.98,'/scan',O,9);arrow((7.54,1.35),(7.54,3.19),O)
save('loop')
f,a=plt.subplots(figsize=(9,3.55));a.axvspan(.25,.55,color='#e5eff9')
a.plot([0,.25,.85,1],[0,0,1,1],lw=3,c=B,label='已解锁，评分下降')
a.plot([0,.55,.55,.85,1],[0,0,.5,1,1],lw=2.2,ls='--',c=G,label='停车后评分回升')
arrow((.47,0),(.535,0),G);arrow((.456,.3433),(.38,.21667),B);a.scatter([.4,.4],[0,.25],c=[G,B],zorder=4)
label(.4,.78,'迟滞带 0.30',B);label(.685,.26,'达到 0.55 后解锁',G)
a.set(xticks=[0,.25,.4,.55,.85,1],ylim=(-.055,1.08),xlabel='可信度评分 q',ylabel='目标速度倍率 k');a.grid(axis='y',alpha=.22);a.legend(frameon=False,loc='upper left',fontsize=9);save('hyst')
f,a=plt.subplots(figsize=(9,1.32));left=0
for i,(cnt,name,col) in enumerate([(9936,'定位不确定性',B),(1567,'障碍物净距',G),(80,'曲率',O)]):
 a.barh(0,cnt,left=left,color=col,height=.42);left+=cnt
 label(1900+i*3900,-.54,f'{name}   {cnt:,}  ·  {cnt/11583:.1%}',col,10.5)
a.set(xlim=(-500,11900),ylim=(-.75,.32));a.axis('off');save('share')
f,a=plt.subplots(figsize=(9,3.25));xx=np.linspace(0,1,201)
for e,col in zip(rank[:3],[G,B,F]):
 a.plot(xx,cost(e,xx),c=col,lw=2.4,label=e['order'])
a.axvline(cut,ls=':',c=O);a.scatter(cut,cost(rank[0],cut),c=O,zorder=3)
a.annotate('两条路线同分  β ≈ 0.618',xy=(cut,31.954),xytext=(.08,32.25),arrowprops=dict(arrowstyle='->',color=O),color=O)
a.set(xlabel='风险权重 β',ylabel='综合代价 J / m',xlim=(0,1));a.grid(alpha=.18);a.legend(ncol=3,loc='upper left',frameon=False);save('cross')
a=blank(4.4)
ox,oy=2.25,.6;h=3.15;dx=h*math.tan(.625);u=.58
a.fill([ox,ox-dx,ox+dx],[oy,oy+h,oy+h],color='#ebf2f8')
for sign in [-1,1]:a.plot([ox,ox+sign*dx],[oy,oy+h],c=B)
a.plot([ox,ox],[oy,4.15],ls='--',c=F);a.plot([ox-dx,ox+dx],[oy+h,oy+h],c=B,lw=2)
a.plot([ox,ox+u*dx],[oy,oy+h],c=O,lw=2);a.scatter([ox,ox+u*dx],[oy,oy+h],c=[B,O],s=48,zorder=3)
a.add_patch(Arc((ox,oy),3.9,3.9,theta1=90,theta2=125.81,color=B,lw=2));a.add_patch(Arc((ox,oy),3.15,3.15,theta1=90-math.degrees(math.atan(u*math.tan(.625))),theta2=90,color=O,lw=2))
label(1.43,2.78,'α',B,15);label(2.58,2.43,'θ',O,14);label(2.25,.24,'相机光心',K);label(1.97,4.15,'光轴',B);label(3.75,4.15,'标志中心',O)
for j,(s,c) in enumerate([('水平视场角  2α = 1.25 rad',K),('焦距  f = W / (2 tan α)',B),('横向偏差  Δx = $\\bar{x}$ − W/2',O),('tan θ = Δx / f = u tan α',K),('车头纠偏  Δψ = −θ',G)]):
 a.text(5.08,3.8-j*.77,s,fontsize=13,color=c,va='center')
save('cam')
f,a=plt.subplots(figsize=(10,5.3))
x,y,vals,nm=zip(*pts)
a.plot(*np.array([p[:2] for p in sorted(front)]).T,ls='--',c=F,lw=1.3)
c=a.scatter(x,y,c=vals,cmap='viridis_r',s=95,edgecolors='white',zorder=3)
offs=[(22,21),(-33,27),(75,-22),(5,10),(10,-6),(-8,-35),(12,0),(68,3),(40,-37),(-54,-22)]
for p,off in zip(pts,offs):
 a.annotate(p[-1],p[:2],xytext=off,textcoords='offset points',fontsize=10,arrowprops=dict(arrowstyle='-',lw=.8,color=F))
a.set(xlim=(131,314),ylim=(2.5,22),xlabel='三段导航仿真时间 / s',ylabel='最小激光净距 / cm');a.grid(alpha=.18);f.colorbar(c,ax=a,label='线速度总变差 TV / (m/s)',pad=.02);save('pareto')

fig,axes=plt.subplots(3,2,figsize=(9,8.65),gridspec_kw={'width_ratios':[1.35,1]})
for (ax,az),(i,j,title) in zip(axes,[(8,2,'普通 A* ②  A → B'),(15,2,'联合首轮  C → A'),(9,3,'改进 A* ②  B → C')]):
 b=D[i]/f'port_goal{j}';p=read(b/'result.json')['preflight_plan'];xy=np.array(p['poses'])
 z=np.array([[float(r[k]) for k in ['map_x','map_y','sim_s']] for r in csv.DictReader((b/'trajectory.csv').open())])
 co=O if i!=9 else G
 end=z[-1,:2] if i!=9 else z[np.argmin(abs(z[:,2]-157.148)),:2]
 for a in [ax,az]:
  a.imshow(Image.open(root/'tide-lab/harbor.pgm'),cmap='Blues_r',extent=(-2,14,-2,8),alpha=.42,interpolation='nearest')
  a.plot(*xy.T,ls='--',color=B,lw=1.7,zorder=4)
  a.plot(*z[:,:2].T,color=co,lw=1.85,zorder=3)
  a.scatter(*end,c=O,s=35,zorder=6,edgecolors='white')
  a.tick_params(labelsize=8);a.set_aspect('equal')
 ax.add_patch(Rectangle(end-1,2,2,ec=O,fc='none',lw=1.5));ax.set_title(title,loc='left',fontsize=11)
 az.set(xlim=(end[0]-1,end[0]+1),ylim=(end[1]-1,end[1]+1))
 az.scatter(*xy.T,c=p['costs'],cmap='YlOrRd',vmin=0,vmax=252,s=30,marker='s',alpha=.92,zorder=2)
 az.set_title(('中止位置' if i!=9 else '净距 3.90 cm')+'   /   2 m × 2 m',fontsize=10)
fig.tight_layout(h_pad=.95,w_pad=.2);save('insets')

