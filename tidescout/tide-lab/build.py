"""Generate the reference grid, world and RViz model from one layout (metres)."""
from pathlib import Path
import xml.etree.ElementTree as E
import json, math
import numpy as np
D=Path(__file__).resolve().parent
def add(parent,tag,value=None,**attrs):
    obj=E.SubElement(parent,tag,attrs)
    if value is not None:
        obj.text=' '.join(map(str,value)) if isinstance(value,(tuple,list)) else str(value)
    return obj
def save(root,name):
    E.indent(root)
    E.ElementTree(root).write(D/name,encoding='utf-8',xml_declaration=True)
def rgba(color):
    return [round(k/255,4) for k in bytes.fromhex(color)]+[1]
def part(link,pos,size,color,solid=False,roll=0,bright=False):
    for tag in ['visual','collision'] if solid else ['visual']:
        p=add(link,tag,name=tag+str(len(link)))
        add(p,'pose',(*pos,roll,0,0))
        g=add(p,'geometry')
        if len(size)==3:
            add(add(g,'box'),'size',size)
        else:
            c=add(g,'cylinder' if len(size)==2 else 'sphere')
            add(c,'radius',size[0])
            if len(size)==2: add(c,'length',size[1])
        if tag=='visual':
            m=add(p,'material')
            for key in ['ambient','diffuse']+(['emissive'] if bright else []):
                add(m,key,rgba(color))
world=E.Element('sdf',version='1.9')
w=add(world,'world',name='harbor')
for key,filename in zip(['Physics','UserCommands','SceneBroadcaster','Sensors'],['physics','user-commands','scene-broadcaster','sensors']):
    plug=add(w,'plugin',name='ignition::gazebo::systems::'+key,filename='ignition-gazebo-'+filename+'-system')
    if key=='Sensors': add(plug,'render_engine','ogre2')
scene=add(w,'scene')
add(scene,'ambient','.68 .71 .74 1')
add(scene,'background','.48 .65 .73 1')
add(scene,'shadows','false')
sun=add(w,'light',name='sun',type='directional')
add(sun,'direction','-.4 .2 -1')
add(sun,'diffuse','.55 .55 .55 1')
model=add(w,'model',name='quay')
add(model,'static','true')
q=add(model,'link',name='yard')
part(q,(6,3,-.05),(16,10,.1),'839398',True)
Y,X=np.mgrid[:200,:320]*.05-1.975
grid=np.full(X.shape,254,np.uint8)
navy='19384a'
gold='ffc445'
white='e8f2ee'
teal='139b9a'
def block(x,y,a,b,h,color):
    grid[(abs(X-x)<a/2)&(abs(Y-y)<b/2)]=0
    part(q,(x,y,h/2),(a,b,h),color,True)
for x,y,a,b in [(6,-1.9,16,.2),(6,7.9,16,.2),(-1.9,3,.2,9.6),(13.9,3,.2,9.6)]:
    block(x,y,a,b,.96,navy)
    part(q,(x,y,.97),(a,b,.02),gold)
for x,y,a,b,c in [(3.1,1.65,3.8,1.3,'9a5841'),(8.95,.5,1.3,3,'30536c'),
                  (6.55,4.7,1.5,3.8,'486966'),(11.8,3.5,2.4,1.3,'99533b'),(3.35,6.9,2.7,1.1,'345469')]:
    block(x,y,a,b,1.12,c)
    for i in np.arange(-a/2+.1,a/2,.24):
        part(q,(x+round(i,3),y,1.14),(.05,b,.04),navy)
    for s in [-1,1]:
        part(q,(x+s*(a/2-.045),y,.57),(.09,b+.008,1.14),gold)
for x,y,r in [(.2,3.65,.7),(3.3,4.25,.85),(9.25,4.75,.6),(12,-.25,.75)]:
    grid[(X-x)**2+(Y-y)**2<r*r]=0
    part(q,(x,y,.64),(r,1.28),'c1d0cf',True)
    for z in [.12,1.19]: part(q,(x,y,z),(r+.009,.1),teal)
    part(q,(x,y,1.31),(.19,.06),navy)
for i in range(15): part(q,(i*.45,0,.002),(.25,.038,.003),white)
goals=[]
for i,(x,y,yaw,px,py,c) in enumerate([(7,0,0,8.26,0,'ff1818'),(11,6.5,math.pi/2,11,7.76,'15ff25'),(0,5.8,math.pi,-1.76,5.8,'183aff')]):
    goals.append(dict(number=i+1,region='ABC'[i],map_x_m=float(x),map_y_m=float(y),yaw_rad=float(yaw),wall_timeout_s=480,channel=i))
    part(q,(px,py,.49),(1.15,.05,.9) if i==1 else (.05,1.15,.9),c,bright=True)
    for s in [-1,1]:
        part(q,(x+s*.51,y,.004),(.04,1.06,.004),c)
        part(q,(x,y+s*.51,.004),(.98,.04,.004),c)
(D/'goals.json').write_text(json.dumps(goals,indent=2))
(D/'harbor.pgm').write_bytes(b'P5\n320 200\n255\n'+grid[::-1].tobytes())
(D/'harbor.yaml').write_text('image: harbor.pgm\nmode: trinary\nresolution: 0.05\norigin: [-2.0, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
car=E.Element('sdf',version='1.9')
m=add(car,'model',name='TideScout')
add(m,'pose','0 0 .002 0 0 0')
def link(name,pos,mass,moi,z=0):
    l=add(m,'link',name=name)
    add(l,'pose',(*pos,0,0,0))
    inert=add(l,'inertial')
    add(inert,'pose',(0,0,z,0,0,0))
    add(inert,'mass',mass)
    inertia=add(inert,'inertia')
    for axis,v in zip(['ixx','iyy','izz','ixy','ixz','iyz'],[*moi,0,0,0]): add(inertia,axis,v)
    return l
base=link('base_footprint',(0,0,0),7,(.075,.13,.18),.128)
part(base,(0,0,.119),(.46,.31,.105),navy,True)
part(base,(-.015,0,.191),(.37,.282,.055),teal)
part(base,(-.035,0,.224),(.29,.25,.015),white)
for s in [-1,1]:
    part(base,(.224*s,0,.118),(.03,.33,.055),gold)
    part(base,(.212,.103*s,.175),(.02,.06,.036),'c4ffff',bright=True)
    part(base,(-.06,s*.145,.189),(.14,.01,.03),gold)
    for j in range(3): part(base,(.035+j*.024,s*.145,.193),(.012,.01,.036),navy)
part(base,(-.055,0,.267),(.037,.073),navy)
for z,r,h,c in [(.307,.065,.025,gold),(.336,.059,.033,'162632'),(.356,.061,.009,teal)]:
    part(base,(-.055,0,z),(r,h),c)
part(base,(.181,0,.224),(.072,.116,.076),navy)
part(base,(.222,0,.224),(.016,.075,.047),'091621')
part(base,(.232,0,.224),(.005,.035,.033),'59c9dd')
for s,name in [(1,'left'),(-1,'right')]:
    wheel=link(name,(0,s*.19,.085),.5,(.0011,.00181,.0011))
    for dy,r,h,c in [(0,.085,.05,'162532'),(.026,.059,.008,white),(.032,.045,.009,teal),(.039,.019,.01,gold)]:
        part(wheel,(0,s*dy,0),(r,h),c,dy==0,math.pi/2)
    j=add(m,'joint',name=name+'_axle',type='revolute')
    add(j,'parent','base_footprint');add(j,'child',name)
    add(add(j,'axis'),'xyz','0 1 0')
    ball=link('ball_'+name,(s*.178,0,.035),.1,(.000049,)*3)
    part(ball,(0,0,0),(.035,),navy,True)
    j=add(m,'joint',name='socket_'+name,type='ball')
    add(j,'parent','base_footprint');add(j,'child','ball_'+name)
for name,kind,topic,pose in [('base_scan','gpu_lidar','lidar','-.055 0 .337 0 0 0'),('camera_link','camera','camera','.24 0 .224 0 0 0')]:
    sensor=add(base,'sensor',name=name,type=kind)
    for key,val in [('topic',topic),('pose',pose),('ignition_frame_id',name),('update_rate',10),('always_on','true')]: add(sensor,key,val)
    sensor.append(E.fromstring('<ray><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>0</min_angle><max_angle>6.283185307</max_angle></horizontal></scan><range><min>0.12</min><max>10</max><resolution>0.01</resolution></range></ray>' if topic=='lidar' else '<camera><horizontal_fov>1.25</horizontal_fov><image><width>320</width><height>240</height><format>R8G8B8</format></image><clip><near>0.04</near><far>16</far></clip></camera>'))
drive=add(m,'plugin',name='ignition::gazebo::systems::DiffDrive',filename='ignition-gazebo-diff-drive-system')
for k,v in dict(left_joint='left_axle',right_joint='right_axle',wheel_separation=.38,wheel_radius=.085,topic='/cmd_vel',odom_topic='/odom',tf_topic='/tf',frame_id='odom',child_frame_id='base_footprint',max_linear_acceleration=1,min_linear_acceleration=-1,max_angular_acceleration=2,min_angular_acceleration=-2,odom_publish_frequency=40).items(): add(drive,k,v)
w.append(m)
save(world,'harbor.sdf')
save(car,'scout.sdf')
u=E.Element('robot',name='TideScout')
def origin(el,p):
    a=p.split()
    add(el,'origin',xyz=' '.join(a[:3]),rpy=' '.join(a[3:]))
for l in m.findall('link')+base.findall('sensor'):
    n=l.get('name')
    target=add(u,'link',name=n)
    if l!=base:
        j=add(u,'joint',name='mount_'+n,type='fixed')
        add(j,'parent',link='base_footprint');add(j,'child',link=n)
        origin(j,l.findtext('pose'))
    for v in l.findall('visual'):
        t=add(target,'visual')
        origin(t,v.findtext('pose'))
        g=v.find('geometry')[0]
        add(add(t,'geometry'),g.tag,**{a.tag:a.text for a in g})
        add(add(t,'material',name=n+v.get('name')),'color',rgba=v.findtext('material/diffuse'))
save(u,'scout.urdf')
