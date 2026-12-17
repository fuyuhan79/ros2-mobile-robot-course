"""Orthographic CAD preview, computed from the SDF visuals."""
from pathlib import Path
import numpy as np, xml.etree.ElementTree as E
from PIL import Image,ImageDraw,ImageFont
from checks import paths
D=Path(__file__).resolve().parent
im=Image.new('RGB',(1600,865),'#edf3f4')
draw=ImageDraw.Draw(im)
dark='#123449'
def label(x,y,s,size,c=dark,bold=False):
    f='C:/Windows/Fonts/msyh'+('bd' if bold else '')+'.ttc'
    if not Path(f).is_file(): f='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    draw.text((x,y),s,font=ImageFont.truetype(f,size),fill=c,anchor='lm')
draw.rectangle((0,0,1600,123),fill=dark)
label(46,60,'TideScout    /    港区巡检车',43,'white',True)
label(1090,62,'ROS 2     +     GAZEBO     /     设计预览',23,'#80e6d7',True)
draw.rounded_rectangle((998,162,1555,750),22,'white')
world=E.parse(D/'harbor.sdf')
def geom(l):
    off=np.fromstring(l.findtext('pose','0 0 0'),sep=' ')[:3]
    for v in l.findall('visual'):
        p=np.fromstring(v.findtext('pose'),sep=' ')
        g=v.find('geometry')[0]
        col=np.fromstring(v.findtext('material/diffuse'),sep=' ')[:3]*255
        r=float(g.findtext('radius','0'))
        h=float(g.findtext('length',str(2*r)))
        size=np.fromstring(g.findtext('size',f'{2*r} {2*r} {h}'),sep=' ')
        yield p[:3]+off,g.tag,size,col,p[3]!=0
def pt(x,y): return (48+57*(x+2),168+57*(8-y))
for (x,y,z),kind,(a,b,h),col,_ in sorted(geom(world.find(".//model[@name='quay']/link")),key=lambda g:g[0][2]+g[2][2]/2):
    shape=draw.rectangle if kind=='box' else draw.ellipse
    shape([pt(x-a/2,y+b/2),pt(x+a/2,y-b/2)],fill=tuple(col.round().astype(int)))
for p in paths():
    pts=[pt(*v) for v in p]
    draw.line(pts,'#17384c',8,joint='curve')
    draw.line(pts,'#f6fafb',4,joint='curve')
    for a,b in zip(pts,pts[1:]):
        v=np.subtract(b,a)
        if np.linalg.norm(v)<70: continue
        c=a+.56*v
        v=v/np.linalg.norm(v)
        t=np.array([-v[1],v[0]])
        draw.polygon([tuple(c+11*v),tuple(c-8*v+8*t),tuple(c-8*v-8*t)],'white')
for x,y,s,c in [(0,0,'S',dark),(7,0,'A','#c44235'),(11,6.5,'B','#008356'),(0,5.8,'C','#265dd4')]:
    u,v=pt(x,y)
    draw.ellipse((u-20,v-20,u+20,v+20),c,'white',2)
    label(u-9,v-1,s,24,'white',True)
label(48,787,'16 × 10 m    /    0.05 m 栅格',25,dark,True)
label(490,787,'白线为离线可行路线，非实测轨迹',22)
label(1032,206,'双轮差速   /   前后球轮支撑',27,dark,True)
def unit(a): return np.array(a)/np.linalg.norm(a)
n=unit([.75,-1,.67])
u=unit(np.cross([0,0,1],n))
v=np.cross(n,u)
Y,X=np.mgrid[:800,:1080]
ray=(X[:,:,None]-540)/1600*u+(400-Y[:,:,None])/1600*v+[0,0,.165]
zbuf=np.full(X.shape,-2.)
out=np.full(ray.shape,255.)
for l in world.findall(".//model[@name='TideScout']/link"):
    for p,kind,size,col,roll in geom(l):
        idx=[0,2,1] if roll else [0,1,2]
        r=np.linalg.norm(size)/2*1600+1
        x=540+p@u*1600
        y=400-(p-[0,0,.165])@v*1600
        sl=np.s_[max(0,int(y-r)):int(y+r),max(0,int(x-r)):int(x+r)]
        o=(ray[sl]-p)[:,:,idx]
        d=n[idx]
        a,b=(-size/2-o)/d,(size/2-o)/d
        lo,hi=np.minimum(a,b),np.maximum(a,b)
        if kind=='box':
            t=hi.min(-1)
            mask=t>=lo.max(-1)
            normal=np.eye(3)[hi.argmin(-1)]*np.sign(d)
        else:
            k=2 if kind=='cylinder' else 3
            axis=d[:k]
            q=o[:,:,:k]
            B=q@axis
            A=axis@axis
            det=B*B-A*((q*q).sum(-1)-(size[0]/2)**2)
            mask=det>=0
            root=np.sqrt(det.clip(0))
            t=(-B+root)/A
            normal=(o+t[:,:,None]*d)/(size[0]/2)
            if k==2:
                normal[:,:,2]=0
                normal[t>hi[:,:,2]]=[0,0,np.sign(d[2])]
                t=np.minimum(t,hi[:,:,2])
                mask &= t>=np.maximum(lo[:,:,2],(-B-root)/A)
        mask &= t>zbuf[sl]
        zbuf[sl][mask]=t[mask]
        light=.65+.42*(normal[mask]@unit([.42,-.22,1])[idx]).clip(0)
        out[sl][mask]=light[:,None]*col
im.paste(Image.fromarray(out.clip(0,255).astype('uint8')).resize((540,400),Image.Resampling.LANCZOS),(1006,241))
label(1032,660,'轮距 380 mm     ·     驱动轮直径 170 mm',21)
label(1032,705,'顶部激光雷达     +     前置 RGB 相机',21)
label(1030,788,'到站停车   →   连续 5 帧核验   →   放行',22,dark,True)
im.save(D/'preview.png')
