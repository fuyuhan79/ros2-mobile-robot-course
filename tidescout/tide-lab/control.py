"""Independent upper bounds on a smoothed differential drive command."""
import math

def clearance(scan):
    # Laser origin is 55 mm aft of the centre. Use the full circumscribed disc.
    if not 0 < scan.range_min < scan.range_max or not math.isfinite(scan.angle_increment) or not scan.angle_increment:
        return None
    nearest=float('inf')
    valid=0
    for i,r in enumerate(scan.ranges):
        if math.isfinite(r) and scan.range_min<=r<=scan.range_max:
            a=scan.angle_min+i*scan.angle_increment
            d=math.hypot(r*math.cos(a)-.055,r*math.sin(a))
            nearest=min(nearest,d)
            valid+=1
    if valid<max(8,len(scan.ranges)//5) or not math.isfinite(nearest):
        return None
    return nearest-.34

def uncertainty(c):
    a,b,d,t=c[0],(c[1]+c[6])/2,c[7],c[35]
    if not all(map(math.isfinite,[a,b,d,t])) or min(a,d,t)<0 or b*b>a*d+1e-9:
        return None
    return math.sqrt((a+d+math.hypot(a-d,2*b))/2),math.sqrt(t)

def ramp(x,low,high):
    return min(1.,max(0.,(x-low)/(high-low)))

def limit(v,w,gap,sigma):
    if gap is None or sigma is None or not all(map(math.isfinite,[v,w,gap,*sigma])):
        return 0.,0.,'missing'
    xy,yaw=sigma
    if xy>=.32 or yaw>=math.radians(23):
        return 0.,0.,'localization_stop'
    if gap<=.025:
        return 0.,0.,'clearance_stop'
    quality=min(1-ramp(xy,.07,.30),1-ramp(yaw,.10,.38))
    if abs(v)<1e-5:
        return 0.,w*(.4+.6*quality),'rotate'
    # Cap lateral acceleration using curvature of the requested arc.
    k=abs(w/v)
    caps={'request':abs(v),'clearance':.05+.21*ramp(gap,.025,.52),
          'curvature':math.sqrt(.075/max(k,1e-6)),
          'uncertainty':.055+.205*quality}
    key=min(caps,key=caps.get)
    ratio=caps[key]/abs(v)
    return v*ratio,w*ratio,key
