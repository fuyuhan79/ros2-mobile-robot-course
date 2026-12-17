"""Eight-connected grid search, with heading in the state for the turn penalty."""
import math,heapq
from routing import wrap

DIR=[(1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1)]
ANGLES=[i*math.pi/4 for i in range(8)]

def search(costs,width,height,res,origin,start,end,enhanced=True):
    def cell(p):
        return math.floor((p[0]-origin[0])/res),math.floor((p[1]-origin[1])/res)
    def free(x,y):
        return 0<=x<width and 0<=y<height and costs[y*width+x] < (140 if enhanced else 253)
    x,y=cell(start)
    tx,ty=cell(end)
    if not free(x,y) or not free(tx,ty):
        raise ValueError('Start or target blocked')
    initial=(x,y,-1)
    q=[(0.,0.,initial)]
    best={initial:0.}
    parent={}
    upper=math.inf
    winner=None
    while q:
        f,g,state=heapq.heappop(q)
        if f>=upper: break
        if g!=best[state]: continue
        x,y,prev=state
        heading=start[2] if prev<0 else ANGLES[prev]
        if (x,y)==(tx,ty):
            total=g+(.14*wrap(end[2]-heading) if enhanced else 0.)
            if total<upper:
                upper,winner=total,state
            continue
        for i,(dx,dy) in enumerate(DIR):
            a,b=x+dx,y+dy
            if not free(a,b): continue
            if dx and dy and not (free(x,b) and free(a,y)): continue
            ds=res*(math.sqrt(2) if dx and dy else 1.)
            value=g+ds
            if enhanced:
                value+=1.8*ds*costs[b*width+a]/252+.14*wrap(ANGLES[i]-heading)
            nxt=(a,b,i if enhanced else 0)
            if value>=best.get(nxt,math.inf): continue
            best[nxt]=value
            parent[nxt]=state
            du,dv=abs(a-tx),abs(b-ty)
            h=res*(max(du,dv)+.41421356237*min(du,dv))
            heapq.heappush(q,(value+h,value,nxt))
    if winner is None: raise ValueError('No path')
    path=[]
    while winner is not None:
        i,j,_=winner
        path.append([origin[0]+(i+.5)*res,origin[1]+(j+.5)*res])
        winner=parent.get(winner)
    path.reverse()
    if len(path)<2: raise ValueError('Already in target cell')
    path[0],path[-1]=list(start[:2]),list(end[:2])
    return path
