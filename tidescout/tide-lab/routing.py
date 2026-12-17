"""Directed open tour, from the current pose, with a heading at every stop."""
import itertools,math

def wrap(a):
    return abs(math.remainder(a,2*math.pi))

def score(points,costs,first,last):
    if len(points)<2 or len(points)!=len(costs) or not all(0<=c<253 for c in costs):
        raise ValueError('invalid plan')
    length=risk=turn=0.
    anchor=points[0]
    for i,(p,q) in enumerate(zip(points,points[1:])):
        ds=math.dist(p,q)
        length+=ds
        risk+=ds*(costs[i]+costs[i+1])/504
        # Approximate tangents over 30 cm instead of counting grid stair steps.
        span=math.dist(anchor,q)
        if span>=.30 or (i==len(points)-2 and span>.035):
            angle=math.atan2(q[1]-anchor[1],q[0]-anchor[0])
            turn+=wrap(angle-first)
            anchor,first=q,angle
    turn+=wrap(last-first)
    return dict(length_m=length,risk_m=risk,turn_rad=turn,J=length+.18*turn+.8*risk)

def rank(edges,labels='ABC'):
    rows=[]
    for perm in itertools.permutations(labels):
        route='S'+''.join(perm)
        keys=[route[i:i+2] for i in range(len(perm))]
        if all(edges.get(k) for k in keys):
            rows.append(dict(order=route[1:],**{field:sum(edges[k][field] for k in keys)
                         for field in ('J','length_m','turn_rad','risk_m')}))
    return sorted(rows,key=lambda r:(r['J'],r['order']))

def optimize(trial,goals):
    from run_goal import goal_pose
    locations={'S':trial.pose(),**{g['region']:goal_pose(g) for g in goals}}
    edges={}
    failures={}
    for a,p in locations.items():
        for b,q in locations.items():
            if b in ('S',a): continue
            try:
                path=trial.plan(trial.pose_msg(q),p)
                edges[a+b]=score(path['poses'],path['costs'],p[2],q[2])
            except (AssertionError,ValueError,TimeoutError,RuntimeError) as exc:
                failures[a+b]=repr(exc)
    return dict(edges=edges,errors=failures,ranking=rank(edges),start=locations['S'])
