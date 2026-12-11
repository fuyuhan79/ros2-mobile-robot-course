"""仅评价可观测蓝线证据，不改变路径检测；q是工程评分而非概率。"""
import numpy as np
import cv2


def evidence(image, delta_min=6.):
    a=image.astype(np.float32)
    delta=a[:,:,2]-np.maximum(a[:,:,0],a[:,:,1])
    mask=(delta>=delta_min).astype(np.uint8)
    count=int(mask.sum());ratio=count/mask.size
    if count:
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
        index=1+int(np.argmax(stats[1:,cv2.CC_STAT_AREA]))
        component=labels==index
        coherence=float(component.sum()/count)
        coverage=float(np.mean(component.sum(axis=1)>=2))
        chroma=float(delta[mask.astype(bool)].mean())
    else:coherence=coverage=chroma=0.
    return dict(blue_pixels=count,ratio=ratio,delta_mean=chroma,coherence=coherence,row_coverage=coverage)


class ConfidenceScore:
    def __init__(self,params):
        self.p=params;self.previous_pos=None;self.previous_time=None;self.filtered=None

    def update(self,image,pos,now):
        p=self.p;m=evidence(image,p['delta_min'])
        color=min(1.,m['delta_mean']/p['contrast_ref'])
        support=min(1.,m['ratio']/p['ratio_ref'])
        broad=float(np.clip((p['ratio_max']-m['ratio'])/(p['ratio_max']-.30),0.,1.))
        spatial=np.sqrt(min(1.,m['coherence']/p['coherence_ref'])*min(1.,m['row_coverage']/p['row_ref']))*broad
        continuity=1.
        dt=None if self.previous_time is None else now-self.previous_time
        if self.previous_pos is not None and dt is not None and 0<dt<=.60:
            continuity=float(np.exp(-max(0.,abs(pos-self.previous_pos)-p['jump_allow'])/p['jump_scale']))
        raw=float(np.clip(color*support*spatial*continuity,0.,1.))
        # 硬证据缺失立即归零，恢复较慢；不会因白/黑图总有argmax而认为可靠。
        absent=m['blue_pixels']==0 or m['row_coverage']<p['absent_row'] or m['coherence']<p['absent_coherence'] or m['ratio']>=p['ratio_max']
        if self.filtered is None:self.filtered=raw
        elif absent:self.filtered=0.
        else:
            tau=p['tau_down'] if raw<self.filtered else p['tau_up']
            elapsed=float(np.clip(dt if dt is not None else .08,.001,.60))
            self.filtered+=(1.-np.exp(-elapsed/tau))*(raw-self.filtered)
        if absent:self.filtered=0.
        # 结构有效时更新连续性参照，避免旧位置导致永久无法恢复。
        if color*support*spatial>.30:self.previous_pos=float(pos)
        self.previous_time=now
        return dict(**m,color=float(color),support=float(support),spatial=float(spatial),continuity=continuity,q_raw=raw,q=float(self.filtered),absent=bool(absent))
