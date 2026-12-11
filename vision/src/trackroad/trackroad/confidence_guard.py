"""在已验证接收保护上增加可关闭的q速度倍率，不改原版检测与候选转向。"""
import json,pathlib,time,signal
import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from trackroad.timeout_guard import TimeoutGuard
from trackroad.confidence_score import ConfidenceScore


class ConfidenceGuard(TimeoutGuard):
    def __init__(self):
        super().__init__()
        self.enabled=bool(self.declare_parameter('confidence_enabled',True).value)
        paramfile=str(self.declare_parameter('confidence_params_file','').value)
        self.params=json.loads(pathlib.Path(paramfile or pathlib.Path(__file__).with_name('confidence_params.json')).read_text())
        p=self.params
        if not 0<p['q_stop']<p['q_resume']<p['q_full']<=1:raise ValueError('q阈值次序非法')
        self.scorer=ConfidenceScore(p)
        self.quality={'q':0.,'q_raw':0.,'absent':True}
        self.scale=0.;self.latched=True;self.candidate=(0.,0.)
        self.qpub=self.create_publisher(String,'/confidence/status',100)

    def image_cb(self,msg):
        previous=self.last_valid
        super().image_cb(msg)  # 时效、格式、stamp与原版候选计算保持原样。
        if self.last_valid==previous:return
        self.candidate=self.target
        image=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
        pos=float(self.detectroad(image))  # 与原版候选使用同一位置，不替换路线计算。
        self.quality=self.scorer.update(image,pos,self.last_valid)
        q=self.quality['q'];p=self.params
        if not self.enabled:
            self.scale=1.;self.latched=False
            return
        if self.quality['absent'] or q<p['q_stop']:self.latched=True
        elif self.latched and q>=p['q_resume']:self.latched=False
        if self.latched:
            self.scale=0.
            self.stop('low_confidence')  # 只锁住输出；合法新帧仍刷新接收时效。
        else:
            self.scale=float(np.clip((q-p['q_stop'])/(p['q_full']-p['q_stop']),0.,1.))
            self.target=tuple(x*self.scale for x in self.candidate)
        # CONFIRMING/RECOVERING由父类处理，q倍率先限制目标，再由原斜坡限幅。

    def tick(self):
        super().tick()  # 超时检查优先，q无法绕过零指令。
        d=dict(mono=time.monotonic(),**self.quality,scale=self.scale,enabled=self.enabled,
               latched=self.latched,state=self.state,reason=self.reason,
               candidate_v=self.candidate[0],candidate_w=self.candidate[1],
               limited_v=self.target[0],limited_w=self.target[1],output_v=self.output_v)
        m=String();m.data=json.dumps(d);self.qpub.publish(m)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO);node=ConfidenceGuard()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        signal.signal(signal.SIGINT,signal.SIG_IGN);node.cmd_publisher.publish(Twist());node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
