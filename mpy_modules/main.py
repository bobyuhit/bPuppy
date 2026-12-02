import poses, bpuppy_motion, bpuppy_servo, bpuppy_imu, voice, time, balance, heading_anchor as anc
import motion_kb as _m
_m.bind(globals())
from time import sleep

_speed = 2.5
_stride = 70
_lift = 30
_height = 70
_dir = 1

# _ok: 上一次设置类积木是否真的生效 (被拒时固件保持原值)
#   设置块直接用固件返回的 True/False (set_params / set_speed / set_turn 的返回值
#   已透传到 MicroPython), 不再靠 get_params() 读回比对 —— 没有取整容差误判。
#   「设置成功？」积木就是读这个值。
_ok = True

# 原厂已 init_all + 站姿待命, 不再重复初始化 (init_all 非幂等, 重复会失能跳变)
# IMU: **这里就先起起来** —— 它的姿态滤波要 ~4.5s 才收敛, 现在开始算, 等用户点
#   「航向锁定 偏转」或「偏航角」时早就稳了 (I2C 读数, 不跟 WiFi/蓝牙抢射频)。
#   幂等: 用户再点「初始化 IMU」也只是一次空调用。
bpuppy_imu.init(0, 14, 21, 0x68)
# 语音: voice 上电已自启动 (UART2/9600 + 后台线程), 事件积木函数 voiceWhen* 自动注册
voice.set_main_globals(globals())   # 事件函数扫描用主全局 (sys.modules[__main__] 为 None)


voice.start()

def voiceWhenWave():
  poses.wave()
  


def voiceWhenStop():
  _m.x()
  


def voiceWhenStand():
  poses.stand()
  


def voiceWhenSlower():
  if _m.get(0) > 1:
    _m.s(_m.get(0) - 1,(_m.get(7)))
  


def voiceWhenSit():
  poses.sit()
  


def voiceWhenRight():
  _m.go(1,0.8)
  


def voiceWhenPlay():
  voice.say(*voice.SND_YING)
  poses.play()
  


def voiceWhenLeft():
  _m.go(1,-0.8)
  


def voiceWhenFwd():
  _m.go(1,0)
  


def voiceWhenFaster():
  if _m.get(0) < 9:
    _m.s(_m.get(0) + 1,(_m.get(7)))
  


def voiceWhenCrouch():
  poses.crouch()
  


def voiceWhenBack():
  _m.go(-1,0)
  



poses.stand()
