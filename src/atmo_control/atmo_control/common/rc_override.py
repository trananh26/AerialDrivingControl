"""RC override cho 4 motor cánh qua Lua atmo_passthrough.lua.

    CH9..CH12 = PWM của M1..M4 (SERVO1..4),  CH13 = công tắc ROS chiếm quyền motor
    CH13 = 2000 bật, 1000 tắt; CH9..18 = 65534 trả kênh về RC thật của ArduPilot.

Module này chỉ dựng bản tin, không giữ trạng thái; node gửi qua publisher.
"""
from __future__ import annotations

from mavros_msgs.msg import OverrideRCIn

from .allocation import u_to_pwm

RC_FIRST, RC_SWITCH = 9, 13
SW_ON, SW_OFF = 2000, 1000
NOCHANGE = OverrideRCIn.CHAN_NOCHANGE
RELEASE_HIGH = 65534          # trả kênh 9..18 về RC thật
N_CHANNELS = 18
N_MOTORS = 4


def _override(ch: list) -> OverrideRCIn:
    msg = OverrideRCIn()
    msg.channels = ch
    return msg


def motor_override(u, switch: int = SW_ON, pwm_min: float = 1100.0,
                   pwm_max: float = 1900.0, kT_scale: float = 1.0) -> OverrideRCIn:
    """u (4 lệnh chuẩn hóa) → PWM trên CH9..CH12, công tắc trên CH13."""
    ch = [NOCHANGE] * N_CHANNELS
    pwm = u_to_pwm(u, pwm_min, pwm_max, kT_scale)
    for i in range(N_MOTORS):
        ch[RC_FIRST - 1 + i] = int(round(pwm[i]))
    ch[RC_SWITCH - 1] = switch
    return _override(ch)


def release_override() -> OverrideRCIn:
    """Trả mọi kênh 9..18 về RC thật và tắt công tắc."""
    ch = [NOCHANGE] * N_CHANNELS
    for i in range(RC_FIRST - 1, N_CHANNELS):
        ch[i] = RELEASE_HIGH
    ch[RC_SWITCH - 1] = SW_OFF
    return _override(ch)
