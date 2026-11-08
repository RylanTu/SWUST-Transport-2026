"""开口阶段并行下降的保守余量检查；闭合验收仍使用原来的严格误差。

开口与物料包络必须在实际夹持高度验证，不能把入口余量当闭合容差。
"""
import math
import numpy as np


def descent_clear(settings, error_xy, relative_velocity, horizon):
    if settings is None:
        return False
    values=[settings.get(k,float('nan')) for k in
            ('open_clear_radius_mm','material_envelope_radius_mm','margin_mm')]
    if (settings.get('validated') is not True or not all(math.isfinite(x) for x in values)
            or min(values)<=0 or not math.isfinite(horizon) or horizon<0):
        raise ValueError('PARALLEL DESCENT NEED CAL')
    clearance=values[0]-values[1]-values[2]
    error=np.asarray(error_xy,float);speed=np.asarray(relative_velocity,float)
    if error.shape!=(2,) or speed.shape!=(2,) or not np.isfinite([error,speed]).all():
        return False
    # 考虑指令在途期间的相对运动；不只看当前一帧已经接近中心。
    return max(np.linalg.norm(error),np.linalg.norm(error+speed*horizon))<=clearance
