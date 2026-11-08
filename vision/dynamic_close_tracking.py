"""闭合关联独立于夹取容差；输入仅为已通过指定颜色/顶面识别的候选。"""
import numpy as np


def associate_closing_target(tracker, stamp, points):
    """用上一曝光位置的速度可达域和原预测门限关联，不因偏差>2mm丢目标。

    突停候选可留在旧位置，突启候选可离开旧位置；候选不唯一则拒绝歧义。
    无图/乱序/远跳不能靠此函数给旧观测续期。速度与跳点限制沿用Tracker。
    """
    if tracker.stamp is None or stamp<=tracker.stamp:
        return None
    dt=stamp-tracker.stamp
    if dt>tracker.limits.max_frame_age:return None
    predicted=tracker.point+tracker.velocity*dt
    candidates=[]
    for raw in points:
        p=np.asarray(raw,float)
        if p.shape!=(2,) or not np.isfinite(p).all():continue
        if (np.linalg.norm(p-tracker.point)<=tracker.limits.max_target_speed*dt
                and np.linalg.norm(p-predicted)<=tracker.limits.max_prediction_error):
            candidates.append(p)
    return candidates[0] if len(candidates)==1 else None
