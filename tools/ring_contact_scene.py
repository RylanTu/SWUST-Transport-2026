"""半环—圆台首次接触与连续附着。用户指定接触即抓取，不模拟摩擦夹持力。

半环为环形扇区拉伸体，张开平移沿用离线假设。高度取重叠区最大物料截面，
在倾斜表面处是保守包络；不以穿透后的中心误差判断抓取。
"""
import numpy as np
from ring_grasp_geometry import INNER, OUTER, BAND_HEIGHT, ARC_DEG, material_radius


def sector_distance(point, sign, fraction):
    p=np.array(point,float).copy()
    p[0]=sign*p[0]-17.3*(1-fraction)
    angle=np.clip(np.arctan2(p[1],p[0]),-np.deg2rad(ARC_DEG/2),np.deg2rad(ARC_DEG/2))
    direction=np.array([np.cos(angle),np.sin(angle)])
    radius=np.clip(np.dot(p,direction),INNER,OUTER)
    return float(np.linalg.norm(p-radius*direction))


def gap(tool, fraction, center):
    """正数为分离；零为接触；负数为几何重叠，单位mm。"""
    lo=max(tool[2,3]-BAND_HEIGHT/2,center[2])
    hi=min(tool[2,3]+BAND_HEIGHT/2,center[2]+60)
    if hi<=lo:return float('inf')
    radius=material_radius(lo-center[2])
    local=(np.linalg.inv(tool)@np.r_[center,1])[:2]
    return min(sector_distance(local,sign,fraction) for sign in (-1,1))-radius


def first_contact(geometry,old_pose,new_pose,old_fraction,new_fraction,old_objects,new_objects):
    """沿联合机构/物块运动切成≤0.25mm的小段，再二分首次触碰时刻。

    返回运动比例及物块编号；接触后调用者只提交到该时刻，不提交穿透终点。
    """
    travel=np.linalg.norm(geometry.tool(new_pose)[:3,3]-geometry.tool(old_pose)[:3,3])
    travel+=max(np.linalg.norm(b-a) for a,b in zip(old_objects,new_objects))
    travel+=abs(new_fraction-old_fraction)*17.3
    travel+=np.deg2rad(abs(new_pose[2]-old_pose[2]))*50
    count=max(1,int(np.ceil(travel/.25)))
    def gaps(t):
        tool=geometry.tool(old_pose+(new_pose-old_pose)*t)
        f=old_fraction+(new_fraction-old_fraction)*t
        return [gap(tool,f,a+(b-a)*t) for a,b in zip(old_objects,new_objects)]
    previous=0.
    for t in np.linspace(0,1,count+1):
        values=gaps(t)
        if min(values)<=0:
            low,high=previous,t
            for _ in range(25):
                mid=(low+high)/2
                if min(gaps(mid))<=0:high=mid
                else:low=mid
            return low,int(np.argmin(gaps(high)))
        previous=t
    return None


class Attachment:
    """保存接触时相对位置，禁止把物块吸到工具原点。"""
    def __init__(self,tool,center):
        self.local=np.linalg.inv(tool)@np.r_[center,1]
    def center(self,tool):
        return (tool@self.local)[:3]
