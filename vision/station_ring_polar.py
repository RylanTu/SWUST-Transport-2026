"""破碎圆弧的同心暗线细化。仅用于近圆形、未裁切的地面圆环。"""
import cv2,numpy as np

def polar_center(frame,circle):
 u,v,r=circle
 gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY) if frame.ndim==3 else frame
 angles=np.arange(80,dtype=np.float32)*2*np.pi/80
 radii=np.arange(max(5,r*.7),r*1.45,1,dtype=np.float32)
 dx=np.cos(angles)[None,:]*radii[:,None];dy=np.sin(angles)[None,:]*radii[:,None]
 def score(x,y):
  values=cv2.remap(gray,dx+x,dy+y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REFLECT).astype(float)
  # 中位数抑制局部遮挡；地面同心印刷线在多个方向共同变暗。
  radial=np.median(values,axis=1)
  contrast=(radial[:-6]+radial[6:])/2-radial[3:-3]
  peaks=np.where((contrast[1:-1]>contrast[:-2])&(contrast[1:-1]>=contrast[2:]))[0]+1
  selected=[]
  for i in sorted(peaks,key=lambda i:contrast[i],reverse=True):
   if all(abs(i-j)>=5 for j in selected):selected.append(i)
   if len(selected)==3:break
  return sum(contrast[i] for i in selected) if len(selected)==3 else 0
 best=(0,u,v)
 for step,span in ((3,r*.22),(1,3),(.25,1)):
  _,cx,cy=best
  best=max((score(float(x),float(y)),float(x),float(y)) for x in np.arange(cx-span,cx+span+.01,step) for y in np.arange(cy-span,cy+span+.01,step))
 return (best[1],best[2],r),best[0]>30
