"""针孔空间逐像素深度绘制，再一次性映射到畸变图；避免离屏点畸变折回。"""
import cv2
import numpy as np
import ctypes
from pathlib import Path


class Rasterizer:
    def __init__(self,k,distortion,size=(1280,960)):
        self.k=k;self.width,self.height=size
        yy,xx=np.mgrid[:self.height,:self.width]
        pixels=np.stack((xx,yy),axis=-1).astype(np.float32)
        # 每个畸变输出像素寻找理想针孔图中的采样点，而非投射任意远离屏幕的顶点。
        uv=cv2.undistortPoints(pixels.reshape(-1,1,2),k,distortion,P=k).reshape(self.height,self.width,2)
        self.maps=(uv[:,:,0].copy(),uv[:,:,1].copy())
        self.native=None
        dll=Path(__file__).resolve().parents[1]/'tmp/scene_rasterizer.dll'
        if dll.exists():
            lib=ctypes.CDLL(str(dll))
            lib.raster.argtypes=[ctypes.c_void_p,ctypes.c_void_p,ctypes.c_int,ctypes.c_int,ctypes.c_int,ctypes.c_void_p,ctypes.c_void_p]
            lib.raster.restype=None
            self.native=lib

    def render(self,faces):
        frame=np.full((self.height,self.width,3),164,np.uint8)
        depth=np.full((self.height,self.width),np.inf)
        if self.native is not None:
            triangles=[];colors=[]
            for vertices,color in faces:
                for i in range(1,len(vertices)-1):
                    xyz=vertices[[0,i,i+1]]
                    if np.any(xyz[:,2]<=1):continue
                    uv=xyz@self.k.T
                    triangles.append(np.c_[uv[:,:2]/uv[:,2,None],xyz[:,2]])
                    colors.append(color)
            tri=np.ascontiguousarray(triangles,dtype=np.float64)
            rgb=np.ascontiguousarray(colors,dtype=np.uint8)
            self.native.raster(tri.ctypes.data,rgb.ctypes.data,len(tri),self.width,self.height,depth.ctypes.data,frame.ctypes.data)
            return cv2.remap(frame,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(164,164,164))
        for vertices,color in faces:
            for i in range(1,len(vertices)-1):
                xyz=vertices[[0,i,i+1]]
                if np.any(xyz[:,2]<=1):continue
                uv=(xyz@self.k.T);uv=uv[:,:2]/uv[:,2,None]
                lo=np.maximum(np.floor(uv.min(axis=0)),[0,0]).astype(int)
                hi=np.minimum(np.ceil(uv.max(axis=0)),[self.width-1,self.height-1]).astype(int)
                if np.any(hi<lo):continue
                x,y=np.meshgrid(np.arange(lo[0],hi[0]+1)+.5,np.arange(lo[1],hi[1]+1)+.5)
                a,b,c=uv
                den=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1])
                if abs(den)<1e-10:continue
                w0=((b[1]-c[1])*(x-c[0])+(c[0]-b[0])*(y-c[1]))/den
                w1=((c[1]-a[1])*(x-c[0])+(a[0]-c[0])*(y-c[1]))/den
                w2=1-w0-w1
                valid=(w0>=-1e-8)&(w1>=-1e-8)&(w2>=-1e-8)
                invz=w0/xyz[0,2]+w1/xyz[1,2]+w2/xyz[2,2]
                z=np.divide(1.,invz,out=np.full_like(invz,np.inf),where=invz>0)
                region=depth[lo[1]:hi[1]+1,lo[0]:hi[0]+1]
                update=valid&(z<region)
                region[update]=z[update]
                frame[lo[1]:hi[1]+1,lo[0]:hi[0]+1][update]=color
        return cv2.remap(frame,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(164,164,164))
