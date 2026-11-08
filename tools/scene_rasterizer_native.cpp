// 仅离线桌面渲染加速，不属于STM32固件。与Python深度/边界规则相同。
#include <algorithm>
#include <cmath>
extern "C" __declspec(dllexport) void raster(const double* tri,const unsigned char* colors,
 int count,int width,int height,double* depth,unsigned char* frame) {
 for(int n=0;n<count;++n) {
  const double* a=tri+9*n;const double* b=a+3;const double* c=a+6;
  int x0=std::max(0,(int)std::floor(std::min({a[0],b[0],c[0]})));
  int y0=std::max(0,(int)std::floor(std::min({a[1],b[1],c[1]})));
  int x1=std::min(width-1,(int)std::ceil(std::max({a[0],b[0],c[0]})));
  int y1=std::min(height-1,(int)std::ceil(std::max({a[1],b[1],c[1]})));
  double den=(b[1]-c[1])*(a[0]-c[0])+(c[0]-b[0])*(a[1]-c[1]);
  if(std::abs(den)<1e-10)continue;
  for(int y=y0;y<=y1;++y) for(int x=x0;x<=x1;++x) {
   double w0=((b[1]-c[1])*(x+.5-c[0])+(c[0]-b[0])*(y+.5-c[1]))/den;
   double w1=((c[1]-a[1])*(x+.5-c[0])+(a[0]-c[0])*(y+.5-c[1]))/den;
   double w2=1-w0-w1;
   if(w0<-1e-8 || w1<-1e-8 || w2<-1e-8)continue;
   double iz=w0/a[2]+w1/b[2]+w2/c[2];int pos=y*width+x;
   if(iz>0 && 1/iz<depth[pos]) {
    depth[pos]=1/iz;
    for(int k=0;k<3;++k)frame[3*pos+k]=colors[3*n+k];
   }
  }
 }
}
