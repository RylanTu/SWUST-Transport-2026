#include <assert.h>
#include <math.h>
#include "../app/station_parallel_control.h"
int main(void) {
 StationParallelControl a={0},b={0};float out;
 assert(station_parallel_error(&a,1,0)==1);
 for(unsigned i=1;i<=20;i++)out=station_parallel_error(&a,1,i*50);
 station_parallel_error(&b,1,0);
 for(unsigned i=1;i<=10;i++)station_parallel_error(&b,1,i*100);
 assert(fabsf(a.integral-.08f)<.0001f && fabsf(a.integral-b.integral)<.0001f);
 assert(out>1); /* I is part of the requested angular correction. */
 for(unsigned i=21;i<=200;i++)station_parallel_error(&a,1,i*50);
 assert(fabsf(a.integral-.3f)<.0001f);
 assert(station_parallel_error(&a,-1,10100)==-1 && a.integral==0);
 station_parallel_error(&a,-1,10200);assert(a.integral<0);
 station_parallel_error(&a,-4,10300);assert(a.integral==0);
 station_parallel_error(&a,-1,10400);station_parallel_error(&a,-1,15000);assert(a.integral==0);
 a.valid=0;assert(station_parallel_error(&a,1,15100)==1);
 return 0;
}
