#include "rd_corpse.h"
#include <float.h>
#include <math.h>
#include <string.h>
static int vector_valid(const float *v)
{return v&&v[0]>=-FLT_MAX&&v[0]<=FLT_MAX&&v[1]>=-FLT_MAX&&v[1]<=FLT_MAX&&v[2]>=-FLT_MAX&&v[2]<=FLT_MAX;}
static double dot(const double *a,const double *b)
{return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
static int capsule_valid(const rd_corpse_capsule *c)
{return vector_valid(c->first)&&vector_valid(c->last)&&c->radius>0&&c->radius<FLT_MAX;}
static double distance_axis(const rd_corpse_capsule *c,const float *p,double *axis_point)
{
    double axis[3],offset[3],at,length,total=0;unsigned int j;
    for(j=0;j<3;++j){axis[j]=c->last[j]-c->first[j];offset[j]=p[j]-c->first[j];}
    length=dot(axis,axis);at=length>1e-16?dot(offset,axis)/length:0;if(at<0)at=0;if(at>1)at=1;
    for(j=0;j<3;++j){double d;axis_point[j]=c->first[j]+axis[j]*at;d=p[j]-axis_point[j];total+=d*d;}
    return sqrt(total);
}
static void candidate(double t,double axial,double axis_length,int cylinder,double *best)
{if(t>=0&&t<=*best&&(!cylinder||(axial>=0&&axial<=axis_length)))*best=t;}
static double trace_capsule(const rd_corpse_capsule *c,const float *start,const float *end,double extra,float *normal)
{
    double axis[3],offset[3],direction[3],axis_point[3],length,r=c->radius+extra,best=2;
    double projected,along,a,b,cc,discriminant;unsigned int j,cap;
    if(distance_axis(c,start,axis_point)<=r)best=0;
    for(j=0;j<3;++j){axis[j]=c->last[j]-c->first[j];direction[j]=end[j]-start[j];offset[j]=start[j]-c->first[j];}
    length=sqrt(dot(axis,axis));
    if(length>1e-12){
        for(j=0;j<3;++j)axis[j]/=length;projected=dot(direction,axis);along=dot(offset,axis);
        a=dot(direction,direction)-projected*projected;b=2*(dot(offset,direction)-along*projected);
        cc=dot(offset,offset)-along*along-r*r;discriminant=b*b-4*a*cc;
        if(a>1e-16&&discriminant>=0){double t=(-b-sqrt(discriminant))/(2*a);
            candidate(t,along+t*projected,length,1,&best);t=(-b+sqrt(discriminant))/(2*a);
            candidate(t,along+t*projected,length,1,&best);}
    }
    for(cap=0;cap<2;++cap){const float *center=cap?c->last:c->first;
        for(j=0;j<3;++j)offset[j]=start[j]-center[j];a=dot(direction,direction);b=2*dot(offset,direction);
        cc=dot(offset,offset)-r*r;discriminant=b*b-4*a*cc;
        if(a>1e-16&&discriminant>=0){candidate((-b-sqrt(discriminant))/(2*a),0,0,0,&best);
            candidate((-b+sqrt(discriminant))/(2*a),0,0,0,&best);}
    }
    if(best<=1){float point[3];double n;
        for(j=0;j<3;++j)point[j]=(float)(start[j]+best*direction[j]);
        n=distance_axis(c,point,axis_point);
        for(j=0;j<3;++j)normal[j]=n>1e-12?(float)((point[j]-axis_point[j])/n):0;
        if(n<=1e-12){n=sqrt(dot(direction,direction));for(j=0;j<3;++j)normal[j]=n>1e-12?(float)(-direction[j]/n):(j==2?1:0);}
    }return best;
}
int rd_corpse_trace(const rd_corpse_geometry *g,const float *start,const float *end,float expansion,
    unsigned int *capsule,float *fraction,float *normal)
{
    unsigned int i;double best=2;int found=0;
    if(!g||!g->count||g->count>RD_CORPSE_MAX_BODIES||!vector_valid(start)||!vector_valid(end)||
       !(expansion>=0&&expansion<=FLT_MAX)||!capsule||!fraction||!normal)return 0;
    for(i=0;i<g->count;++i){float n[3];double at;if(!capsule_valid(g->capsules+i))return 0;
        at=trace_capsule(g->capsules+i,start,end,expansion,n);
        if(at<best&&at<=1){best=at;*capsule=i;memcpy(normal,n,sizeof n);found=1;}}
    if(found)*fraction=(float)best;return found;
}
float rd_corpse_distance(const rd_corpse_geometry *g,const float *point,float *closest)
{
    double best=DBL_MAX;unsigned int i,j;if(!g||!g->count||g->count>RD_CORPSE_MAX_BODIES||!vector_valid(point)||!closest)return FLT_MAX;
    for(i=0;i<g->count;++i){const rd_corpse_capsule *c=g->capsules+i;double axis[3],distance,surface;
        if(!capsule_valid(c))return FLT_MAX;distance=distance_axis(c,point,axis);surface=distance-c->radius;if(surface<0)surface=0;
        if(surface<best){best=surface;for(j=0;j<3;++j)closest[j]=surface>0?(float)(axis[j]+(point[j]-axis[j])*c->radius/distance):point[j];}}
    return (float)best;
}
