#include "rd_handover.h"
#include <float.h>
#include <math.h>
#include <string.h>

static int finite_value(double v) { return v==v && v>=-DBL_MAX && v<=DBL_MAX; }
static int vector_valid(const double *v,unsigned int count)
{
    unsigned int i;
    if(!v) return 0;
    for(i=0;i<count;++i) if(!finite_value(v[i])) return 0;
    return 1;
}
static int unit(const double *q,double *out)
{
    double scale=0,n=0;unsigned int i;
    if(!vector_valid(q,4)) return 0;
    for(i=0;i<4;++i) if(fabs(q[i])>scale) scale=fabs(q[i]);
    if(!scale) return 0;
    for(i=0;i<4;++i) { out[i]=q[i]/scale; n+=out[i]*out[i]; }
    n=sqrt(n);for(i=0;i<4;++i) out[i]/=n;
    return 1;
}
static void multiply(const double *a,const double *b,double *out)
{
    double q[4]={a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
        a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
        a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
        a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
    memcpy(out,q,sizeof q);
}
static void rotate(const double *q,const double *v,double *out)
{
    double t[3]={2*(q[2]*v[2]-q[3]*v[1]),2*(q[3]*v[0]-q[1]*v[2]),2*(q[1]*v[1]-q[2]*v[0])};
    double r[3]={v[0]+q[0]*t[0]+q[2]*t[2]-q[3]*t[1],
        v[1]+q[0]*t[1]+q[3]*t[0]-q[1]*t[2],v[2]+q[0]*t[2]+q[1]*t[1]-q[2]*t[0]};
    memcpy(out,r,sizeof r);
}
static int transform_rotation(const rd_model_transform *t,double *q)
{
    double x,y,z,a[4],b[4],c[4];
    const double radians=3.14159265358979323846/360.0;
    if(!t || !vector_valid(t->origin,3) || !vector_valid(t->angles,3) ||
       !finite_value(t->scale) || t->scale<=-1) return 0;
    x=-t->angles[2]*radians;y=t->angles[0]*radians;z=t->angles[1]*radians;
    a[0]=cos(z);a[1]=a[2]=0;a[3]=sin(z);
    b[0]=cos(y);b[1]=b[3]=0;b[2]=sin(y);
    c[0]=cos(x);c[1]=sin(x);c[2]=c[3]=0;
    multiply(a,b,q);multiply(q,c,q);
    return unit(q,q);
}
int rd_model_to_world(const rd_model_transform *t,const double point[3],double out[3])
{
    double q[4],p[3];unsigned int i;
    if(!out || !vector_valid(point,3) || !transform_rotation(t,q)) return 0;
    for(i=0;i<3;++i) p[i]=(point[i]+(i==2?24*t->scale:0))*(1+t->scale);
    rotate(q,p,p);for(i=0;i<3;++i) p[i]+=t->origin[i];
    if(!vector_valid(p,3)) return 0;
    memcpy(out,p,sizeof p);return 1;
}
int rd_world_to_model(const rd_model_transform *t,const double point[3],double out[3])
{
    double q[4],p[3];unsigned int i;
    if(!out || !vector_valid(point,3) || !transform_rotation(t,q)) return 0;
    q[1]=-q[1];q[2]=-q[2];q[3]=-q[3];
    for(i=0;i<3;++i) p[i]=point[i]-t->origin[i];
    rotate(q,p,p);
    for(i=0;i<3;++i) p[i]=p[i]/(1+t->scale)-(i==2?24*t->scale:0);
    if(!vector_valid(p,3)) return 0;
    memcpy(out,p,sizeof p);return 1;
}
int rd_model_pose_world(const rd_model_transform *t,const rd_skin_pose *pose,rd_skin_pose *out)
{
    double q[4],local[4];rd_skin_pose result;
    if(!out || !pose || !transform_rotation(t,q) || !unit(pose->rotation,local) ||
       !rd_model_to_world(t,pose->position,result.position)) return 0;
    multiply(q,local,result.rotation);
    if(!unit(result.rotation,result.rotation)) return 0;
    *out=result;return 1;
}
int rd_world_direction_model(const rd_model_transform *t,const double direction[3],double out[3])
{
    double q[4],result[3];
    if(!out || !vector_valid(direction,3) || !transform_rotation(t,q)) return 0;
    q[1]=-q[1];q[2]=-q[2];q[3]=-q[3];rotate(q,direction,result);
    if(!vector_valid(result,3)) return 0;
    memcpy(out,result,sizeof result);return 1;
}
int rd_model_direction_world(const rd_model_transform *t,const double direction[3],double out[3])
{
    double q[4];
    if(!out || !vector_valid(direction,3) || !transform_rotation(t,q)) return 0;
    rotate(q,direction,out);return vector_valid(out,3);
}
static void quat_to_mat3(const double q[4],double m[3][3])
{
    double w=q[0],x=q[1],y=q[2],z=q[3];
    double xx=x*x,yy=y*y,zz=z*z,xy=x*y,xz=x*z,yz=y*z,wx=w*x,wy=w*y,wz=w*z;
    m[0][0]=1.0-2.0*(yy+zz); m[0][1]=2.0*(xy-wz);     m[0][2]=2.0*(xz+wy);
    m[1][0]=2.0*(xy+wz);     m[1][1]=1.0-2.0*(xx+zz); m[1][2]=2.0*(yz-wx);
    m[2][0]=2.0*(xz-wy);     m[2][1]=2.0*(yz+wx);     m[2][2]=1.0-2.0*(xx+yy);
}
int rd_transform_prepare(const rd_model_transform *t,rd_prepared_transform *out)
{
    if(!out || !transform_rotation(t,out->q)) return 0;
    memcpy(out->origin,t->origin,sizeof out->origin);
    out->scale=t->scale;
    out->scale_factor=1.0+t->scale;
    out->inv_scale_factor=1.0/out->scale_factor;
    out->z_offset=24.0*t->scale;
    quat_to_mat3(out->q,out->m);
    return finite_value(out->inv_scale_factor);
}
int rd_prepared_model_to_world(const rd_prepared_transform *pt,const double point[3],double out[3])
{
    double p0,p1,p2,r0,r1,r2;
    if(!pt || !out || !vector_valid(point,3)) return 0;
    p0=point[0]*pt->scale_factor;
    p1=point[1]*pt->scale_factor;
    p2=(point[2]+pt->z_offset)*pt->scale_factor;
    r0=pt->m[0][0]*p0+pt->m[0][1]*p1+pt->m[0][2]*p2+pt->origin[0];
    r1=pt->m[1][0]*p0+pt->m[1][1]*p1+pt->m[1][2]*p2+pt->origin[1];
    r2=pt->m[2][0]*p0+pt->m[2][1]*p1+pt->m[2][2]*p2+pt->origin[2];
    if(!finite_value(r0)||!finite_value(r1)||!finite_value(r2)) return 0;
    out[0]=r0; out[1]=r1; out[2]=r2;
    return 1;
}
int rd_prepared_world_to_model(const rd_prepared_transform *pt,const double point[3],double out[3])
{
    double d0,d1,d2,r0,r1,r2;
    if(!pt || !out || !vector_valid(point,3)) return 0;
    d0=point[0]-pt->origin[0]; d1=point[1]-pt->origin[1]; d2=point[2]-pt->origin[2];
    r0=(pt->m[0][0]*d0+pt->m[1][0]*d1+pt->m[2][0]*d2)*pt->inv_scale_factor;
    r1=(pt->m[0][1]*d0+pt->m[1][1]*d1+pt->m[2][1]*d2)*pt->inv_scale_factor;
    r2=(pt->m[0][2]*d0+pt->m[1][2]*d1+pt->m[2][2]*d2)*pt->inv_scale_factor-pt->z_offset;
    if(!finite_value(r0)||!finite_value(r1)||!finite_value(r2)) return 0;
    out[0]=r0; out[1]=r1; out[2]=r2;
    return 1;
}
int rd_prepared_model_dir_world(const rd_prepared_transform *pt,const double direction[3],double out[3])
{
    double d0,d1,d2,r0,r1,r2;
    if(!pt || !out || !vector_valid(direction,3)) return 0;
    d0=direction[0]; d1=direction[1]; d2=direction[2];
    r0=pt->m[0][0]*d0+pt->m[0][1]*d1+pt->m[0][2]*d2;
    r1=pt->m[1][0]*d0+pt->m[1][1]*d1+pt->m[1][2]*d2;
    r2=pt->m[2][0]*d0+pt->m[2][1]*d1+pt->m[2][2]*d2;
    if(!finite_value(r0)||!finite_value(r1)||!finite_value(r2)) return 0;
    out[0]=r0; out[1]=r1; out[2]=r2;
    return 1;
}
int rd_prepared_world_dir_model(const rd_prepared_transform *pt,const double direction[3],double out[3])
{
    double d0,d1,d2,r0,r1,r2;
    if(!pt || !out || !vector_valid(direction,3)) return 0;
    d0=direction[0]; d1=direction[1]; d2=direction[2];
    r0=pt->m[0][0]*d0+pt->m[1][0]*d1+pt->m[2][0]*d2;
    r1=pt->m[0][1]*d0+pt->m[1][1]*d1+pt->m[2][1]*d2;
    r2=pt->m[0][2]*d0+pt->m[1][2]*d1+pt->m[2][2]*d2;
    if(!finite_value(r0)||!finite_value(r1)||!finite_value(r2)) return 0;
    out[0]=r0; out[1]=r1; out[2]=r2;
    return 1;
}
int rd_prepared_model_pose_world(const rd_prepared_transform *pt,const rd_skin_pose *pose,rd_skin_pose *out)
{
    double local[4];rd_skin_pose result;
    if(!pt || !out || !pose || !unit(pose->rotation,local) ||
       !rd_prepared_model_to_world(pt,pose->position,result.position)) return 0;
    multiply(pt->q,local,result.rotation);
    if(!unit(result.rotation,result.rotation)) return 0;
    *out=result;return 1;
}
int rd_pose_interpolate(const rd_skin_pose *a,const rd_skin_pose *b,double f,rd_skin_pose *out)
{
    rd_skin_pose result;double qa[4],qb[4],dot=0;unsigned int i;
    if(!a || !b || !out || !finite_value(f) || f<0 || f>1 ||
       !vector_valid(a->position,3) || !vector_valid(b->position,3) ||
       !unit(a->rotation,qa) || !unit(b->rotation,qb)) return 0;
    for(i=0;i<4;++i) dot+=qa[i]*qb[i];
    if(dot<0) { dot=-dot;for(i=0;i<4;++i) qb[i]=-qb[i]; }
    if(dot>0.9995) for(i=0;i<4;++i) result.rotation[i]=(1-f)*qa[i]+f*qb[i];
    else {
        double angle=acos(dot>1?1:dot),denominator=sin(angle);
        for(i=0;i<4;++i) result.rotation[i]=(sin((1-f)*angle)*qa[i]+sin(f*angle)*qb[i])/denominator;
    }
    for(i=0;i<3;++i) result.position[i]=(1-f)*a->position[i]+f*b->position[i];
    if(!vector_valid(result.position,3) || !unit(result.rotation,result.rotation)) return 0;
    *out=result;return 1;
}
int rd_handover_initial(const rd_skin_pose *old_pose,const rd_skin_pose *new_pose,
    const rd_model_transform *old_transform,const rd_model_transform *new_transform,
    const rd_model_transform *render_transform,double fraction,double seconds,
    double scale,rd_physics_initial *out)
{
    rd_skin_pose first,last,sampled;rd_physics_initial result;
    double inverse[4],delta[4],sine,angle;unsigned int i;
    if(!out) return 0;
    memset(out,0,sizeof *out);memset(&result,0,sizeof result);
    if(!finite_value(seconds) || seconds<=0 || !finite_value(scale) || scale<=0 ||
       !rd_model_pose_world(old_transform,old_pose,&first) ||
       !rd_model_pose_world(new_transform,new_pose,&last) ||
       !rd_pose_interpolate(old_pose,new_pose,fraction,&sampled) ||
       !rd_model_pose_world(render_transform,&sampled,&result.pose)) return 0;
    inverse[0]=first.rotation[0];for(i=1;i<4;++i) inverse[i]=-first.rotation[i];
    multiply(last.rotation,inverse,delta);if(!unit(delta,delta)) return 0;
    if(delta[0]<0) for(i=0;i<4;++i) delta[i]=-delta[i];
    sine=sqrt(delta[1]*delta[1]+delta[2]*delta[2]+delta[3]*delta[3]);
    angle=2*atan2(sine,delta[0]);
    for(i=0;i<3;++i) {
        result.linear_velocity[i]=(last.position[i]-first.position[i])*scale/seconds;
        result.angular_velocity[i]=sine>1e-12?delta[i+1]*angle/(sine*seconds):2*delta[i+1]/seconds;
        result.pose.position[i]*=scale;
    }
    if(!vector_valid(result.pose.position,3) || !vector_valid(result.linear_velocity,3) ||
       !vector_valid(result.angular_velocity,3)) return 0;
    *out=result;return 1;
}
