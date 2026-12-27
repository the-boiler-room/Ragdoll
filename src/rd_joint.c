#include "rd_joint.h"
#include <math.h>
#include <string.h>
#include <limits.h>
#include <float.h>

#define RD_PI 3.14159265358979323846

static int finite_value(double x) { return x == x && x >= -DBL_MAX && x <= DBL_MAX; }
static double clamp(double x, double low, double high) { return x < low ? low : (x > high ? high : x); }
static double norm3(const double v[3]) { return sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); }

static int unit(const double q[4], double out[4])
{
    double scale=0, n=0;
    int i;
    for(i=0;i<4;++i) {
        if(!finite_value(q[i])) return 0;
        if(fabs(q[i])>scale) scale=fabs(q[i]);
    }
    if(scale<1e-12) return 0;
    for(i=0;i<4;++i) { out[i]=q[i]/scale; n+=out[i]*out[i]; }
    n=sqrt(n);
    /* q and -q must drive identically, including 180-degree rotations. */
    for(i=0;i<4;++i) if(out[i]!=0) { if(out[i]<0) n=-n; break; }
    for(i=0;i<4;++i) out[i]/=n;
    return 1;
}

static void multiply(const double a[4], const double b[4], double q[4])
{
    q[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    q[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    q[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    q[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}

static void error_vector(const double from[4], const double to[4], double error[3])
{
    double inverse[4]={from[0],-from[1],-from[2],-from[3]};
    double raw[4], q[4], length, angle;
    int i;
    multiply(to,inverse,raw);
    unit(raw,q);
    length=norm3(q+1);
    angle=length>1e-12 ? 2*atan2(length,q[0])/length : 2;
    for(i=0;i<3;++i) error[i]=q[i+1]*angle;
}

static void constrain(const rd_joint_config *c, const double q[4], double out[4])
{
    double twist[4]={1,0,0,0}, inverse[4], swing[4], allowed[4];
    double length=sqrt(q[0]*q[0]+q[1]*q[1]), angle, y, z, ly, lz, radius;
    if(length>1e-12) { twist[0]=q[0]/length; twist[1]=q[1]/length; }
    inverse[0]=twist[0]; inverse[1]=-twist[1]; inverse[2]=inverse[3]=0;
    multiply(q,inverse,swing);
    length=sqrt(swing[2]*swing[2]+swing[3]*swing[3]);
    angle=length>1e-12 ? 2*atan2(length,swing[0])/length : 2;
    y=swing[2]*angle; z=swing[3]*angle;
    ly=y<0 ? c->swing_y_negative : c->swing_y_positive;
    lz=z<0 ? c->swing_z_negative : c->swing_z_positive;
    radius=sqrt((y/ly)*(y/ly)+(z/lz)*(z/lz));
    if(radius>1) { y/=radius; z/=radius; }
    length=sqrt(y*y+z*z);
    angle=length>1e-12 ? sin(length/2)/length : 0.5;
    allowed[0]=cos(length/2); allowed[1]=0;
    allowed[2]=y*angle; allowed[3]=z*angle;
    angle=clamp(2*atan2(twist[1],twist[0]),c->twist_min,c->twist_max);
    twist[0]=cos(angle/2); twist[1]=sin(angle/2);
    multiply(allowed,twist,out);
}

static int valid_config(const rd_joint_config *c)
{
    int i;
    if(!c) return 0;
    for(i=0;i<3;++i) {
        if(!finite_value(c->stiffness[i]) || c->stiffness[i]<0 ||
           !finite_value(c->damping[i]) || c->damping[i]<0 ||
           !finite_value(c->motor_effort[i]) || c->motor_effort[i]<0) return 0;
    }
    /* Explicit checks avoid relying on struct padding or treating a struct as
     * an array. User muscle multipliers have no artificial upper ceiling. */
#define CHECK_RANGE(field,low,high) if(!finite_value(c->field) || c->field<(low) || c->field>(high)) return 0
    CHECK_RANGE(twist_min,-RD_PI,RD_PI); CHECK_RANGE(twist_max,-RD_PI,RD_PI);
    CHECK_RANGE(swing_y_negative,1e-4,RD_PI-1e-4); CHECK_RANGE(swing_y_positive,1e-4,RD_PI-1e-4);
    CHECK_RANGE(swing_z_negative,1e-4,RD_PI-1e-4); CHECK_RANGE(swing_z_positive,1e-4,RD_PI-1e-4);
    CHECK_RANGE(limit_stiffness,0,1e6); CHECK_RANGE(limit_damping,0,1e6);
    CHECK_RANGE(total_effort,0,DBL_MAX); CHECK_RANGE(tension,0,1);
    CHECK_RANGE(animation_influence,0,DBL_MAX); CHECK_RANGE(relaxed_tension,0,1);
    CHECK_RANGE(relax_start,0,DBL_MAX); CHECK_RANGE(relax_end,0,DBL_MAX);
#undef CHECK_RANGE
    return c->twist_min<=c->twist_max && c->relax_start<c->relax_end;
}

int rd_joint_project_target(const rd_joint_config *c,const double target[4],double out[4])
{
    double q[4],bounded[4];
    if(!out||!target||!valid_config(c)||!unit(target,q))return 0;
    constrain(c,q,bounded);memcpy(out,bounded,sizeof bounded);return 1;
}

int rd_joint_limit_error_fast(const rd_joint_config *c,const double current[4],
                              double out_error[3],double *out_radians)
{
    double q[4],twist[4]={1,0,0,0},inverse[4],swing[4],allowed[4],boundary[4];
    double tlen,slen,angle,y,z,ly,lz,r2,radius,tw,tw_clamped;
    if(!c||!current||!out_error||!out_radians||!unit(current,q))return 0;
    tlen=sqrt(q[0]*q[0]+q[1]*q[1]);
    if(tlen>1e-12){twist[0]=q[0]/tlen;twist[1]=q[1]/tlen;}
    inverse[0]=twist[0];inverse[1]=-twist[1];inverse[2]=inverse[3]=0;
    multiply(q,inverse,swing);
    slen=sqrt(swing[2]*swing[2]+swing[3]*swing[3]);
    angle=slen>1e-12?2*atan2(slen,swing[0])/slen:2;
    y=swing[2]*angle;z=swing[3]*angle;
    ly=y<0?c->swing_y_negative:c->swing_y_positive;
    lz=z<0?c->swing_z_negative:c->swing_z_positive;
    r2=(y/ly)*(y/ly)+(z/lz)*(z/lz);
    tw=2*atan2(twist[1],twist[0]);
    tw_clamped=clamp(tw,c->twist_min,c->twist_max);
    if(r2<=1.0&&tw==tw_clamped){
        out_error[0]=out_error[1]=out_error[2]=0.0;
        *out_radians=0.0;
        return 1;
    }
    if(r2>1.0){radius=sqrt(r2);y/=radius;z/=radius;}
    slen=sqrt(y*y+z*z);
    angle=slen>1e-12?sin(slen/2)/slen:0.5;
    allowed[0]=cos(slen/2);allowed[1]=0;
    allowed[2]=y*angle;allowed[3]=z*angle;
    twist[0]=cos(tw_clamped/2);twist[1]=sin(tw_clamped/2);
    multiply(allowed,twist,boundary);
    error_vector(q,boundary,out_error);
    *out_radians=norm3(out_error);
    return 1;
}

static double drive_strength(const rd_joint_config *c,double age)
{
    double u=clamp((age-c->relax_start)/(c->relax_end-c->relax_start),0,1);
    u=u*u*(3-2*u);
    return c->tension*c->animation_influence*(1-u*(1-c->relaxed_tension));
}

static void limit_error(const rd_joint_config *c,const double q[4],rd_joint_result *result)
{
    double boundary[4];
    constrain(c,q,boundary);
    error_vector(q,boundary,result->limit_error);
    result->limit_error_radians=norm3(result->limit_error);
}

int rd_joint_tracked_stop(const rd_joint_config *c,const double current[4],
                          const double velocity[3],double age,rd_joint_result *result)
{
    double q[4],strength;
    int i;
    memset(result,0,sizeof *result);
    if(!valid_config(c)||!finite_value(age)||age<0||!unit(current,q))return 0;
    strength=drive_strength(c,age);
    for(i=0;i<3;++i){
        double speed=fabs(velocity[i]);
        if(!finite_value(speed)||speed>1e4)return 0;
        /* The unused legacy motor still guarded against overflow. Four
         * radians conservatively bounds any shortest-arc error component.
         * Unusually large finite tuning takes the original exact path. */
        if(!finite_value(c->motor_effort[i]*strength)||
           !finite_value(strength*(4*c->stiffness[i]+c->damping[i]*speed)))return -1;
    }
    limit_error(c,q,result);
    result->drive_strength=strength;
    return 1;
}

int rd_joint_drive(const rd_joint_config *c, const double current[4],
                   const double target[4], const double velocity[3],
                   double age, rd_joint_result *result)
{
    double q[4], t[4], bounded_target[4], drive_error[3];
    double strength, length, scale;
    int i;
    if(!result) return 0;
    memset(result,0,sizeof *result);
    if(!current || !target || !velocity || !valid_config(c) ||
       !finite_value(age) || age<0 || !unit(current,q) || !unit(target,t)) return 0;
    for(i=0;i<3;++i) if(!finite_value(velocity[i]) || fabs(velocity[i])>1e4) return 0;
    constrain(c,t,bounded_target);
    error_vector(q,bounded_target,drive_error);
    limit_error(c,q,result);
    strength=drive_strength(c,age);
    for(i=0;i<3;++i) {
        double effort=c->motor_effort[i]*strength;
        double motor=strength*(c->stiffness[i]*drive_error[i]-c->damping[i]*velocity[i]);
        if(!finite_value(effort)||!finite_value(motor))return 0;
        result->motor_torque[i]=clamp(motor,-effort,effort);
        if(result->motor_torque[i]!=motor) result->saturated=1;
        /* Passive articulation friction persists inside the allowed range and
         * during recovery. Its power is -d*|relative_velocity|^2; fading the
         * animation must not leave a freely oscillating, undamped joint. */
        result->limit_torque[i]=c->limit_stiffness*result->limit_error[i]-c->limit_damping*velocity[i];
        result->torque[i]=result->motor_torque[i]+result->limit_torque[i];
    }
    /* Owner contract: anatomical reactions do not spend muscle effort.
     * The vector cap supplements the authored per-axis motor caps. */
    length=norm3(result->motor_torque);
    if(length>c->total_effort) {
        scale=c->total_effort/length;
        for(i=0;i<3;++i) {
            result->motor_torque[i]*=scale;
            result->torque[i]=result->motor_torque[i]+result->limit_torque[i];
        }
        result->saturated=1;
    }
    result->drive_strength=strength;
    return 1;
}

int rd_clock_due(const rd_clock *clock, double now, unsigned int max_steps,
                 unsigned int *steps, double *fraction)
{
    double ticks, whole, pending;
    if(steps) *steps=0;
    if(fraction) *fraction=0;
    if(!clock || !steps || !fraction || !max_steps || !finite_value(now) ||
       !finite_value(clock->origin) || now<clock->origin) return 0;
    ticks=(now-clock->origin)/RD_STEP_SECONDS;
    if(!finite_value(ticks) || ticks>ULONG_MAX-1.0) return 0;
    whole=floor(ticks+1e-8);
    pending=whole-clock->ticks;
    if(pending<0 || pending>max_steps) return 0;
    *steps=(unsigned int)pending;
    *fraction=clamp(ticks-whole,0,1);
    return 1;
}
