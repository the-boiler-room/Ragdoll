#include "rd_skin.h"
#include <float.h>
#include <math.h>

static int finite_value(double x) { return x == x && x >= -DBL_MAX && x <= DBL_MAX; }

static int unit_quaternion(const double input[4], double output[4])
{
    double scale=0, length=0;
    int i;
    for(i=0;i<4;++i) {
        if(!finite_value(input[i])) return 0;
        if(fabs(input[i])>scale) scale=fabs(input[i]);
    }
    if(scale==0) return 0;
    for(i=0;i<4;++i) { output[i]=input[i]/scale; length+=output[i]*output[i]; }
    length=sqrt(length);
    for(i=0;i<4;++i) output[i]/=length;
    return 1;
}

static void rotate(const double q[4], const double v[3], double out[3])
{
    double t[3];
    t[0]=2*(q[2]*v[2]-q[3]*v[1]);
    t[1]=2*(q[3]*v[0]-q[1]*v[2]);
    t[2]=2*(q[1]*v[1]-q[2]*v[0]);
    out[0]=v[0]+q[0]*t[0]+q[2]*t[2]-q[3]*t[1];
    out[1]=v[1]+q[0]*t[1]+q[3]*t[0]-q[1]*t[2];
    out[2]=v[2]+q[0]*t[2]+q[1]*t[1]-q[2]*t[0];
}

int rd_skin_vertex(const double vertex[3], const double normal[3], const double *weights,
                  unsigned int count, const rd_skin_pose *handover, const rd_skin_pose *current,
                  double out[3], double normal_out[3])
{
    double input[3], sum=0, result[3]={0,0,0};
    double direction[3]={0,0,0};
    unsigned int body;
    int axis;
    if(!out) return 0;
    if(!vertex || !weights || !handover || !current || !count || count>RD_SKIN_MAX_BODIES)
        goto invalid;
    for(axis=0;axis<3;++axis) {
        input[axis]=vertex[axis];
        if(!finite_value(input[axis]) || (normal && !finite_value(normal[axis]))) goto invalid;
    }
    for(body=0;body<count;++body) {
        if(!finite_value(weights[body]) || weights[body]<0 || weights[body]>1) goto invalid;
        sum+=weights[body];
    }
    if(!finite_value(sum) || fabs(sum-1)>1e-6) goto invalid;
    for(body=0;body<count;++body) {
        double start[4], end[4], inverse[4], relative[3], local[3], moved[3];
        if(weights[body]==0) continue;
        if(!unit_quaternion(handover[body].rotation,start) ||
           !unit_quaternion(current[body].rotation,end)) goto invalid;
        for(axis=0;axis<3;++axis) {
            if(!finite_value(handover[body].position[axis]) ||
               !finite_value(current[body].position[axis])) goto invalid;
            relative[axis]=input[axis]-handover[body].position[axis];
            if(!finite_value(relative[axis])) goto invalid;
        }
        inverse[0]=start[0]; inverse[1]=-start[1]; inverse[2]=-start[2]; inverse[3]=-start[3];
        rotate(inverse,relative,local);
        rotate(end,local,moved);
        for(axis=0;axis<3;++axis) {
            result[axis]+=(weights[body]/sum)*(moved[axis]+current[body].position[axis]);
            if(!finite_value(result[axis])) goto invalid;
        }
        if(normal) {
            rotate(inverse,normal,local);
            rotate(end,local,moved);
            for(axis=0;axis<3;++axis)direction[axis]+=(weights[body]/sum)*moved[axis];
        }
    }
    if(normal && normal_out) {
        double length=sqrt(direction[0]*direction[0]+direction[1]*direction[1]+direction[2]*direction[2]);
        double authored=sqrt(normal[0]*normal[0]+normal[1]*normal[1]+normal[2]*normal[2]);
        if(!finite_value(length)||!finite_value(authored))goto invalid;
        /* Keep the authored length so the renderer's stock normalization
         * applies the same rounding when the physical pose is unchanged. */
        for(axis=0;axis<3;++axis)normal_out[axis]=length>1e-12?direction[axis]*(authored/length):normal[axis];
    }
    for(axis=0;axis<3;++axis) out[axis]=result[axis];
    return 1;
invalid:
    for(axis=0;axis<3;++axis) out[axis]=0;
    return 0;
}

int rd_skin_point(const double vertex[3], const double *weights, unsigned int count,
                  const rd_skin_pose *handover, const rd_skin_pose *current, double out[3])
{
    return rd_skin_vertex(vertex,0,weights,count,handover,current,out,0);
}

int rd_skin_prepare(unsigned int count, const rd_skin_pose *handover, const rd_skin_pose *current,
                    rd_skin_prepared *out)
{
    unsigned int body;
    if(!out || !handover || !current || !count || count > RD_SKIN_MAX_BODIES) return 0;
    out->count = count;
    for(body = 0; body < count; ++body) {
        double s[4], e[4], q[4], w, x, y, z, xx, yy, zz, xy, xz, yz, wx, wy, wz;
        int axis;
        out->valid[body] = 0;
        if(!unit_quaternion(handover[body].rotation, s) ||
           !unit_quaternion(current[body].rotation, e)) continue;
        for(axis = 0; axis < 3; ++axis) {
            if(!finite_value(handover[body].position[axis]) ||
               !finite_value(current[body].position[axis])) break;
        }
        if(axis < 3) continue;
        /* q = e * conj(s) */
        q[0] = e[0]*s[0] + e[1]*s[1] + e[2]*s[2] + e[3]*s[3];
        q[1] = -e[0]*s[1] + e[1]*s[0] - e[2]*s[3] + e[3]*s[2];
        q[2] = -e[0]*s[2] + e[1]*s[3] + e[2]*s[0] - e[3]*s[1];
        q[3] = -e[0]*s[3] - e[1]*s[2] + e[2]*s[1] + e[3]*s[0];
        w = q[0]; x = q[1]; y = q[2]; z = q[3];
        xx = x*x; yy = y*y; zz = z*z; xy = x*y; xz = x*z; yz = y*z; wx = w*x; wy = w*y; wz = w*z;
        out->m[body][0][0] = 1.0 - 2.0*(yy + zz);
        out->m[body][0][1] = 2.0*(xy - wz);
        out->m[body][0][2] = 2.0*(xz + wy);
        out->m[body][1][0] = 2.0*(xy + wz);
        out->m[body][1][1] = 1.0 - 2.0*(xx + zz);
        out->m[body][1][2] = 2.0*(yz - wx);
        out->m[body][2][0] = 2.0*(xz - wy);
        out->m[body][2][1] = 2.0*(yz + wx);
        out->m[body][2][2] = 1.0 - 2.0*(xx + yy);
        for(axis = 0; axis < 3; ++axis) {
            const double *hp = handover[body].position;
            const double *r = out->m[body][axis];
            out->t[body][axis] = current[body].position[axis] - (r[0]*hp[0] + r[1]*hp[1] + r[2]*hp[2]);
            if(!finite_value(out->t[body][axis])) break;
        }
        if(axis == 3) out->valid[body] = 1;
    }
    return 1;
}

int rd_skin_vertex_prepared(const double vertex[3], const double normal[3], const double *weights,
                            unsigned int count, const rd_skin_prepared *prepared,
                            double out[3], double normal_out[3])
{
    double vx, vy, vz, nx = 0, ny = 0, nz = 0;
    double sum = 0, r0 = 0, r1 = 0, r2 = 0, d0 = 0, d1 = 0, d2 = 0, inv_sum;
    unsigned int body;
    if(!out) return 0;
    if(!vertex || !weights || !prepared || !count || count != prepared->count || count > RD_SKIN_MAX_BODIES)
        goto invalid;
    vx = vertex[0]; vy = vertex[1]; vz = vertex[2];
    if(!finite_value(vx) || !finite_value(vy) || !finite_value(vz)) goto invalid;
    if(normal) {
        nx = normal[0]; ny = normal[1]; nz = normal[2];
        if(!finite_value(nx) || !finite_value(ny) || !finite_value(nz)) goto invalid;
    }
    for(body = 0; body < count; ++body) {
        double w = weights[body];
        if(!finite_value(w) || w < 0 || w > 1) goto invalid;
        sum += w;
    }
    if(!finite_value(sum) || fabs(sum - 1.0) > 1e-6) goto invalid;
    inv_sum = 1.0 / sum;
    for(body = 0; body < count; ++body) {
        double w = weights[body];
        if(w == 0) continue;
        if(!prepared->valid[body]) goto invalid;
        w *= inv_sum;
        {
            const double (*m)[3] = prepared->m[body];
            const double *t = prepared->t[body];
            r0 += w * (m[0][0]*vx + m[0][1]*vy + m[0][2]*vz + t[0]);
            r1 += w * (m[1][0]*vx + m[1][1]*vy + m[1][2]*vz + t[1]);
            r2 += w * (m[2][0]*vx + m[2][1]*vy + m[2][2]*vz + t[2]);
            if(normal) {
                d0 += w * (m[0][0]*nx + m[0][1]*ny + m[0][2]*nz);
                d1 += w * (m[1][0]*nx + m[1][1]*ny + m[1][2]*nz);
                d2 += w * (m[2][0]*nx + m[2][1]*ny + m[2][2]*nz);
            }
        }
    }
    if(!finite_value(r0) || !finite_value(r1) || !finite_value(r2)) goto invalid;
    if(normal && normal_out) {
        double length = sqrt(d0*d0 + d1*d1 + d2*d2);
        double authored = sqrt(nx*nx + ny*ny + nz*nz);
        if(!finite_value(length) || !finite_value(authored)) goto invalid;
        if(length > 1e-12) {
            double s = authored / length;
            normal_out[0] = d0 * s; normal_out[1] = d1 * s; normal_out[2] = d2 * s;
        } else {
            normal_out[0] = nx; normal_out[1] = ny; normal_out[2] = nz;
        }
    }
    out[0] = r0; out[1] = r1; out[2] = r2;
    return 1;
invalid:
    out[0] = out[1] = out[2] = 0;
    return 0;
}
