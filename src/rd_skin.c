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

static void finalize_skinned_normal(const double direction[3], const double dom[3],
                                    const double unit_in[3], int has_normal,
                                    double normal_out[3])
{
    double length, dom_len;
    if (!has_normal) {
        normal_out[0] = 0.0;
        normal_out[1] = 0.0;
        normal_out[2] = 1.0;
        return;
    }
    length = sqrt(direction[0]*direction[0] + direction[1]*direction[1] + direction[2]*direction[2]);
    dom_len = sqrt(dom[0]*dom[0] + dom[1]*dom[1] + dom[2]*dom[2]);
    if (length >= 0.25 && finite_value(length)) {
        double inv = 1.0 / length;
        normal_out[0] = direction[0] * inv;
        normal_out[1] = direction[1] * inv;
        normal_out[2] = direction[2] * inv;
    } else if (dom_len > 1e-12 && finite_value(dom_len)) {
        double u0 = dom[0] / dom_len;
        double u1 = dom[1] / dom_len;
        double u2 = dom[2] / dom_len;
        if (length > 0.05 && finite_value(length)) {
            double t = (length - 0.05) / 0.20;
            double b0 = t * (direction[0] / length) + (1.0 - t) * u0;
            double b1 = t * (direction[1] / length) + (1.0 - t) * u1;
            double b2 = t * (direction[2] / length) + (1.0 - t) * u2;
            double blen = sqrt(b0*b0 + b1*b1 + b2*b2);
            if (blen > 1e-6 && finite_value(blen)) {
                double inv = 1.0 / blen;
                normal_out[0] = b0 * inv;
                normal_out[1] = b1 * inv;
                normal_out[2] = b2 * inv;
                return;
            }
        }
        normal_out[0] = u0;
        normal_out[1] = u1;
        normal_out[2] = u2;
    } else {
        normal_out[0] = unit_in[0];
        normal_out[1] = unit_in[1];
        normal_out[2] = unit_in[2];
    }
}

int rd_skin_vertex(const double vertex[3], const double normal[3], const double *weights,
                  unsigned int count, const rd_skin_pose *handover, const rd_skin_pose *current,
                  double out[3], double normal_out[3])
{
    double input[3], unit_n[3]={0,0,1}, sum=0, result[3]={0,0,0};
    double direction[3]={0,0,0}, dom[3]={0,0,1}, best_w=-1.0;
    int has_normal=0;
    unsigned int body;
    int axis;
    if(!out) return 0;
    if(!vertex || !weights || !handover || !current || !count || count>RD_SKIN_MAX_BODIES)
        goto invalid;
    for(axis=0;axis<3;++axis) {
        input[axis]=vertex[axis];
        if(!finite_value(input[axis]) || (normal && !finite_value(normal[axis]))) goto invalid;
    }
    if(normal) {
        double authored=sqrt(normal[0]*normal[0]+normal[1]*normal[1]+normal[2]*normal[2]);
        if(!finite_value(authored)) goto invalid;
        if(authored>1e-12) {
            double inv_a=1.0/authored;
            unit_n[0]=normal[0]*inv_a;
            unit_n[1]=normal[1]*inv_a;
            unit_n[2]=normal[2]*inv_a;
            has_normal=1;
        }
    }
    for(body=0;body<count;++body) {
        if(!finite_value(weights[body]) || weights[body]<0 || weights[body]>1) goto invalid;
        sum+=weights[body];
    }
    if(!finite_value(sum) || fabs(sum-1)>1e-6) goto invalid;
    for(body=0;body<count;++body) {
        double start[4], end[4], inverse[4], relative[3], local[3], moved[3], nw;
        if(weights[body]==0) continue;
        if(!unit_quaternion(handover[body].rotation,start) ||
           !unit_quaternion(current[body].rotation,end)) goto invalid;
        for(axis=0;axis<3;++axis) {
            if(!finite_value(handover[body].position[axis]) ||
               !finite_value(current[body].position[axis])) goto invalid;
            relative[axis]=input[axis]-handover[body].position[axis];
            if(!finite_value(relative[axis])) goto invalid;
        }
        nw=weights[body]/sum;
        inverse[0]=start[0]; inverse[1]=-start[1]; inverse[2]=-start[2]; inverse[3]=-start[3];
        rotate(inverse,relative,local);
        rotate(end,local,moved);
        for(axis=0;axis<3;++axis) {
            result[axis]+=nw*(moved[axis]+current[body].position[axis]);
            if(!finite_value(result[axis])) goto invalid;
        }
        if(has_normal) {
            rotate(inverse,unit_n,local);
            rotate(end,local,moved);
            for(axis=0;axis<3;++axis) direction[axis]+=nw*moved[axis];
            if(nw>best_w) {
                best_w=nw;
                dom[0]=moved[0]; dom[1]=moved[1]; dom[2]=moved[2];
            }
        }
    }
    if(normal && normal_out) {
        if(!finite_value(direction[0])||!finite_value(direction[1])||!finite_value(direction[2])) goto invalid;
        finalize_skinned_normal(direction,dom,unit_n,has_normal,normal_out);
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
    double dom[3] = {0.0, 0.0, 1.0}, unit_n[3] = {0.0, 0.0, 1.0}, best_w = -1.0;
    int has_normal = 0;
    unsigned int body;
    if(!out) return 0;
    if(!vertex || !weights || !prepared || !count || count != prepared->count || count > RD_SKIN_MAX_BODIES)
        goto invalid;
    vx = vertex[0]; vy = vertex[1]; vz = vertex[2];
    if(!finite_value(vx) || !finite_value(vy) || !finite_value(vz)) goto invalid;
    if(normal) {
        double authored;
        nx = normal[0]; ny = normal[1]; nz = normal[2];
        if(!finite_value(nx) || !finite_value(ny) || !finite_value(nz)) goto invalid;
        authored = sqrt(nx*nx + ny*ny + nz*nz);
        if(!finite_value(authored)) goto invalid;
        if(authored > 1e-12) {
            double inv_a = 1.0 / authored;
            nx *= inv_a; ny *= inv_a; nz *= inv_a;
            unit_n[0] = nx; unit_n[1] = ny; unit_n[2] = nz;
            has_normal = 1;
        }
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
            if(has_normal) {
                double rn0 = m[0][0]*nx + m[0][1]*ny + m[0][2]*nz;
                double rn1 = m[1][0]*nx + m[1][1]*ny + m[1][2]*nz;
                double rn2 = m[2][0]*nx + m[2][1]*ny + m[2][2]*nz;
                d0 += w * rn0;
                d1 += w * rn1;
                d2 += w * rn2;
                if(w > best_w) {
                    best_w = w;
                    dom[0] = rn0; dom[1] = rn1; dom[2] = rn2;
                }
            }
        }
    }
    if(!finite_value(r0) || !finite_value(r1) || !finite_value(r2)) goto invalid;
    if(normal && normal_out) {
        double direction[3];
        if(!finite_value(d0) || !finite_value(d1) || !finite_value(d2)) goto invalid;
        direction[0] = d0; direction[1] = d1; direction[2] = d2;
        finalize_skinned_normal(direction, dom, unit_n, has_normal, normal_out);
    }
    out[0] = r0; out[1] = r1; out[2] = r2;
    return 1;
invalid:
    out[0] = out[1] = out[2] = 0;
    return 0;
}

void rd_skin_reconcile_normal_groups(const uint32_t *normal_groups,
                                     const unsigned char *eligible,
                                     unsigned int vertex_count,
                                     double (*normals)[3])
{
    double scratch[RD_SKIN_MAX_GROUP_VERTICES][3];
    uint16_t first_v[RD_SKIN_MAX_GROUP_VERTICES];
    uint16_t counts[RD_SKIN_MAX_GROUP_VERTICES];
    unsigned int v, g;

    if(!normal_groups || !normals || vertex_count == 0u || vertex_count > RD_SKIN_MAX_GROUP_VERTICES)
        return;

    for(v = 0u; v < vertex_count; ++v) {
        scratch[v][0] = 0.0;
        scratch[v][1] = 0.0;
        scratch[v][2] = 0.0;
        first_v[v] = (uint16_t)vertex_count;
        counts[v] = 0u;
    }

    for(v = 0u; v < vertex_count; ++v) {
        if(eligible && !eligible[v])
            continue;
        g = normal_groups[v];
        if(g >= vertex_count)
            continue;
        if(!finite_value(normals[v][0]) || !finite_value(normals[v][1]) || !finite_value(normals[v][2]))
            continue;
        if(counts[g] == 0u)
            first_v[g] = (uint16_t)v;
        scratch[g][0] += normals[v][0];
        scratch[g][1] += normals[v][1];
        scratch[g][2] += normals[v][2];
        if(counts[g] < 65535u)
            ++counts[g];
    }

    for(g = 0u; g < vertex_count; ++g) {
        double len2, inv;
        if(counts[g] <= 1u)
            continue;
        len2 = scratch[g][0]*scratch[g][0] + scratch[g][1]*scratch[g][1] + scratch[g][2]*scratch[g][2];
        if(len2 > 1e-12 && finite_value(len2)) {
            inv = 1.0 / sqrt(len2);
            scratch[g][0] *= inv;
            scratch[g][1] *= inv;
            scratch[g][2] *= inv;
        } else if((unsigned int)first_v[g] < vertex_count) {
            unsigned int fv = first_v[g];
            double fl2 = normals[fv][0]*normals[fv][0] + normals[fv][1]*normals[fv][1] + normals[fv][2]*normals[fv][2];
            if(fl2 > 1e-12 && finite_value(fl2)) {
                inv = 1.0 / sqrt(fl2);
                scratch[g][0] = normals[fv][0] * inv;
                scratch[g][1] = normals[fv][1] * inv;
                scratch[g][2] = normals[fv][2] * inv;
            } else {
                scratch[g][0] = 0.0;
                scratch[g][1] = 0.0;
                scratch[g][2] = 1.0;
            }
        }
    }

    for(v = 0u; v < vertex_count; ++v) {
        if(eligible && !eligible[v])
            continue;
        g = normal_groups[v];
        if(g >= vertex_count || counts[g] <= 1u)
            continue;
        normals[v][0] = scratch[g][0];
        normals[v][1] = scratch[g][1];
        normals[v][2] = scratch[g][2];
    }
}
