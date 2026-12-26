/* Standalone optional-ragdoll skinning helper; no game or renderer ABI. */
#ifndef KP_RD_SKIN_H
#define KP_RD_SKIN_H

#include <stdint.h>

#define RD_SKIN_MAX_BODIES 32
#define RD_SKIN_MAX_GROUP_VERTICES 2048u

/* A rigid body's world-space transform. Quaternion order is w,x,y,z.
 * The source position and both poses must use the same coordinate frame. */
typedef struct rd_skin_pose_s {
    double position[3];
    double rotation[4];
} rd_skin_pose;

/* Rebind an actual visible vertex at death and evaluate its later position.
 * For every influence, evaluate current * inverse(handover) * vertex, then
 * blend. Inputs must have 1..32 bodies, finite nonnegative weights summing to
 * one within 1e-6, and finite nonzero quaternions for weighted bodies.
 * Quaternions and the small permitted weight-sum rounding are normalized.
 * Returns 0 and clears out on invalid input or nonfinite intermediate values.
 * out may alias vertex; it must not overlap the weights or pose arrays. */
int rd_skin_point(const double vertex[3], const double *weights, unsigned int count,
                  const rd_skin_pose *handover, const rd_skin_pose *current,
                  double out[3]);

/* Skin the authored normal with the same influences, without translation. */
int rd_skin_vertex(const double vertex[3], const double normal[3], const double *weights,
                  unsigned int count, const rd_skin_pose *handover, const rd_skin_pose *current,
                  double point_out[3], double normal_out[3]);

typedef struct rd_skin_prepared_s {
    unsigned int count;
    double m[RD_SKIN_MAX_BODIES][3][3];
    double t[RD_SKIN_MAX_BODIES][3];
    unsigned char valid[RD_SKIN_MAX_BODIES];
} rd_skin_prepared;

int rd_skin_prepare(unsigned int count, const rd_skin_pose *handover, const rd_skin_pose *current,
                    rd_skin_prepared *out);

int rd_skin_vertex_prepared(const double vertex[3], const double normal[3], const double *weights,
                            unsigned int count, const rd_skin_prepared *prepared,
                            double point_out[3], double normal_out[3]);

/* Reconcile deformed unit normals across shared seam normal_groups using a
 * separate scratch buffer. Only vertices with eligible[v] != 0 (or all vertices
 * when eligible == NULL) are read or written; ineligible vertices (e.g. stock
 * slot-0 vertices when an alt-head override is active) are never touched. */
void rd_skin_reconcile_normal_groups(const uint32_t *normal_groups,
                                     const unsigned char *eligible,
                                     unsigned int vertex_count,
                                     double (*normals)[3]);

#endif
