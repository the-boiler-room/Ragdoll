/* Optional model/world boundary; no engine or renderer ABI dependency. */
#ifndef KP_RD_HANDOVER_H
#define KP_RD_HANDOVER_H
#include "rd_physics.h"

typedef struct rd_model_transform_s {
    double origin[3],angles[3],scale;
} rd_model_transform;

/* Matches the alias renderer: T(origin) Rz(yaw) Ry(pitch) Rx(-roll)
 * S(1+scale) T(0,0,24*scale). Positions remain in game units here. */
int rd_model_to_world(const rd_model_transform *transform,const double point[3],double out[3]);
int rd_world_to_model(const rd_model_transform *transform,const double point[3],double out[3]);
int rd_model_pose_world(const rd_model_transform *transform,const rd_skin_pose *pose,rd_skin_pose *out);
int rd_world_direction_model(const rd_model_transform *transform,const double direction[3],double out[3]);
int rd_model_direction_world(const rd_model_transform *transform,const double direction[3],double out[3]);
int rd_pose_interpolate(const rd_skin_pose *first,const rd_skin_pose *second,double amount,rd_skin_pose *out);

/* Pose is sampled at the renderer's interpolation. Velocity comes from the
 * two snapshot endpoints and their simulation-time interval, not render dt.
 * Output uses metres and radians/second for the physics boundary. */
typedef struct rd_prepared_transform_s {
    double origin[3],m[3][3],scale,scale_factor,inv_scale_factor,z_offset;
    double q[4];
} rd_prepared_transform;

int rd_transform_prepare(const rd_model_transform *transform,rd_prepared_transform *out);
int rd_prepared_model_to_world(const rd_prepared_transform *pt,const double point[3],double out[3]);
int rd_prepared_world_to_model(const rd_prepared_transform *pt,const double point[3],double out[3]);
int rd_prepared_model_dir_world(const rd_prepared_transform *pt,const double direction[3],double out[3]);
int rd_prepared_world_dir_model(const rd_prepared_transform *pt,const double direction[3],double out[3]);
int rd_prepared_model_pose_world(const rd_prepared_transform *pt,const rd_skin_pose *pose,rd_skin_pose *out);

int rd_handover_initial(const rd_skin_pose *old_pose,const rd_skin_pose *new_pose,
    const rd_model_transform *old_transform,const rd_model_transform *new_transform,
    const rd_model_transform *render_transform,double fraction,double snapshot_seconds,
    double metres_per_unit,rd_physics_initial *out);
#endif
