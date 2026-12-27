#ifndef KP_RD_PHYSICS_H
#define KP_RD_PHYSICS_H
#include "rd_brush.h"
#include "rd_joint.h"
#include "rd_skin.h"
#include <stdint.h>

#define RD_PHYSICS_MAX_ACTORS 32

/* Keep the native drive comparisons on their explicitly selected controls. */
#if defined(KP_RAGDOLL_STOCK_FULL_DEATHS) && !defined(KP_RAGDOLL_MOTION_CANDIDATE) && \
    !defined(RD_TRACKING_DIAGNOSTICS)
#define RD_PUNK_DEATH4_PROJECTED_DRIVE 1
#endif

typedef struct rd_physics_world_s rd_physics_world;
typedef struct rd_physics_actor_s rd_physics_actor;
typedef struct rd_physics_mover_s rd_physics_mover;
typedef struct rd_physics_dormant_s rd_physics_dormant;
typedef struct {
    rd_physics_actor *actor;
    unsigned int body;
    double distance,point[3];
} rd_physics_ray_hit;

/* Metres, kilograms, seconds, and radians at this boundary. */
typedef struct rd_physics_config_s {
    double gravity[3],friction,contact_cfm,contact_erp;
    unsigned int substeps,iterations;
} rd_physics_config;

enum { RD_MOTOR_INERTIA_ADJACENT=0, RD_MOTOR_INERTIA_RIGID_SUBTREES=1 };

typedef struct {
    /* Optional collision-only capsule in the body's reference frame. A zero
     * radius selects the legacy centered capsule; other fields are ignored.
     * Mass and inertia continue to use the body's authored radius/shaft. */
    double radius,shaft_length;
    double position[3],rotation[4];
} rd_physics_collider;

typedef struct rd_physics_body_s {
    int parent;
    double mass,radius,shaft_length;
    double parent_anchor[3],child_anchor[3];
    double parent_joint_rotation[4],child_joint_rotation[4];
    rd_joint_config joint;
    /* Damping coefficient uses a reference inertia estimate and this ratio;
     * this is not the instantaneous constrained inertia of a contacting chain.
     * Motor damping remains the authored per-axis joint.damping value. */
    double limit_damping_ratio;
    /* Tracking gains only. Zero preserves the cached adjacent-pair estimate;
     * rigid subtrees include retained descendants/complement at each tick.
     * This approximation never changes passive stops or muscle effort caps. */
    unsigned int motor_inertia;
    rd_physics_collider collider;
} rd_physics_body;

/* Shared live/proxy/query geometry. Dimensions and positions are in metres. */
int rd_physics_collider_pose(const rd_physics_body *,const rd_skin_pose *,
    rd_skin_pose *shape,double *radius,double *shaft_length);

typedef struct rd_physics_rig_s {
    unsigned int body_count;
    rd_physics_body bodies[RD_SKIN_MAX_BODIES];
} rd_physics_rig;

typedef struct rd_physics_initial_s {
    rd_skin_pose pose;
    double linear_velocity[3],angular_velocity[3];
} rd_physics_initial;

/* Borrowed, immutable frame-major [frames][bodies][4] wxyz quaternions.
 * The root row is present for layout consistency, but is never driven. */
typedef struct rd_physics_track_s {
    unsigned int frames,bodies;
    double seconds_per_frame;
    const double *rotations;
} rd_physics_track;

typedef struct rd_physics_stats_s {
    unsigned long steps,contacts;
    unsigned long long static_aabb_tests;
    double max_contact_depth,max_speed,max_angular_speed,max_anchor_gap,max_limit_error;
    double max_motor_effort_ratio,max_passive_torque;
    unsigned long moving_contacts,mover_wakes;
} rd_physics_stats;
/* Optional CPU timing in performance-counter ticks, owned by the caller. */
typedef struct {
    uint64_t physics, drive, dynamic_contacts, static_contacts, quick_step, carrier;
    unsigned int substeps;
} rd_physics_profile;
void rd_physics_set_profile(rd_physics_world *,rd_physics_profile *);
typedef int (*rd_physics_water_fn)(void *context,const double point_m[3]);
void rd_physics_set_water_query(rd_physics_world *,rd_physics_water_fn,void *context);
typedef struct rd_physics_body_stats_s {
    double peak_angular_speed,peak_angular_age,peak_limit_error,peak_limit_age;
    double current_speed,current_angular_speed,current_limit_error;
    double peak_contact_depth,peak_contact_age,peak_contact_point[3];
    /* One-based immutable-shape insertion order; zero denotes another body.
     * Map adapters can bind the insertion order to their own brush identities. */
    unsigned int peak_static_shape;
    /* Populated only in RD_TRACKING_DIAGNOSTICS builds, otherwise zero.
     * Root-only cumulative tracking diagnostics; forces are SI units. */
    unsigned long root_supported_substeps,root_vertical_drive_substeps;
    double root_vertical_impulse_ns,root_vertical_speed,root_vertical_force_limit;
    /* Last configured angular tracking motor, in its pre-step configured axes
     * (world axes for root): rad/s, N m, and measured N m. */
    double tracking_speed[3],tracking_limit[3],tracking_torque[3];
    unsigned long tracking_driven_substeps,tracking_saturated_substeps[3];
    double peak_tracking_ratio;
#ifdef RD_TRACKING_DIAGNOSTICS
    /* Actual post-solve linear peak and the configured reference at that step.
     * Reference speed is fitted animation motion, not an original-MDX oracle. */
    double peak_linear_speed,peak_linear_age,reference_speed_at_linear_peak;
    double linear_reference_error_at_peak,peak_reference_speed,peak_reference_age;
#endif
#ifdef RD_SPEED_PEAK_PROBE
    double speed_peak,speed_peak_age,speed_peak_before_solve,speed_peak_reference;
    double speed_peak_static_depth;
    double speed_peak_delta,speed_peak_ball_projection,speed_peak_residual;
    unsigned int speed_peak_contacts,speed_peak_static_shape;
    int speed_peak_has_reference;
    /* Context from the same solver substep as the peak articulated spin. */
    double spin_peak,spin_peak_age,spin_peak_before_solve,spin_peak_static_depth;
    double spin_peak_contact_point[3],spin_peak_contact_normal[3];
    double spin_peak_anchor_torque[3],spin_peak_stop_torque[3],spin_peak_motor_torque[3];
    double spin_peak_motor_cap;
    unsigned int spin_peak_contacts,spin_peak_static_shape;
    int spin_peak_has_reference;
#endif
} rd_physics_body_stats;

/* Runtime multipliers derive from immutable authored joint values. */
typedef struct {
    double animation,animation_time,tension[7],damping,effort;
    double gravity1,time1,gravity2,time2;
    /* Simulation seconds since death; zero disables expiry. Transfer is at
     * the first fixed-tick boundary reaching this age, preserving motion. */
    double freeze_time;
    /* Backend defaults retain authored influence/fade. The console adapter
     * selects absolute influence and its explicit fade toggle. */
    int animation_absolute,animation_fade;
    /* Full moving-pose reference supplied by the optional runtime. */
    int animation_tracking;
#ifdef RD_PUNK_DEATH4_PROJECTED_DRIVE
    int punk_death4_drive;
#endif
    /* Explicit simulation seconds for one exact animation. A zero duration
     * releases control immediately at fade_start. Legacy authored backend
     * callers leave animation_window zero; the console uses this window. */
    int animation_window;
    double fade_start,fade_duration;
} rd_physics_tuning;
void rd_physics_tuning_defaults(rd_physics_tuning *);
int rd_physics_tuning_valid(const rd_physics_tuning *);
int rd_physics_actor_tuning(rd_physics_actor *,const rd_physics_tuning *);
int rd_physics_actor_gravity(rd_physics_actor *,const rd_physics_tuning *,double death_age);
/* Copied world poses for the start/end of the next fixed tick. Contacts and
 * passive stops remain independent. No positions or velocities are teleported. */
int rd_physics_actor_reference(rd_physics_actor *,const rd_skin_pose *,const rd_skin_pose *);
/* Opt-in separated-reference experiment. The reference must contain authored
 * motion only. Seed the already-present external XY velocity in m/s; this does
 * not apply another impulse. Contacts then change that component. Call between
 * ticks. Existing actors retain absolute-reference behavior unless opted in. */
int rd_physics_actor_horizontal_carrier(rd_physics_actor *,const double velocity[2]);
int rd_physics_actor_horizontal_carrier_pure(rd_physics_actor *,const double velocity[2]);
void rd_physics_actor_ages(const rd_physics_actor *,double *animation_age,double *death_age);
void rd_physics_actor_release_vertical(rd_physics_actor *);
int rd_physics_actor_vertical_free(const rd_physics_actor *);
void rd_physics_actor_release_horizontal(rd_physics_actor *);
int rd_physics_actor_horizontal_free(const rd_physics_actor *);
rd_physics_dormant *rd_physics_add_dormant(rd_physics_world *,const rd_physics_rig *,const rd_skin_pose *,uint32_t,double);
void rd_physics_remove_dormant(rd_physics_world *,rd_physics_dormant *);
int rd_physics_dormant_hit(rd_physics_dormant *,unsigned int *body,double point[3],double impulse[3]);
/* Opt-in rigid assembly. Retained authored masses/inertias and collider offsets
 * form one dynamic body, outside the articulated actor-slot array. Initial
 * linear/angular momentum is conserved while relative limb motion is locked. */
rd_physics_dormant *rd_physics_add_rigid(rd_physics_world *,const rd_physics_rig *,
    const rd_physics_initial *,uint32_t,const rd_physics_tuning *,double death_age,double wake_speed);
int rd_physics_read_rigid(const rd_physics_dormant *,rd_physics_initial *,unsigned int count);
int rd_physics_rigid_impulse(rd_physics_dormant *,const double point[3],const double impulse[3],int uniform);
int rd_physics_rigid_settings(rd_physics_dormant *,double wake_speed,double rolling_friction);
int rd_physics_rigid_sleeping(const rd_physics_dormant *);
double rd_physics_rigid_age(const rd_physics_dormant *);
/* Stable corpse identity across articulated/rigid handovers. Assign before
 * stepping; forget it after removing the owner's last body and before reuse. */
void rd_physics_actor_contact_owner(rd_physics_actor *,const void *owner);
void rd_physics_rigid_contact_owner(rd_physics_dormant *,const void *owner);
void rd_physics_forget_contact_owner(rd_physics_world *,const void *owner);
/* Includes pre-expiry velocities after the articulated body has frozen. */
int rd_physics_read_initial(const rd_physics_actor *,rd_physics_initial *,unsigned int count);

rd_physics_world *rd_physics_create(const rd_physics_config *config);
void rd_physics_destroy(rd_physics_world *world);
/* Clear all dynamic actors, movers, dormants, contacts, and stats while
 * retaining the prepared static BSP convex world and spatial index. */
void rd_physics_reset_session(rd_physics_world *world,double gravity_z);
/* The convex storage must remain alive until the world is destroyed. */
int rd_physics_add_convex(rd_physics_world *world,const rd_convex *shape);
/* Rebuild the conservative immutable-world spatial index after additions. */
int rd_physics_prepare(rd_physics_world *world);
/* Borrow immutable model-local convex storage. The pose is the model pivot,
 * in metres, with a world-space wxyz rotation. Motion is authoritative and
 * receives no reaction from cosmetic bodies. */
rd_physics_mover *rd_physics_add_mover(rd_physics_world *,const rd_convex *,unsigned int,const rd_skin_pose *);
/* Target for the end of the next fixed tick; contact substeps follow its
 * rigid interpolation and use the corresponding linear/angular velocity. */
int rd_physics_mover_target(rd_physics_world *,rd_physics_mover *,const rd_skin_pose *);
/* A teleport has no swept velocity. Wake old and new nearby support bodies. */
int rd_physics_mover_snap(rd_physics_world *,rd_physics_mover *,const rd_skin_pose *);
void rd_physics_remove_mover(rd_physics_world *,rd_physics_mover *);
int rd_physics_read_mover(const rd_physics_world *,const rd_physics_mover *,rd_skin_pose *,double linear[3],double angular[3]);
rd_physics_actor *rd_physics_add_actor(rd_physics_world *world,const rd_physics_rig *rig,
    const rd_physics_initial *initial,const rd_physics_track *track);
rd_physics_actor *rd_physics_add_actor_at_age(rd_physics_world *,const rd_physics_rig *,
    const rd_physics_initial *,const rd_physics_track *,double age_seconds);
/* Between ticks, permanently remove complete branches. Retained bits must
 * include the root and every retained body's parent; resurrection is rejected.
 * Surviving poses/velocities/masses are unchanged. Removed read_actor slots
 * retain their last pose for the caller's skinning bookkeeping. */
int rd_physics_keep_bodies(rd_physics_actor *,uint32_t retained);
uint32_t rd_physics_body_mask(const rd_physics_actor *);
/* Optional rolling/spinning contact resistance, in metres (torque/normal
 * force). Zero retains the original ideal-capsule contacts. No air drag. */
int rd_physics_set_rolling_friction(rd_physics_actor *,double length);
/* The caller supplies the already occluded world-space shot segment.
 * Sleeping capsules participate. No game damage or collision mask changes. */
int rd_physics_trace_bodies(rd_physics_world *,const double start[3],const double end[3],rd_physics_ray_hit *);
int rd_physics_trace_bodies_filtered(rd_physics_world *,const double start[3],const double end[3],
    int (*accept)(const rd_physics_actor *,void *),void *context,rd_physics_ray_hit *);
int rd_physics_nearest_body(const rd_physics_actor *,const double point[3],unsigned int *body,double clamped_point[3]);
/* Instantaneous N*s at a world-space point. preserve_linear subtracts the
 * uniform J/total_mass component already represented by lethal handover. */
int rd_physics_add_velocity(rd_physics_actor *,const double delta[3]);
/* Spread a total N*s vector over retained mass, without relative limb velocity
 * or a point torque. Existing linear/angular motion and total J are preserved. */
int rd_physics_uniform_impulse(rd_physics_actor *,const double impulse[3]);
int rd_physics_impulse(rd_physics_actor *,unsigned int body,const double point[3],const double impulse[3],int preserve_linear);
int rd_physics_body_motion(const rd_physics_actor *,unsigned int body,double linear[3],double angular[3]);
void rd_physics_remove_actor(rd_physics_world *world,rd_physics_actor *actor);
/* One 1/120-second tick, split into the configured fixed contact substeps. */
int rd_physics_tick(rd_physics_world *world);
/* The owner must remove the reported body before returning success. Calls
 * occur outside collision traversal and after any contact joints are freed.
 * Exactly one body pointer is supplied. Shared solver errors return failure. */
typedef int (*rd_physics_retire_fn)(void *,rd_physics_actor *,rd_physics_dormant *);
int rd_physics_tick_owned(rd_physics_world *,rd_physics_retire_fn,void *);
int rd_physics_read_actor(const rd_physics_actor *actor,rd_skin_pose *poses,unsigned int count);
int rd_physics_actor_sleeping(const rd_physics_actor *actor);
int rd_physics_actor_frozen(const rd_physics_actor *actor);
int rd_physics_actor_supported(const rd_physics_actor *actor);
void rd_physics_freeze_actor_now(rd_physics_actor *actor);
int rd_physics_read_body_stats(const rd_physics_actor *actor,unsigned int body,rd_physics_body_stats *stats);
#ifdef RD_TRACKING_DIAGNOSTICS
/* Test-only process setting; production builds retain the existing controller. */
int rd_physics_diagnostic_project_reference(int enabled);
int rd_physics_diagnostic_tracking_frequency(unsigned int factor);
int rd_physics_diagnostic_root_frequency(unsigned int factor);
double rd_physics_diagnostic_root_omega(void);
#endif
void rd_physics_read_stats(const rd_physics_world *world,rd_physics_stats *stats);
int rd_physics_world_sleeping(const rd_physics_world *world);
void rd_physics_advance_sleeping_ages(rd_physics_world *world,double dt);
unsigned int rd_physics_last_substeps(const rd_physics_world *world);

#endif
