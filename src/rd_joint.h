/* Optional modernization. No dependency on engine, renderer, or SDK layouts. */
#ifndef KP_RD_JOINT_H
#define KP_RD_JOINT_H

/* Quaternions are (w,x,y,z), rotations are radians, and torque is N m.
 * Inputs are in the parent's calibrated joint frame. Positive X is the
 * primary twist/flexion axis; Y/Z describe an elliptical swing cone.
 * Gameplay limits are authored rig parameters, not medical measurements. */
typedef struct rd_joint_config_s {
    double stiffness[3], damping[3], motor_effort[3];
    double twist_min, twist_max;
    double swing_y_negative, swing_y_positive;
    double swing_z_negative, swing_z_positive;
    double limit_stiffness, limit_damping, total_effort; /* total_effort caps muscles only. */
    double tension, animation_influence;
    double relax_start, relax_end, relaxed_tension;
} rd_joint_config;

typedef struct rd_joint_result_s {
    double torque[3];
    double motor_torque[3], limit_torque[3];
    double limit_error[3];
    double limit_error_radians, drive_strength;
    int saturated;
} rd_joint_result;

/* Returns 0 for invalid input and clears the result. Rotate joint-frame muscle
 * torque into world space, apply it to the child, and its negative to the
 * parent. The root/pelvis has no animation drive.
 * Muscle torque is bounded per axis and by total_effort. Passive anatomical
 * reaction is separate from that cap, per owner direction, and remains active
 * after animation fades. limit_damping is viscous friction in all directions.
 * torque/limit_torque describe the instantaneous continuous law, not a stable
 * explicit integration scheme. The physics backend solves the passive spring
 * and damper implicitly alongside positional anchors and contacts. */
int rd_joint_drive(const rd_joint_config *config, const double current[4],
                   const double target[4], const double relative_velocity[3],
                   double age_seconds, rd_joint_result *result);

/* Under authored tracking, only the stop error and legacy wake strength are
 * consumed. Returns -1 when the full drive must check a large finite tuning. */
int rd_joint_tracked_stop(const rd_joint_config *,const double current[4],
                          const double velocity[3],double age,rd_joint_result *);

/* Same allowed region as the passive stop law. out may alias target.
 * Invalid input leaves out unchanged and returns zero. */
int rd_joint_project_target(const rd_joint_config *,const double target[4],double out[4]);

/* Fast path for pre-validated rig joint configs: returns 1 on valid quaternion
 * input and writes zero immediately when inside the allowed swing-twist cone. */
int rd_joint_limit_error_fast(const rd_joint_config *,const double current[4],
                              double out_error[3],double *out_radians);

/* No engine timer side effects. Integer tick scheduling avoids accumulated
 * render-delta rounding. Time before the last completed tick is rejected, and large gaps are
 * reported for an explicit caller reset; no catch-up time is silently lost. */
typedef struct rd_clock_s { double origin; unsigned long ticks; } rd_clock;
int rd_clock_due(const rd_clock *clock, double now, unsigned int max_steps,
                 unsigned int *steps, double *fraction);
#define RD_STEP_SECONDS (1.0 / 120.0)

#endif
