/* Cosmetic client actor owner. Original-derived asset tables remain generated
 * local build inputs; this module never reads or writes an asset file. */
#ifndef KP_RD_RUNTIME_H
#define KP_RD_RUNTIME_H
#include "rd_bridge.h"
#include "rd_handover.h"

#define RD_RUNTIME_MAX_VERTICES 1536
#define RD_RUNTIME_MAX_ASSETS 64
/* Render records follow entity lifetimes; only the physics world has 16 slots. */
#define RD_RUNTIME_MAX_ACTORS RD_ENTITY_CAPACITY
typedef struct rd_runtime_part_s {
    const char *name;
    uint32_t slot,first_vertex,vertices,bytes,frame_size,frames_offset;
    uint32_t commands_offset,command_words,metadata_offset;
    uint64_t immutable_hash;
} rd_runtime_part;

typedef struct {
    unsigned int frame;
    const rd_skin_pose *poses;
} rd_runtime_pose_override;

typedef struct rd_runtime_clip_s {
    uint32_t id;
    unsigned int first_frame,last_frame;
    rd_physics_track track;
    /* Optional original ai_move commands for this exact model/clip. NULL
     * retains the canonical rig/clip command bank used by older companions. */
    const double *authored_distances;
    /* Optional ascending original frame indices. A clip can retarget its
     * incoming living frames without changing the shared pose atlas. */
    unsigned int pose_override_count;
    const rd_runtime_pose_override *pose_overrides;
} rd_runtime_clip;
typedef struct rd_runtime_region_s {
    uint32_t slot,hidden_objects,body_mask;
} rd_runtime_region;
typedef struct rd_runtime_damage_region_s {
    uint32_t slot,subobject;
} rd_runtime_damage_region;
typedef struct rd_runtime_asset_s {
    double metres_per_unit;
    unsigned int vertices,bodies,frames,triangles;
    const rd_physics_rig *rig;
    const rd_skin_pose *poses;
    const double *weights;
    const uint32_t *faces,*normal_groups;
    rd_runtime_part parts[3];
    unsigned int clip_count;
    const rd_runtime_clip *clips;
    unsigned int region_count;
    const rd_runtime_region *regions;
    /* Vertex membership is the union of emitted primitive subobjects; the
     * original MDX vertex metadata is not a draw-membership mask. */
    const uint32_t *vertex_objects,*face_parts,*face_objects;
    /* Optional new-model adapters. NULL retains the original dense thug bank
     * and its legacy damage map. UINT32_MAX marks an unsupported pose frame. */
    const uint32_t *pose_indices;
    unsigned int pose_count;
    const rd_runtime_damage_region *damage_regions;
} rd_runtime_asset;
typedef struct rd_runtime_sample_s {
    rd_model_transform transform;
    /* World-space root offset already included in the interpolated MDX
     * vertices. Move the fitted bodies by it without translating vertices twice. */
    double pose_origin_offset[3];
    int frame,old_frame;
    double fraction;
    uint32_t invisible_objects[3];
} rd_runtime_sample;
typedef struct rd_runtime_s rd_runtime;
typedef struct rd_runtime_mover_s rd_runtime_mover;

enum {
    RD_RUNTIME_FAULT_ANIMATION=1,
    RD_RUNTIME_FAULT_POSE=2,
    RD_RUNTIME_FAULT_INITIALIZATION=3,
    RD_RUNTIME_FAULT_PHYSICS=4
};
typedef struct {
    uint32_t count,reason;
    rd_entity_key key;
} rd_runtime_fault_stats;
/* Failed identities remain retired until their entity lifetime ends. These
 * local faults do not clear the shared runtime or replay an old death. */
void rd_runtime_read_faults(const rd_runtime *,rd_runtime_fault_stats *);
uint32_t rd_runtime_actor_fault(const rd_runtime *,const rd_entity_key *);
typedef struct {
    uint32_t queued,applied,missed,dropped,lethal,last_shot,last_body;
    rd_entity_key last_key;
    double last_impulse,last_point[3];
} rd_runtime_impulse_stats;

extern const rd_runtime_asset rd_thug_runtime_asset;
const rd_runtime_clip *rd_runtime_asset_clip(const rd_runtime_asset *,uint32_t id);
rd_runtime *rd_runtime_create(const rd_runtime_asset *,const rd_physics_config *,double now);
/* Borrow immutable assets for this runtime's lifetime; IDs cannot be rebound.
 * All assets use the same world-unit scale and share the one physics world. */
int rd_runtime_register_asset(rd_runtime *,uint32_t rig,const rd_runtime_asset *);
const rd_runtime_asset *rd_runtime_find_asset(const rd_runtime *,uint32_t rig);
/* A model/frame companion shares the canonical anatomical rig. The canonical
 * asset remains the default for its ID. Duplicate complete model identities
 * reject; shared parts defer selection until another part identifies the bank.
 * A captured/render-pending entity retains its chosen asset for that key. */
int rd_runtime_register_variant(rd_runtime *,uint32_t rig,const rd_runtime_asset *);
/* Adapt a registered MP player variant to custom/HD MDX files loaded from the
 * game VFS (e.g. de-wobbled/repositioned player packs). Returns 1 if stock
 * already matches (no-op), 2 if adapted cleanly, or 0 if incompatible.
 * raw[0]=head, raw[1]=legs, raw[2]=body in slot order. */
int rd_runtime_adapt_variant_mdx(rd_runtime *,uint32_t rig,const rd_runtime_asset *base_variant,
    const float (*stock_rest_vertices)[3],const void *const raw[3],const uint32_t bytes[3]);
/* Exact original model directory and frame range identify an animation,
 * independently of its base rig or numeric death-selection shortcut. */
int rd_runtime_set_clip_fade(rd_runtime *,const char *model,unsigned int first,
    unsigned int last,double start,double duration);
const rd_runtime_asset *rd_runtime_find_model_asset(const rd_runtime *,const rd_entity_key *,
    uint32_t rig,uint32_t part,const char *model_name);
/* Exact names in head, legs, body slot order, including hidden parts. */
const rd_runtime_asset *rd_runtime_find_model_tuple(const rd_runtime *,const rd_entity_key *,
    uint32_t rig,const char *const model_names[3]);
const rd_skin_pose *rd_runtime_asset_pose(const rd_runtime_asset *,int frame);
const rd_skin_pose *rd_runtime_clip_pose(const rd_runtime_asset *,const rd_runtime_clip *,int frame);
int rd_runtime_interpolate_pose(const rd_runtime_asset *,const rd_skin_pose *first,
    const rd_skin_pose *last,double fraction,rd_skin_pose *out);
const rd_runtime_clip *rd_runtime_capture_clip(const rd_runtime_asset *,const rd_death_event *,
    const rd_snapshot_motion *,int frame);
void rd_runtime_destroy(rd_runtime *);
/* Wipe all live actors, movers, shots, faults, and clock state while keeping
 * registered assets/variants and the static ODE collision world intact. */
void rd_runtime_reset_session(rd_runtime *,double now,double gravity_z);
/* Rebase the clock origin of a freshly created or reset empty runtime before
 * its first rendered scene (no-op once any scene or body exists). */
void rd_runtime_rebase_empty(rd_runtime *,double now);
int rd_runtime_clear_actors(rd_runtime *,double now);
void rd_runtime_detach_models(rd_runtime *);
int rd_runtime_set_tick_seconds(rd_runtime *,double seconds);
int rd_runtime_add_convex(rd_runtime *,const rd_convex *);
int rd_runtime_prepare_world(rd_runtime *);
void rd_runtime_set_water_query(rd_runtime *,rd_physics_water_fn,void *context);
/* Snapshot endpoints use the same absolute seconds as rd_runtime_frame.
 * Model-local shape storage remains borrowed until removal or destruction. */
rd_runtime_mover *rd_runtime_add_mover(rd_runtime *,const rd_convex *,unsigned int,
    const rd_skin_pose *,const rd_skin_pose *,double first_time,double last_time);
int rd_runtime_mover_motion(rd_runtime *,rd_runtime_mover *,const rd_skin_pose *,const rd_skin_pose *,
    double first_time,double last_time,int discontinuity);
void rd_runtime_remove_mover(rd_runtime *,rd_runtime_mover *);
unsigned int rd_runtime_movers(const rd_runtime *);
int rd_runtime_read_mover(const rd_runtime *,const rd_runtime_mover *,rd_skin_pose *,double linear[3],double angular[3]);
unsigned int rd_runtime_mover_poses(const rd_runtime *,rd_skin_pose *,unsigned int capacity);
/* Authored cosmetic gain in N*s per original kick unit, and per-ray cap.
 * Zero gain or cap disables impulses. Original damage remains authoritative. */
int rd_runtime_set_impactscale(rd_runtime *,double);
int rd_runtime_set_bullet_impactscale(rd_runtime *,double);
int rd_runtime_set_blast_impactscale(rd_runtime *,double);
int rd_runtime_set_blast_z_to_xy(rd_runtime *,double);
int rd_runtime_set_tuning(rd_runtime *,const rd_physics_tuning *);
int rd_runtime_animation_motion(rd_runtime *,const rd_entity_key *,const rd_snapshot_motion *,double endpoint_time);
/* Hold an observed reference until the first simulated boundary at or after
 * arrival_time. Interpolation still targets the original packet endpoint. */
int rd_runtime_schedule_animation_motion(rd_runtime *,const rd_entity_key *,const rd_snapshot_motion *,
    double endpoint_time,double arrival_time);
/* Same as rd_runtime_schedule_animation_motion with an explicit motion interval
 * duration in seconds (default 0.1s for 10 Hz animation frames). */
int rd_runtime_schedule_animation_motion_span(rd_runtime *,const rd_entity_key *,const rd_snapshot_motion *,
    double endpoint_time,double duration_seconds,double arrival_time);
/* Capture-scene-only opt-in experiment. Borrow the selected clip's per-frame
 * ai_move distances. The caller supplies its actual SDK distance scale and
 * physical XY velocity in m/s, including any already-applied impact gain.
 * Snapshot root translation is replaced, not added to these inputs. */
int rd_runtime_actor_authored_motion(rd_runtime *,const rd_entity_key *,const double *distances,
    unsigned int frames,double distance_scale,const double external_velocity[2]);
int rd_runtime_actor_horizontal_carrier(rd_runtime *,const rd_entity_key *,const double external_velocity[2]);
void rd_runtime_release_horizontal(rd_runtime *,const rd_entity_key *);
void rd_runtime_release_vertical(rd_runtime *,const rd_entity_key *);
int rd_runtime_corpse_geometry(const rd_runtime *,const rd_entity_key *,rd_corpse_geometry *);
int rd_runtime_birth_geometry(const rd_runtime *,const rd_entity_key *,rd_corpse_geometry *);
int rd_runtime_opening_geometry(const rd_runtime *,const rd_death_event *,const char *const names[3],
    int frame,rd_corpse_geometry *);
int rd_runtime_hit(rd_runtime *,const rd_entity_key *,const float point[3],const float direction[3],double kick);
/* Radial pressure changes the whole body's linear motion without injecting
 * the total explosion impulse into one small limb. Point shots stay local. */
int rd_runtime_blast_hit(rd_runtime *,const rd_entity_key *,const float point[3],const float direction[3],double kick);
int rd_runtime_set_impulses(rd_runtime *,double gain,double maximum);
int rd_runtime_set_impulse_vector(rd_runtime *,double away,double vertical,double maximum);
/* Exact original model directory/frame window; disabled inherits globals. */
int rd_runtime_set_clip_impulse(rd_runtime *,const char *model,unsigned int first,
    unsigned int last,int enabled,double away,double vertical);
int rd_runtime_set_wake(rd_runtime *,double seconds,double impact_speed);
int rd_runtime_set_rolling_friction(rd_runtime *,double base_length);
/* Apply current snapshot visibility before advancing physics. 1 accepts it,
 * 0 means no captured actor exists, and -1 requests original-behavior fallback
 * (invalid visibility, regrowth, or newly visible uncaptured geometry). */
int rd_runtime_visibility(rd_runtime *,const rd_entity_key *,const uint32_t hidden[3]);
uint32_t rd_runtime_body_mask(const rd_runtime *,const rd_entity_key *);
int rd_runtime_actor_free_ragdoll(const rd_runtime *,const rd_entity_key *);
/* Independent world-horizontal/vertical weapon kick; trace direction stays physical. */
int rd_runtime_weapon_hit(rd_runtime *,const rd_entity_key *,const float *,const float *,double,double,uint32_t);
int rd_runtime_shot(rd_runtime *,const rd_shot_event *);
void rd_runtime_impulses(const rd_runtime *,rd_runtime_impulse_stats *);
/* 1 advances normally; 2 explicitly holds existing bodies across a >1-second
 * render suspension and rebases the cosmetic clock; 0 is a real failure.
 * Normal 30/60/120/240 Hz simulation retains the same 120 Hz fixed ticks. */
int rd_runtime_frame(rd_runtime *,double now,uint32_t scene);
int rd_runtime_mesh(rd_runtime *,const rd_scene_binding *,const rd_death_event *,
    const rd_runtime_sample *,const char *,const void *,uint32_t,uint32_t,float (*)[4],float (*)[3]);
int rd_runtime_mesh_for_models(rd_runtime *,const rd_scene_binding *,const rd_death_event *,
    const rd_runtime_sample *,const char *const model_names[3],const char *,const void *,uint32_t,uint32_t,
    float (*)[4],float (*)[3]);
int rd_runtime_bounds(rd_runtime *,const rd_entity_key *,uint32_t part,float bounds[8][3]);
int rd_runtime_lighting_origin(const rd_runtime *,const rd_entity_key *,float origin[3]);
int rd_runtime_torso_origin(const rd_runtime *,const rd_entity_key *,float out[3]);
/* A pre-render capture can replace the stock mesh in its birth scene. */
void rd_runtime_publish_birth(rd_runtime *,const rd_entity_key *);
void rd_runtime_remove(rd_runtime *,const rd_entity_key *);
int rd_runtime_set_visual_z_offset(rd_runtime *,const rd_entity_key *,double z_offset,int sinking);
uint32_t rd_runtime_keys(const rd_runtime *,rd_entity_key *keys,uint32_t capacity);
int rd_runtime_sleeping(const rd_runtime *,const rd_entity_key *);
int rd_runtime_body_stats(const rd_runtime *,const rd_entity_key *,unsigned int,rd_physics_body_stats *);
int rd_runtime_body_motion(const rd_runtime *,const rd_entity_key *,unsigned int,double linear[3],double angular[3]);
int rd_runtime_poses(const rd_runtime *,const rd_entity_key *,rd_skin_pose *,unsigned int count);
void rd_runtime_stats(const rd_runtime *,rd_physics_stats *,uint32_t *actors,int *failed);
void rd_runtime_set_profile(rd_runtime *,rd_physics_profile *);
void rd_runtime_population(const rd_runtime *,uint32_t *simulating,uint32_t *frozen);
void rd_runtime_last_step_info(const rd_runtime *,unsigned int *steps,unsigned int *substeps,int *skipped);
#ifdef RD_TRACKING_DIAGNOSTICS
int rd_runtime_diagnostic_reference_path(int enabled);
int rd_runtime_diagnostic_scaled_stops(int enabled);
int rd_runtime_diagnostic_scaled_stop_stats(unsigned long *,double *);
int rd_runtime_diagnostic_reference_stats(unsigned long *,double *);
/* Native observer: authored game-unit root and discontinuous input intervals. */
int rd_runtime_authored_reference(const rd_runtime *,const rd_entity_key *,double origin[2],unsigned int *gaps);
#endif
#endif
