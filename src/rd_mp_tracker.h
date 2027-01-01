#ifndef KP_RD_MP_TRACKER_H
#define KP_RD_MP_TRACKER_H

#include "rd_runtime.h"
#include "rd_scene.h"

#define RD_MP_MAX_SLOTS 4096
#define RD_MP_DETACHED_CAP 32
#define RD_MP_MUZZLE_CAP 32
#define RD_MP_RECENT_HIT_CAP 128
#define RD_MP_PENDING_IMPACT_CAP 64
#define RD_MP_EXT_CAP 32
#define RD_MP_TICK_HIST_CAP 32
#define RD_MP_ORPHAN_CAP 32

typedef struct {
    uint32_t tick;
    double time;
} rd_mp_tick_sample;

#define RD_MP_WEAPON_NONE (-1)
#define RD_MP_WEAPON_FLAMETHROWER (-2)
#define RD_MP_WEAPON_NPC_BASE (-100)

#define RD_MP_WCLASS_NONE 0
#define RD_MP_WCLASS_PISTOL 1
#define RD_MP_WCLASS_SHOTGUN 2
#define RD_MP_WCLASS_TOMMYGUN 3
#define RD_MP_WCLASS_HMG 4
#define RD_MP_WCLASS_GRENADE 5
#define RD_MP_WCLASS_BAZOOKA 6
#define RD_MP_WCLASS_MELEE 7
#define RD_MP_WCLASS_FLAME 8
#define RD_MP_WCLASS_SNIPER 9

#define RD_KP_EV_PLAYER_TELEPORT 22
#define RD_KP_EV_OTHER_TELEPORT 23

typedef int (*rd_mp_los_fn)(void *ctx, const float start[3], const float end[3]);

typedef struct {
    double base_kick;
    float kickscale;
    float verticalscale;
    int is_shotgun;
    int is_melee;
    int is_flesh;
    int weapon_class;
} rd_mp_weapon_kick;

typedef void (*rd_mp_weapon_kick_fn)(void *ctx, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out);
typedef void (*rd_mp_gib_fn)(void *ctx, const float pos[3], const float dir[3], int count);
typedef void (*rd_mp_blast_radii_fn)(void *ctx, int weapon, float out_radii[2]);
typedef int (*rd_mp_retire_fn)(void *ctx, const rd_entity_key *key, uint32_t orig_slot,
    uint32_t rig, uint32_t clip, int frame, int skinnum,
    const float origin[3], const float angles[3], float scale,
    const uint32_t invisible_objects[3], const char *const model_names[3]);
typedef void (*rd_mp_round_reset_fn)(void *ctx);

typedef struct {
    int active;
    int seen_this_frame;
    int has_actor;
    int is_player;
    int sinking;
    uint32_t epoch;
    rd_entity_key key;
    uint32_t rig;
    uint32_t clip;
    uint32_t death_sequence;
    double birth_time;
    uint32_t actor_claim_tick;
    int modelindex;
    int skinnum;
    int event_id;
    int frame;
    int prev_frame;
    uint32_t prev_tick;
    float origin[3];
    float prev_origin[3];
    float angles[3];
    float prev_angles[3];
    float velocity[3];
    float launch_velocity[3];
    float scale;
    float prev_scale;
    float start_z;
    float last_z;
    double last_z_time;
    uint32_t last_z_tick;
    float sink_base_z;
    int small_drop_count;
    double small_drop_time;
    double last_drop_rate;
    uint32_t anim_tick;
    int anim_frame;
    int anim_prev_frame;
    double anim_frame_time;
    double anim_last_dt;
    double anim_period;
    double anim_end_time;
    double anim_avail_time;
    float death_origin[3];
    float locked_origin[3];
    float locked_angles[3];
    float motion_origin[3];
    float motion_prev_origin[3];
    float motion_angles[3];
    float motion_prev_angles[3];
    int impact_valid;
    uint32_t impact_death_tick;
    float impact_point[3];
    float impact_direction[3];
    float impact_kick;
    int impact_delta_valid;
    float impact_delta[3];
    int impact_kickscale_valid;
    float impact_kickscale;
    int impact_verticalscale_valid;
    float impact_verticalscale;
    uint32_t impact_radial;
    int impact_weapon;
    double last_seen_time;
    double last_sample_time;
    uint32_t invisible_objects[3];
    uint32_t client_invisible[3];
    float limb_damage[5];
    char model_names[3][128];
    int has_alive_state;
    uint32_t alive_tick;
    int alive_skinnum;
    float alive_origin[3];
    float alive_angles[3];
    float alive_velocity[3];
    float alive_scale;
    double alive_time;
    char alive_model_names[3][128];
    int preframe_hold_frame;
    double preframe_hold_start;
} rd_mp_slot_state;

typedef struct {
    int active;
    rd_entity_key key;
    uint32_t rig;
    uint32_t clip;
    uint32_t death_sequence;
    double birth_time;
    int skinnum;
    float death_origin[3];
    float last_dead_origin[3];
    float locked_origin[3];
    float locked_angles[3];
    float launch_velocity[3];
    float start_z;
    int impact_valid;
    uint32_t impact_death_tick;
    float impact_point[3];
    float impact_direction[3];
    float impact_kick;
    int impact_delta_valid;
    float impact_delta[3];
    int impact_kickscale_valid;
    float impact_kickscale;
    int impact_verticalscale_valid;
    float impact_verticalscale;
    uint32_t impact_radial;
    int impact_weapon;
    double expire_time;
    int frame;
    float scale;
    uint32_t anim_tick;
    int anim_frame;
    int anim_prev_frame;
    double anim_frame_time;
    double anim_last_dt;
    double anim_period;
    double anim_end_time;
    double anim_avail_time;
    char model_names[3][128];
    uint32_t invisible_objects[3];
    uint32_t client_invisible[3];
    float limb_damage[5];
} rd_mp_detached;

typedef struct {
    int valid;
    int entnum;
    int weapon;
    int silenced;
    int origin_is_eye;
    int is_melee;
    int melee_consumed;
    uint32_t packet_seq;
    float origin[3];
    float dir[3];
    double time;
} rd_mp_muzzle;

typedef struct {
    int valid;
    float point[3];
    float dir[3];
    double kick;
    float kickscale;
    float verticalscale;
    float radius;
    uint32_t radial;
    int weapon;
    int weapon_class;
    int is_shotgun;
    int is_flesh;
    float shooter_dist;
    uint32_t packet_seq;
    double time;
    int shooter_entnum;
    float shooter_origin[3];
    int shooter_origin_valid;
    int dir_valid;
    int te_type;
    double fallback_kick;
} rd_mp_recent_hit;

typedef struct {
    int te_type;
    float pos[3];
    float dir[3];
    int has_dir;
    double fallback_kick;
    double time;
    uint32_t packet_seq;
} rd_mp_pending_impact;

typedef struct {
    int active;
    rd_entity_key key;
    uint32_t invisible_objects[3];
    float limb_damage[5];
} rd_mp_ext_corpse;

typedef struct {
    uint32_t epoch;
    uint32_t next_generation;
    uint32_t death_sequence;
    uint32_t server_tick;
    double now;
    double tick_interval;
    double host_tick_interval;
    rd_mp_tick_sample tick_hist[RD_MP_TICK_HIST_CAP];
    uint32_t tick_hist_head;
    uint32_t tick_hist_count;
    int in_snapshot;
    rd_mp_slot_state *slots;
    uint32_t slot_capacity;
    rd_mp_detached detached[RD_MP_DETACHED_CAP];
    rd_mp_muzzle muzzles[RD_MP_MUZZLE_CAP];
    uint32_t muzzle_cursor;
    rd_mp_recent_hit recent_hits[RD_MP_RECENT_HIT_CAP];
    uint32_t hit_cursor;
    rd_mp_weapon_kick_fn weapon_kick_fn;
    void *weapon_kick_ctx;
    rd_mp_gib_fn gib_fn;
    void *gib_ctx;
    rd_mp_blast_radii_fn blast_radii_fn;
    void *blast_radii_ctx;
    rd_mp_retire_fn retire_fn;
    void *retire_ctx;
    rd_mp_round_reset_fn round_reset_fn;
    void *round_reset_ctx;
    int client_dismember_enabled;
    int snap_player_teleports;
    int snap_dead_respawns;
    int snap_had_bodyque;
    int snap_seen_bodyque;
    uint32_t packet_seq;
    rd_mp_pending_impact pending_impacts[RD_MP_PENDING_IMPACT_CAP];
    uint32_t pending_impact_count;
    rd_mp_ext_corpse ext_corpses[RD_MP_EXT_CAP];
    rd_entity_key orphan_keys[RD_MP_ORPHAN_CAP];
    uint32_t orphan_count;
} rd_mp_tracker;

void rd_mp_tracker_init(rd_mp_tracker *t, uint32_t epoch);
void rd_mp_tracker_reset(rd_mp_tracker *t, uint32_t epoch);
void rd_mp_tracker_destroy(rd_mp_tracker *t);
void rd_mp_tracker_set_sv_fps(rd_mp_tracker *t, int sv_fps);
void rd_mp_tracker_set_round_reset_fn(rd_mp_tracker *t, rd_mp_round_reset_fn fn, void *ctx);
void rd_mp_tracker_set_weapon_kick(rd_mp_tracker *t, rd_mp_weapon_kick_fn fn, void *ctx);
void rd_mp_tracker_set_gib_fn(rd_mp_tracker *t, rd_mp_gib_fn fn, void *ctx);
void rd_mp_tracker_set_blast_radii_fn(rd_mp_tracker *t, rd_mp_blast_radii_fn fn, void *ctx);
void rd_mp_tracker_set_retire_callback(rd_mp_tracker *t, rd_mp_retire_fn fn, void *ctx);
void rd_mp_tracker_set_client_dismember(rd_mp_tracker *t, int enabled);

void rd_mp_begin_snapshot(rd_mp_tracker *t, uint32_t server_tick, double now);
double rd_mp_tick_interval(const rd_mp_tracker *t);
int rd_mp_slot_motion_timing(const rd_mp_tracker *t, uint32_t slot_num,
    double *out_end, double *out_duration, double *out_available);
void rd_mp_observe_alive(rd_mp_tracker *t, uint32_t slot_num, const float origin[3], const float angles[3], double now);
void rd_mp_observe_alive_info(rd_mp_tracker *t, uint32_t slot_num, int skinnum,
    const float origin[3], const float angles[3], float scale, const char *const model_names[3], double now);
void rd_mp_end_snapshot(rd_mp_tracker *t, rd_runtime *r, double now);

int rd_mp_compute_blast_dismember(
    const rd_corpse_geometry *geom,
    const float source[3],
    float horizontal,
    float vertical,
    rd_mp_los_fn los_fn,
    void *los_ctx,
    const uint32_t current_invisible[3],
    uint32_t out_invisible[3],
    int *out_removed_groups,
    float out_gib_points[5][3],
    float out_gib_dirs[5][3]);
int rd_mp_bullet_dismember_geometry(
    rd_mp_tracker *t,
    rd_runtime *r,
    const rd_entity_key *key,
    const rd_corpse_geometry *geom,
    unsigned int cap_idx,
    const float hit_point[3],
    const float ray_dir[3],
    int weapon_class,
    uint32_t io_client_invisible[3],
    float io_limb_damage[5]);
void rd_mp_register_ext_corpse(rd_mp_tracker *t, const rd_entity_key *key, const uint32_t invisible[3]);
void rd_mp_unregister_ext_corpse(rd_mp_tracker *t, const rd_entity_key *key);
int rd_mp_get_ext_invisible(const rd_mp_tracker *t, const rd_entity_key *key, uint32_t out_invisible[3]);

int rd_mp_observe_entity(
    rd_mp_tracker *t,
    rd_runtime *r,
    uint32_t slot_num,
    int is_player,
    int max_clients,
    int modelindex,
    int skinnum,
    int event_id,
    int frame,
    const float origin[3],
    float render_z,
    const float angles[3],
    float scale,
    const uint32_t invisible_objects[3],
    const char *const model_names[3],
    rd_scene_binding *out_binding,
    rd_death_event *out_event,
    int *out_has_ragdoll);

void rd_mp_record_muzzle(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3],
    int weapon, int silenced, double now);
void rd_mp_record_muzzle_ex(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3],
    int weapon, int silenced, int origin_is_eye, int is_melee, double now);
void rd_mp_refresh_muzzle(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3]);
void rd_mp_refresh_muzzle_origin(rd_mp_tracker *t, int entnum, const float origin[3]);
void rd_mp_invalidate_muzzle(rd_mp_tracker *t, int entnum);
void rd_mp_queue_bullet_impact(rd_mp_tracker *t, int te_type, const float pos[3], const float dir[3],
    int has_dir, double fallback_kick, double now);
int rd_mp_flush_impacts(rd_mp_tracker *t, rd_runtime *r, double now);
int rd_mp_bullet_impact(rd_mp_tracker *t, rd_runtime *r, const float pos[3], const float dir[3],
    int has_dir, double kick, double now);
int rd_mp_bullet_impact_ex(rd_mp_tracker *t, rd_runtime *r, int te_type, const float pos[3], const float dir[3],
    int has_dir, double fallback_kick, uint32_t packet_seq, int has_packet_seq, double now);
int rd_mp_explosion(rd_mp_tracker *t, rd_runtime *r, const float pos[3], float radius,
    double kick, rd_mp_los_fn los_fn, void *los_ctx, double now);
int rd_mp_explosion_ex(rd_mp_tracker *t, rd_runtime *r, int weapon, const float pos[3], float radius,
    double base_kick, rd_mp_los_fn los_fn, void *los_ctx, double now);
void rd_mp_compute_blast_dir(const float origin[3], const float angles[3],
    const float blast_point[3], float out_dir[3]);

#endif
