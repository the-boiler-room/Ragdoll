/* Optional local-only protocol. Stock game, network, and renderer ABI tables
 * are untouched. Every module owns its memory; all events/bindings are copies. */
#ifndef KP_RD_BRIDGE_H
#define KP_RD_BRIDGE_H
#include <stdint.h>
#include "rd_corpse.h"

#define RD_BRIDGE_VERSION 9u
#define RD_EVENT_CAPACITY 64u
#define RD_ENTITY_CAPACITY 2048u
#define RD_SCENE_CAPACITY 128u
#define RD_LEGACY_ENTITY_BYTES 236u
#define RD_SESSION_LOCAL_SINGLE_PLAYER 1u
#define RD_EVENT_DEATH 1u
#define RD_EVENT_RETIRE 2u
#define RD_RIG_THUG 1u
#define RD_RIG_RUNT 2u
#define RD_RIG_FEMALE 3u
#define RD_RIG_VIP_STOCK 4u
#define RD_RIG_VIP_GMAN 5u
#define RD_RIG_FROSTY 6u
#define RD_RIG_HOMER 7u
#define RD_CLIP_HUMAN_DEATH1 1u
#define RD_CLIP_THUG_DEATH1 1u
#define RD_CLIP_THUG_CROUCH 2u
#define RD_CLIP_THUG_DEATH2 3u
#define RD_CLIP_THUG_DEATH3 4u
#define RD_CLIP_THUG_DEATH4 5u
#define RD_CLIP_THUG_DEATH5 6u
#define RD_SHOT_CAPACITY 128u

typedef struct rd_entity_key_s { uint32_t epoch,slot,generation; } rd_entity_key;
typedef struct {
    uint32_t version,bytes;
    int (*Geometry)(const rd_entity_key *,rd_corpse_geometry *);
    int (*Hit)(const rd_entity_key *,const float point[3],const float direction[3],float kick,float vertical_kick,uint32_t radial);
} rd_game_services;
typedef struct rd_death_event_s {
    uint32_t version,bytes,kind;
    rd_entity_key key;
    uint32_t rig,clip,server_tick;
    int32_t model_indices[8];
    uint32_t invisible_objects[8];
    float origin[3],angles[3],velocity[3],scale;
    uint32_t impact_valid;
    float impact_point[3],impact_direction[3],impact_kick;
    uint32_t sequence,impact_delta_valid;
    float impact_delta[3];
    uint32_t impact_kickscale_valid;
    float impact_kickscale;
    uint32_t impact_radial;
    uint32_t impact_verticalscale_valid;
    float impact_verticalscale;
} rd_death_event;

typedef struct {
    uint32_t version,bytes,epoch,server_tick,sequence,death_sequence_limit;
    float start[3],end[3],kick;
    uint32_t vertical_kick_valid;
    float vertical_kick;
} rd_shot_event;
typedef struct rd_snapshot_motion_s {
    uint32_t valid,tick,previous_tick;
    int32_t frame,previous_frame;
    float origin[3],previous_origin[3],angles[3],previous_angles[3];
    float scale,previous_scale;
} rd_snapshot_motion;
typedef struct rd_scene_binding_s {
    rd_entity_key key;
    uint32_t part;
    rd_snapshot_motion motion;
} rd_scene_binding;

/* All mesh/normal storage is borrowed for this call only. Callbacks live in
 * the engine and are copied, never retained through a module unload. */
typedef struct rd_light_sources_s {
    uint32_t count;
    float origin[3][3],rgb[3][3],intensity[3];
    uint32_t style[3];
} rd_light_sources;
typedef struct rd_render_services_s {
    uint32_t version,bytes;
    int (*Mesh)(const rd_scene_binding *binding,const void *entity,const char *name,
        const void *mdx,uint32_t mdx_bytes,uint32_t vertex_count,float (*vertices)[4],float (*normals)[3]);
    int (*Bounds)(const rd_scene_binding *binding,const void *entity,float bounds[8][3]);
    /* Query current world sources at the moved body's bounds center. The
     * renderer receives a copy; snapshot and render entities stay untouched. */
    int (*LightSources)(const rd_scene_binding *,const void *entity,const float origin[3],rd_light_sources *);
    int (*CapturePending)(const rd_scene_binding *,const void *entity,const char *model_name);
} rd_render_services;
typedef struct rd_scene_frame_s {
    uint32_t version,bytes,epoch,count,stride;
    const void *entities; /* Borrowed until Clear or the next BindFrame. */
    const rd_scene_binding *bindings; /* Copied before BindFrame returns. */
    const rd_render_services *services; /* Table copied before return. */
} rd_scene_frame;

typedef struct rd_game_api_s {
    uint32_t version,bytes;
    int (*Reset)(uint32_t epoch,uint32_t session_flags,uint32_t server_tick);
    int (*BeginTick)(uint32_t server_tick);
    uint32_t (*Drain)(rd_death_event *events,uint32_t capacity);
    int (*IdentityAt)(uint32_t slot,uint32_t snapshot_tick,rd_entity_key *key);
    uint32_t (*DrainShots)(rd_shot_event *events,uint32_t capacity);
    int (*BindServices)(const rd_game_services *);
} rd_game_api;
typedef const rd_game_api *(*rd_game_query_fn)(uint32_t version,uint32_t bytes);
struct kp_ref_model_s;
typedef struct rd_mdx_sample_s {
    const char *name;
    const void *raw;
    uint32_t bytes,vertices;
} rd_mdx_sample;
typedef struct rd_renderer_api_s {
    uint32_t version,bytes;
    void (*Clear)(void);
    int (*BindFrame)(const rd_scene_frame *frame);
    /* Read a registered MDX without drawing. The descriptor borrows model
     * storage for the current registration; the caller owns the vertices. */
    int (*SampleMDX)(const struct kp_ref_model_s *,int frame,uint32_t capacity,
        float (*points)[4],rd_mdx_sample *out);
} rd_renderer_api;
typedef const rd_renderer_api *(*rd_renderer_query_fn)(uint32_t version,uint32_t bytes);

int rd_key_equal(const rd_entity_key *a,const rd_entity_key *b);
int rd_key_valid(const rd_entity_key *key);
int rd_game_api_valid(const rd_game_api *api);
int rd_renderer_api_valid(const rd_renderer_api *api);
#endif
