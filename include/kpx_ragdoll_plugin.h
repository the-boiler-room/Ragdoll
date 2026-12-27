#ifndef KPX_RAGDOLL_PLUGIN_H
#define KPX_RAGDOLL_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KPX_RAGDOLL_PLUGIN_ABI 1u

typedef int (*kpx_ragdoll_brush_cb_t)(int contents, const double *planes4, unsigned int side_count, void *user);

typedef int (*kpx_ragdoll_inline_ent_cb_t)(
    uint32_t entnum,
    unsigned int inline_model,
    int server_frame,
    double start_time_sec,
    double end_time_sec,
    const float prev_origin[3],
    const float prev_angles[3],
    const float cur_origin[3],
    const float cur_angles[3],
    int continuous,
    void *user);

typedef struct kpx_ragdoll_host_s {
    uint32_t abi_version;
    uint32_t struct_bytes;
    size_t entity_stride;

    void (*com_printf)(const char *fmt, ...);

    void *(*cvar_get)(const char *name, const char *val, int flags);
    void (*cvar_set)(const char *name, const char *val);
    float (*cvar_float)(void *handle);
    const char *(*cvar_string)(void *handle);
    int (*cvar_modified)(void *handle);
    void (*cvar_clear_modified)(void *handle);
    float (*cvar_var_value)(const char *name);

    void (*cmd_add)(const char *name, void (*fn)(void));
    int (*cmd_argc)(void);
    const char *(*cmd_argv)(int idx);

    int (*fs_load_file)(const char *path, void **buf);
    void (*fs_free_file)(void *buf);
    const char *(*fs_gamedir)(void);

    int (*client_is_active)(void);
    int (*server_is_game)(void);
    double (*client_time_sec)(void);
    int (*client_serverframe)(void);
    float (*client_lerpfrac)(void);
    int (*client_playernum)(void);
    int (*client_max_edicts)(void);
    int (*client_max_models)(void);
    int (*client_cs_models)(void);
    void (*client_pmove_origin)(float out[3]);
    int (*client_get_live_entity)(int entnum, float out_origin[3], float out_angles[3]);
    const char *(*client_configstring)(int index);
    int (*client_is_team_game)(void);

    int (*cm_num_inline_models)(void);
    int (*cm_point_contents)(const float point[3], int headnode);
    int (*cm_box_trace)(const float start[3], const float end[3], const float mins[3], const float maxs[3], int headnode, int mask, float *out_fraction, float out_endpos[3]);
    int (*cm_enum_model_brushes)(unsigned int model, kpx_ragdoll_brush_cb_t cb, void *user);

    void (*spawn_local_gibs)(const float pos[3], const float dir[3], int count, int k, int r, float w);
    int (*add_synthetic_part)(
        int ci_idx,
        int part_j,
        const float origin[3],
        const float angles[3],
        int frame,
        int oldframe,
        int use_lerp,
        float scale,
        const void *model_lighting,
        size_t lighting_bytes,
        int has_lighting,
        int renderfx2,
        int bright_team,
        uint32_t invisible_objects);
    void (*extract_entity_pose)(
        const void *entity,
        float origin[3],
        float oldorigin[3],
        float angles[3],
        int *frame,
        int *oldframe,
        float *backlerp,
        float *scale);

    /* Optional (v0.4.21+): enumerate active solid inline BSP brush entities (*1..*N) in cl.frame. */
    int (*client_enum_inline_entities)(kpx_ragdoll_inline_ent_cb_t cb, void *user);

    /* Optional (v0.4.22+): authoritative server tick rate (10..100 Hz) from \x7Fp fps, or 0 if unknown. */
    int (*client_sv_fps)(void);
} kpx_ragdoll_host_t;

typedef struct kpx_ragdoll_plugin_s {
    uint32_t abi_version;
    uint32_t struct_bytes;
    const char *plugin_version;

    void (*init)(void);
    void (*shutdown)(void);
    void (*disconnect)(void);

    void (*attach_renderer)(void *reflib_hinstance);
    void (*detach_renderer)(void);
    void (*attach_game)(void *game_hinstance);
    void (*detach_game)(void);

    void (*server_spawn)(const char *mapname);
    void (*server_boundary)(int server_frame);
    void (*server_frame_begin)(int server_frame);
    void (*server_packets_done)(void);
    void (*server_frame_end)(void);
    void (*server_shutdown)(void);

    void (*client_map)(const char *mapname);
    void (*apply_server_rgt)(const char *vfs_path);
    void (*set_clientinfo_models)(int client_idx, const char *dir, const char *head_override);

    void (*scene_clear)(void);
    void (*begin_snapshot)(uint32_t server_frame, double cl_time_sec);
    void (*observe_alive)(uint32_t entnum, const float origin[3], const float angles[3]);
    void (*observe_alive_info)(uint32_t entnum, int skinnum, const float origin[3], const float angles[3], float scale);
    void (*observe_lighting)(uint32_t entnum, const void *model_lighting, size_t lighting_bytes, int renderfx2, int flags);
    void (*observe_entity)(
        uint32_t entnum,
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
        const char *const model_names[3]);
    void (*get_invisible)(uint32_t entnum, uint32_t out_inv[3]);
    int (*has_actor)(uint32_t entnum);
    void (*bind_entity)(int render_ent_index, uint32_t slot, uint32_t part);
    void (*emit_synthetic_corpses)(void);
    void (*end_snapshot)(void);

    void (*scene_sort)(void *entities, size_t count, size_t stride,
        int (*compare)(const void *, const void *));
    void (*before_render)(double cl_time_sec, const void *entities, int count);

    void (*muzzleflash)(int entnum, const float origin[3], const float angles[3], int weapon, int silenced, int origin_is_eye);
    void (*bullet_impact)(int te_type, const float pos[3], const float dir[3], int has_dir);
    void (*flush_impacts)(void);
    void (*explosion)(int te_type, const float pos[3], int raw_cnt);
    int (*should_defer_gibs)(void);
    void (*queue_gib)(const float pos[3], const float dir[3], int cnt, int k, int r, float w);
    int (*actor_position)(uint32_t entnum, float out_pos[3]);
} kpx_ragdoll_plugin_t;

typedef const kpx_ragdoll_plugin_t *(*kpx_ragdoll_get_api_fn)(const kpx_ragdoll_host_t *host);

#ifdef __cplusplus
}
#endif

#endif
