#ifndef KP_RD_ENGINE_JOY_H
#define KP_RD_ENGINE_JOY_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void rd_joy_init(void);
void rd_joy_shutdown(void);
void rd_joy_disconnect(void);

void rd_joy_attach_renderer(void *reflib_hinstance);
void rd_joy_detach_renderer(void);
void rd_joy_attach_game(void *game_hinstance);
void rd_joy_detach_game(void);

void rd_joy_server_spawn(const char *mapname);
void rd_joy_server_boundary(int server_frame);
void rd_joy_server_frame_begin(int server_frame);
void rd_joy_server_packets_done(void);
void rd_joy_server_frame_end(void);
void rd_joy_server_shutdown(void);

void rd_joy_client_map(const char *mapname);
void rd_joy_clear_corpses(void);
void rd_joy_apply_server_rgt(const char *vfs_path);
void rd_joy_set_clientinfo_models(int client_idx, const char *dir, const char *head_override);

void rd_joy_scene_clear(void);
void rd_joy_begin_snapshot(uint32_t server_frame, double cl_time_sec);
void rd_joy_observe_alive(uint32_t entnum, const float origin[3], const float angles[3]);
void rd_joy_observe_alive_info(uint32_t entnum, int skinnum, const float origin[3], const float angles[3], float scale);
void rd_joy_observe_lighting(uint32_t entnum, const void *model_lighting, size_t lighting_bytes, int renderfx2, int flags);
void rd_joy_observe_entity(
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
void rd_joy_get_invisible(uint32_t entnum, uint32_t out_inv[3]);
int rd_joy_has_actor(uint32_t entnum);
void rd_joy_bind_entity(int render_ent_index, uint32_t slot, uint32_t part);
void rd_joy_emit_synthetic_corpses(void);
void rd_joy_end_snapshot(void);

void rd_joy_scene_sort(void *entities, size_t count, size_t stride,
    int (*compare)(const void *, const void *));
void rd_joy_before_render(double cl_time_sec, const void *entities, int count);

void rd_joy_muzzleflash(int entnum, const float origin[3], const float angles[3], int weapon, int silenced, int origin_is_eye);
void rd_joy_bullet_impact(int te_type, const float pos[3], const float dir[3], int has_dir);
void rd_joy_flush_impacts(void);
void rd_joy_explosion(int te_type, const float pos[3], int raw_cnt);
int rd_joy_should_defer_gibs(void);
void rd_joy_queue_gib(const float pos[3], const float dir[3], int cnt, int k, int r, float w);
int rd_joy_actor_position(uint32_t entnum, float out_pos[3]);

#ifdef __cplusplus
}
#endif

#endif
