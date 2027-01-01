#include "../include/kpx_ragdoll_plugin.h"
#include "rd_engine_joy.h"
#include <stddef.h>

void rd_joy_set_host(const kpx_ragdoll_host_t *host);

static const kpx_ragdoll_plugin_t g_ragdoll_plugin_api = {
    KPX_RAGDOLL_PLUGIN_ABI,
    (uint32_t)sizeof(kpx_ragdoll_plugin_t),
    "0.4.21",
    rd_joy_init,
    rd_joy_shutdown,
    rd_joy_disconnect,
    rd_joy_attach_renderer,
    rd_joy_detach_renderer,
    rd_joy_attach_game,
    rd_joy_detach_game,
    rd_joy_server_spawn,
    rd_joy_server_boundary,
    rd_joy_server_frame_begin,
    rd_joy_server_packets_done,
    rd_joy_server_frame_end,
    rd_joy_server_shutdown,
    rd_joy_client_map,
    rd_joy_apply_server_rgt,
    rd_joy_set_clientinfo_models,
    rd_joy_scene_clear,
    rd_joy_begin_snapshot,
    rd_joy_observe_alive,
    rd_joy_observe_alive_info,
    rd_joy_observe_lighting,
    rd_joy_observe_entity,
    rd_joy_get_invisible,
    rd_joy_has_actor,
    rd_joy_bind_entity,
    rd_joy_emit_synthetic_corpses,
    rd_joy_end_snapshot,
    rd_joy_scene_sort,
    rd_joy_before_render,
    rd_joy_muzzleflash,
    rd_joy_bullet_impact,
    rd_joy_flush_impacts,
    rd_joy_explosion,
    rd_joy_should_defer_gibs,
    rd_joy_queue_gib,
    rd_joy_actor_position
};

#if defined(_WIN32)
#define RD_PLUGIN_EXPORT __declspec(dllexport)
#elif defined(__GNUC__) && __GNUC__ >= 4
#define RD_PLUGIN_EXPORT __attribute__((visibility("default")))
#else
#define RD_PLUGIN_EXPORT
#endif

RD_PLUGIN_EXPORT const kpx_ragdoll_plugin_t *KPX_GetRagdollPluginAPI(const kpx_ragdoll_host_t *host)
{
    if (!host || host->abi_version != KPX_RAGDOLL_PLUGIN_ABI ||
        host->struct_bytes < (uint32_t)offsetof(kpx_ragdoll_host_t, client_enum_inline_entities))
        return NULL;
    if (!host->com_printf || !host->cvar_get || !host->cvar_set ||
        !host->cvar_float || !host->cvar_string || !host->cvar_modified ||
        !host->cvar_clear_modified || !host->cvar_var_value ||
        !host->cmd_add || !host->cmd_argc || !host->cmd_argv ||
        !host->fs_load_file || !host->fs_free_file || !host->fs_gamedir ||
        !host->client_is_active || !host->server_is_game || !host->client_time_sec ||
        !host->client_serverframe || !host->client_lerpfrac || !host->client_playernum ||
        !host->client_max_edicts || !host->client_max_models ||
        !host->client_cs_models || !host->client_pmove_origin ||
        !host->client_get_live_entity || !host->client_configstring ||
        !host->client_is_team_game || !host->cm_num_inline_models ||
        !host->cm_point_contents || !host->cm_box_trace ||
        !host->cm_enum_model_brushes || !host->spawn_local_gibs ||
        !host->add_synthetic_part || !host->extract_entity_pose || host->entity_stride == 0u)
        return NULL;
    rd_joy_set_host(host);
    return &g_ragdoll_plugin_api;
}
