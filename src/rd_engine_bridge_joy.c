#include "rd_engine_joy.h"
#include "rd_bridge.h"
#include "rd_scene.h"
#include "rd_runtime.h"
#include "rd_renderer_bridge.h"
#include "rd_variant_assets.h"
#include "rd_humanoid_assets.h"
#include "rd_authored_motion.h"
#include "rd_engine_world.h"
#include "rd_numeric.h"
#include "rd_mp_tracker.h"
#include "rd_blast_services.h"
#include "../include/kpx_ragdoll_plugin.h"
#include "../include/rd_kp_constants.h"

static kpx_ragdoll_host_t g_host;

void rd_joy_set_host(const kpx_ragdoll_host_t *host)
{
    memset(&g_host, 0, sizeof g_host);
    if (host) {
        size_t copy_bytes = host->struct_bytes;
        if (copy_bytes > sizeof g_host)
            copy_bytes = sizeof g_host;
        memcpy(&g_host, host, copy_bytes);
        rd_engine_world_set_enum(g_host.cm_enum_model_brushes);
    }
}

#define HOST_CVAR_FLOAT(h)   ((h) && g_host.cvar_float ? g_host.cvar_float(h) : 0.0f)
#define HOST_CVAR_STR(h)     ((h) && g_host.cvar_string ? g_host.cvar_string(h) : "")
#define HOST_CVAR_MOD(h)     ((h) && g_host.cvar_modified ? g_host.cvar_modified(h) : 0)
#define HOST_CVAR_CLRMOD(h)  do { if ((h) && g_host.cvar_clear_modified) g_host.cvar_clear_modified(h); } while (0)
#define HOST_PRINTF(...)     do { if (g_host.com_printf) g_host.com_printf(__VA_ARGS__); } while (0)
#define rd_vec_copy(s, d)    do { (d)[0] = (s)[0]; (d)[1] = (s)[1]; (d)[2] = (s)[2]; } while (0)

#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>
#define _stricmp strcasecmp
#endif
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void *cl_ragdoll;
static void *cl_ragdoll_debug;
static void *cl_ragdoll_perf_log;
static void *cl_ragdoll_clipbrushes;
static void *cl_ragdoll_brushplanes;
static void *cl_ragdoll_brusherror;
static void *cl_ragdoll_impulse;
static void *cl_ragdoll_maximpulse;
static void *cl_ragdoll_rollingfriction;
static void *cl_ragdoll_mp_profile_ver;
static void *cl_ragdoll_worldcache;

#define RD_PERF_LOG_CAP 32768u

typedef struct {
    uint32_t tick;
    double scene_time;
    uint32_t sim_actors;
    uint32_t frozen_actors;
    uint32_t movers;
    double step_us;
    uint32_t substeps;
} rd_perf_sample_t;

static rd_perf_sample_t *perf_ring;
static uint32_t perf_head;
static uint32_t perf_count;
static uint32_t perf_seq;
static int perf_was_enabled;
static char perf_last_val[512];
#ifdef _WIN32
static LARGE_INTEGER perf_qpc_freq;
#endif

static uint64_t rd_perf_now_ticks(void)
{
#ifdef _WIN32
    LARGE_INTEGER q;
    return QueryPerformanceCounter(&q) ? (uint64_t)q.QuadPart : 0;
#else
    struct timespec ts;
    return clock_gettime(CLOCK_MONOTONIC, &ts) == 0
        ? (uint64_t)ts.tv_sec * UINT64_C(1000000000) + (uint64_t)ts.tv_nsec
        : 0;
#endif
}

static double rd_perf_ticks_freq(void)
{
#ifdef _WIN32
    if (perf_qpc_freq.QuadPart <= 0)
        QueryPerformanceFrequency(&perf_qpc_freq);
    return (perf_qpc_freq.QuadPart > 0) ? (double)perf_qpc_freq.QuadPart : 0.0;
#else
    return 1e9;
#endif
}

static unsigned long rd_current_pid(void)
{
#ifdef _WIN32
    return (unsigned long)GetCurrentProcessId();
#else
    return (unsigned long)getpid();
#endif
}

static int rd_replace_file(const char *src, const char *dst)
{
#ifdef _WIN32
    return MoveFileExA(src, dst, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH) ? 1 : 0;
#else
    return rename(src, dst) == 0 ? 1 : 0;
#endif
}

static void *rd_module_symbol(void *mod_handle, const char *name)
{
    if (!mod_handle || !name)
        return NULL;
#ifdef _WIN32
    return (void *)GetProcAddress((HMODULE)mod_handle, name);
#else
    return dlsym(mod_handle, name);
#endif
}

static int perf_val_enabled(const char *s)
{
    return (s && s[0] && strcmp(s, "0") != 0) ? 1 : 0;
}

static int perf_resolve_path(const char *spec, char out[512])
{
    const char *gdir = (g_host.fs_gamedir) ? g_host.fs_gamedir() : NULL;
    size_t len, i;
    int allow_rel_prefix = 0;

    if (!out)
        return 0;
    out[0] = 0;
    if (!spec || !spec[0] || strcmp(spec, "0") == 0 || strcmp(spec, "1") == 0) {
        if (gdir && gdir[0])
            snprintf(out, 512, "%s/ragdoll_perf.csv", gdir);
        else
            snprintf(out, 512, "ragdoll_perf.csv");
        return 1;
    }

    len = strlen(spec);
    if (len < 5u || len >= 240u)
        return 0;
    if (spec[0] == '/' || spec[0] == '\\' || spec[0] == '.')
        return 0;
    if (spec[len - 1u] == '/' || spec[len - 1u] == '\\')
        return 0;
    if (strstr(spec, "..") != NULL)
        return 0;
    for (i = 0u; i < len; ++i) {
        unsigned char c = (unsigned char)spec[i];
        int ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.' || c == '/' || c == '\\';
        if (!ok)
            return 0;
        if ((c == '/' || c == '\\') && i + 1u < len && (spec[i + 1u] == '/' || spec[i + 1u] == '\\'))
            return 0;
    }
    if (_stricmp(spec + len - 4u, ".csv") != 0)
        return 0;
    if (spec[len - 5u] == '/' || spec[len - 5u] == '\\')
        return 0;

    if (!strncmp(spec, "mission-out/", 12) || !strncmp(spec, "mission-out\\", 12) ||
        !strncmp(spec, "build-opt/", 10) || !strncmp(spec, "build-opt\\", 10))
        allow_rel_prefix = 1;

    if (allow_rel_prefix) {
        int n = snprintf(out, 512, "%s", spec);
        return (n > 0 && n < 512) ? 1 : 0;
    }
    if (gdir && gdir[0]) {
        int n = snprintf(out, 512, "%s/%s", gdir, spec);
        return (n > 0 && n < 512) ? 1 : 0;
    }
    {
        int n = snprintf(out, 512, "%s", spec);
        return (n > 0 && n < 512) ? 1 : 0;
    }
}

static int perf_log_flush(const char *explicit_path, int report)
{
    char path[512];
    FILE *f = NULL;
    uint32_t start, i, written = 0u;
    const char *spec = (explicit_path && explicit_path[0]) ? explicit_path
        : (perf_last_val[0] ? perf_last_val : (cl_ragdoll_perf_log ? HOST_CVAR_STR(cl_ragdoll_perf_log) : ""));
    if (!perf_resolve_path(spec, path)) {
        if (report)
            HOST_PRINTF("cl_ragdoll_perf_log: rejected unsafe path (safe relative .csv only)\n");
        return 0;
    }
    if (!perf_ring || perf_count == 0u) {
        if (report)
            HOST_PRINTF("cl_ragdoll_perf_log: no samples buffered\n");
        return 0;
    }
    f = fopen(path, "wb");
    if (!f) {
        if (report)
            HOST_PRINTF("cl_ragdoll_perf_log: cannot write %s\n", path);
        return 0;
    }
    fprintf(f, "tick,scene_time,sim_actors,frozen_actors,movers,step_us,substeps\n");
    start = (perf_count < RD_PERF_LOG_CAP) ? 0u : perf_head;
    for (i = 0u; i < perf_count; ++i) {
        const rd_perf_sample_t *s = &perf_ring[(start + i) % RD_PERF_LOG_CAP];
        fprintf(f, "%u,%.6f,%u,%u,%u,%.3f,%u\n",
            s->tick, s->scene_time, s->sim_actors, s->frozen_actors,
            s->movers, s->step_us, s->substeps);
        ++written;
    }
    fclose(f);
    perf_head = 0u;
    perf_count = 0u;
    if (report)
        HOST_PRINTF("cl_ragdoll_perf_log: wrote %u samples to %s\n", written, path);
    return (int)written;
}

static void perf_log_record(double stime, uint32_t sim, uint32_t frz, uint32_t mov,
    double step_us, uint32_t substeps)
{
    rd_perf_sample_t *dst;
    if (!perf_ring) {
        perf_ring = (rd_perf_sample_t *)calloc(RD_PERF_LOG_CAP, sizeof *perf_ring);
        if (!perf_ring)
            return;
        perf_head = 0u;
        perf_count = 0u;
        perf_seq = 0u;
    }
    dst = &perf_ring[perf_head];
    dst->tick = ++perf_seq;
    dst->scene_time = stime;
    dst->sim_actors = sim;
    dst->frozen_actors = frz;
    dst->movers = mov;
    dst->step_us = step_us;
    dst->substeps = substeps;
    perf_head = (perf_head + 1u) % RD_PERF_LOG_CAP;
    if (perf_count < RD_PERF_LOG_CAP)
        ++perf_count;
}

static void cmd_ragdoll_perf_dump(void)
{
    const char *arg = (g_host.cmd_argc && g_host.cmd_argv && g_host.cmd_argc() >= 2)
        ? g_host.cmd_argv(1) : NULL;
    perf_log_flush(arg, 1);
}

typedef struct {
    const char *name;
    const char *value;
    double low, high;
    void *cvar;
} rd_tune_cvar;

#define RD_MZ_RAILGUN 6
#define RD_CAM_PROBE_MASK (MASK_SOLID | 0x10000)

static rd_tune_cvar tune_vars[] = {
    {"cl_ragdoll_animstrength", "2", 0, 100},
    {"cl_ragdoll_animtime", "1", DBL_MIN, 60},
    {"cl_ragdoll_tension", "0.5", 0, 100},
    {"cl_ragdoll_tension_torso", "0.5", 0, 100},
    {"cl_ragdoll_tension_neck", "1", 0, 100},
    {"cl_ragdoll_tension_larm", "1", 0, 100},
    {"cl_ragdoll_tension_rarm", "1", 0, 100},
    {"cl_ragdoll_tension_lleg", "1", 0, 100},
    {"cl_ragdoll_tension_rleg", "1", 0, 100},
    {"cl_ragdoll_damping", "0.2", 0, 50},
    {"cl_ragdoll_effort", "0.5", 0, 100},
    {"cl_ragdoll_gravity1", "0.5", -10, 10},
    {"cl_ragdoll_gravity1_time", "0.5", 0, 60},
    {"cl_ragdoll_gravity2", "1", -10, 10},
    {"cl_ragdoll_gravity2_time", "0.5", 0, 60},
    {"cl_ragdoll_impactscale", "1", 0, 20},
    {"cl_ragdoll_freezetime", "6", 0, 60},
    {"cl_ragdoll_animfade", "1", 0, 1},
    {"cl_ragdoll_animtracking", "1", 0, 1},
    {"cl_ragdoll_waketime", "4", 0, 60},
    {"cl_ragdoll_wakeimpact", "4", 0, 1000}
#define RD_ANIMATION_FADE(model,clip,first,last,seconds,fadetime,impulse) \
    ,{"cl_ragdoll_fadestart_" model "_" clip, seconds, 0, 60} \
    ,{"cl_ragdoll_fadetime_" model "_" clip, fadetime, 0, 60}
#include "rd_animation_fades.h"
#undef RD_ANIMATION_FADE
    ,{"cl_ragdoll_kick_pistol", "20 5", 0, 200}
    ,{"cl_ragdoll_kick_silenced_pistol", "15 4", 0, 200}
    ,{"cl_ragdoll_kick_shotgun", "0.27 0.25", 0, 200}
    ,{"cl_ragdoll_kick_tommygun", "20 10", 0, 200}
    ,{"cl_ragdoll_kick_hmg", "1.5 0.3", 0, 200}
    ,{"cl_ragdoll_kick_grenade_launcher", "0.8 0.2", 0, 200}
    ,{"cl_ragdoll_kick_bazooka", "1 0.3", 0, 200}
    ,{"cl_ragdoll_kick_flamethrower", "0 1", 0, 200}
    ,{"cl_ragdoll_kick_blackjack", "20 1", 0, 200}
    ,{"cl_ragdoll_kick_crowbar", "15 1", 0, 200}
    ,{"cl_ragdoll_kick_sniper", "1.8 0.25", 0, 200}
    ,{"cl_ragdoll_nogib", "1", 0, 1}
    ,{"cl_ragdoll_gibradius_grenade_launcher", "85", 0, 500}
    ,{"cl_ragdoll_gibradius_bazooka", "80 30", 0, 500}
    ,{"cl_ragdoll_client_dismember", "1", 0, 1}
    ,{"cl_ragdoll_blast_z_to_xy", "0.55", 0, 1}
    ,{"cl_ragdoll_bullet_impactscale", "1", 0, 20}
    ,{"cl_ragdoll_blast_impactscale", "1", 0, 20}
};

static const struct {
    const char *name;
    const char *model;
    const char *default_value;
    unsigned int first, last;
} impulse_profiles[] = {
#define RD_ANIMATION_FADE(model,clip,first,last,seconds,fadetime,impulse) \
    {"cl_ragdoll_impulse_" model "_" clip, model, impulse, first, last},
#include "rd_animation_fades.h"
#undef RD_ANIMATION_FADE
};

static const struct {
    const char *model;
    unsigned int first, last;
} fade_profiles[] = {
#define RD_ANIMATION_FADE(model,clip,first,last,seconds,fadetime,impulse) \
    {model, first, last},
#include "rd_animation_fades.h"
#undef RD_ANIMATION_FADE
};

#define RD_BASE_TUNING_VALUES 21u
#define RD_FADE_PROFILES (sizeof fade_profiles / sizeof fade_profiles[0])

static void *impulse_profile_cvars[sizeof impulse_profiles / sizeof impulse_profiles[0]];

static const rd_renderer_api *renderer;
static const rd_game_api *game;
static rd_runtime *runtime;
static rd_convex *world_shapes;
static int runtime_failed;
static int active;
static uint32_t epoch = 1u;
static uint32_t scene_serial;
static double scene_time;
static int clip_mode;
static unsigned int plane_budget = 32u;
static double brush_error = 1.0;
static char active_map[MAX_QPATH];
static uint64_t active_bsp_checksum;

#define RD_SS_GAME 2
static rd_mp_tracker mp_tracker;
static int mp_tracker_ready;
static int mp_was_wanted;
static int config_initialized;
static rd_runtime *config_runtime;
static double next_debug_report;

static rd_death_event sp_pending[RD_ENTITY_CAPACITY];
static uint16_t sp_pending_slots[RD_ENTITY_CAPACITY];
static unsigned char sp_pending_active[RD_ENTITY_CAPACITY];
static uint32_t sp_pending_count;
static rd_snapshot_motion sp_motions[RD_ENTITY_CAPACITY];
static rd_entity_key sp_motion_keys[RD_ENTITY_CAPACITY];
static int sp_game_active;
static uint32_t sp_game_tick;

static rd_scene_binding *bindings;
static uint32_t binding_capacity;
static int binding_max_index;

static char client_part_names[MAX_CLIENTS][3][MAX_QPATH];
static char base_part_names[3][MAX_QPATH];

#define RD_SYNTH_CORPSE_CAP 24u
#define RD_PENDING_GIB_CAP 16u

typedef struct {
    int active;
    int promoted;
    int retiring;
    int ci_idx;
    uint32_t orig_slot;
    uint32_t rig;
    uint32_t clip;
    uint32_t birth_tick;
    uint32_t last_scheduled_tick;
    uint32_t anim_step;
    int first_frame;
    int last_frame;
    int frame;
    int prev_frame;
    int skinnum;
    rd_entity_key key;
    float origin[3];
    float death_origin[3];
    float prev_origin[3];
    float angles[3];
    float pre_velocity[3];
    float velocity[3];
    float scale;
    float impact_point[3];
    float impact_direction[3];
    float impact_kick;
    float impact_delta[3];
    float impact_kickscale;
    float impact_verticalscale;
    int impact_valid;
    uint32_t invisible_objects[3];
    char model_names[3][MAX_QPATH];
    int has_lighting;
    unsigned char lighting_blob[512];
    size_t lighting_bytes;
    int renderfx2;
    int flags;
    double birth_time;
    double sink_start;
    int sinking;
} rd_synth_corpse;

typedef struct {
    int valid;
    unsigned char lighting_blob[512];
    size_t lighting_bytes;
    int renderfx2;
    int flags;
} rd_slot_lighting;

typedef struct {
    int valid;
    float pos[3];
    float dir[3];
    int cnt;
    int k;
    int r;
    float w;
    double time;
} rd_pending_gib;

typedef struct {
    int active;
    rd_entity_key key;
    uint32_t rig;
    uint32_t clip;
    int frame;
    int skinnum;
    float origin[3];
    float angles[3];
    float scale;
    uint32_t invisible_objects[3];
    char model_names[3][MAX_QPATH];
    double mark_time;
} rd_gibbed_corpse_mark;

static rd_synth_corpse synth_corpses[RD_SYNTH_CORPSE_CAP];
static rd_pending_gib pending_gibs[RD_PENDING_GIB_CAP];
static uint32_t pending_gib_count;
static rd_gibbed_corpse_mark gibbed_corpse_marks[RD_SYNTH_CORPSE_CAP];
static rd_slot_lighting slot_lighting[RD_ENTITY_CAPACITY];
static uint32_t synth_gen = 1u;

static void *find_tune_cvar(const char *name)
{
    unsigned int i;
    for (i = 0; i < (unsigned int)(sizeof tune_vars / sizeof tune_vars[0]); ++i) {
        if (!strcmp(tune_vars[i].name, name))
            return tune_vars[i].cvar;
    }
    return NULL;
}

static int parse_kick_pair(const char *s, int signed_vertical, float out[2]);

static void joy_gib_cb(void *ctx, const float pos[3], const float dir[3], int count)
{
    (void)ctx;
    if (g_host.spawn_local_gibs)
        g_host.spawn_local_gibs(pos, dir, count, 64, 16, 100.0f);
}

static void joy_blast_radii_cb(void *ctx, int weapon, float out_radii[2])
{
    void *c = NULL;
    const char *fallback = NULL;
    const char *s;
    (void)ctx;
    out_radii[0] = 0.0f;
    out_radii[1] = 0.0f;
    if (weapon == MZ_ROCKET) {
        c = find_tune_cvar("cl_ragdoll_gibradius_bazooka");
        fallback = "80 30";
    } else if (weapon == MZ_GRENADE) {
        c = find_tune_cvar("cl_ragdoll_gibradius_grenade_launcher");
        fallback = "85";
    }
    if (!fallback)
        return;
    s = HOST_CVAR_STR(c);
    if (!parse_kick_pair((s && s[0]) ? s : fallback, 0, out_radii)) {
        out_radii[0] = 0.0f;
        out_radii[1] = 0.0f;
    }
}

typedef struct rd_inline_cache_s {
    unsigned int model;
    rd_convex *shapes;
    uint32_t count;
    int failed;
    struct rd_inline_cache_s *next;
} rd_inline_cache;

typedef struct rd_inline_mover_s {
    uint32_t entnum;
    unsigned int model;
    int tick;
    uint32_t seen;
    rd_runtime_mover *mover;
} rd_inline_mover;

static rd_inline_cache *inline_cache;
static rd_inline_mover *inline_movers;
static uint32_t inline_mover_count;
static uint32_t inline_mover_capacity;

static int wanted(void)
{
    return cl_ragdoll && HOST_CVAR_FLOAT(cl_ragdoll) != 0.0f &&
        g_host.client_is_active && g_host.client_is_active();
}

static int sp_game_wanted(void)
{
    return cl_ragdoll && HOST_CVAR_FLOAT(cl_ragdoll) != 0.0f &&
        game != NULL &&
        g_host.server_is_game && g_host.server_is_game() &&
        g_host.cvar_var_value("dedicated") == 0.0f &&
        g_host.cvar_var_value("deathmatch") == 0.0f &&
        g_host.cvar_var_value("coop") == 0.0f;
}

static int debug_enabled(void)
{
    return cl_ragdoll_debug && HOST_CVAR_FLOAT(cl_ragdoll_debug) != 0.0f;
}

static int clips_wanted(void)
{
    return cl_ragdoll_clipbrushes && HOST_CVAR_FLOAT(cl_ragdoll_clipbrushes) != 0.0f;
}

static unsigned int planes_wanted(void)
{
    int v = cl_ragdoll_brushplanes ? (int)HOST_CVAR_FLOAT(cl_ragdoll_brushplanes) : 32;
    if (v < 6)
        v = 6;
    if (v > RD_BRUSH_MAX_PLANES)
        v = RD_BRUSH_MAX_PLANES;
    return (unsigned int)v;
}

static double error_wanted(void)
{
    double v = cl_ragdoll_brusherror ? (double)HOST_CVAR_FLOAT(cl_ragdoll_brusherror) : 1.0;
    if (!(v >= 0.0 && v <= 1000.0))
        v = 1.0;
    return v;
}

static int worldcache_enabled(void)
{
    return !cl_ragdoll_worldcache || HOST_CVAR_FLOAT(cl_ragdoll_worldcache) != 0.0f;
}

static const char *current_client_mapname(void)
{
    int cs_models;
    if (!g_host.client_cs_models || !g_host.client_configstring)
        return NULL;
    cs_models = g_host.client_cs_models();
    if (cs_models <= 0)
        return NULL;
    return g_host.client_configstring(cs_models + 1);
}

static uint64_t hash_bytes64(uint64_t h, const void *data, size_t len)
{
    const unsigned char *p = (const unsigned char *)data;
    size_t i;
    for (i = 0; i < len; ++i) {
        h ^= (uint64_t)p[i];
        h *= UINT64_C(1099511628211);
    }
    return h;
}

static uint64_t compute_bsp_checksum(void)
{
    int inlines;
    int cm;
    unsigned int pb;
    double be;
    uint64_t wfp, h;
    const char *s;

    if (!g_host.cm_num_inline_models)
        return 0u;
    inlines = g_host.cm_num_inline_models();
    if (inlines < 1)
        return 0u;
    cm = clips_wanted();
    pb = planes_wanted();
    be = error_wanted();
    wfp = rd_engine_world_fingerprint(cm);
    if (!wfp)
        return 0u;

    h = UINT64_C(14695981039346656037);
    h = hash_bytes64(h, &wfp, sizeof wfp);
    h = hash_bytes64(h, &inlines, sizeof inlines);
    h = hash_bytes64(h, &cm, sizeof cm);
    h = hash_bytes64(h, &pb, sizeof pb);
    h = hash_bytes64(h, &be, sizeof be);
    if (g_host.fs_gamedir) {
        s = g_host.fs_gamedir();
        if (s && s[0])
            h = hash_bytes64(h, s, strlen(s) + 1);
    }
    if (g_host.client_configstring) {
        /* CS_MAPCHECKSUM == 31 in Kingpin protocol */
        s = g_host.client_configstring(31);
        if (s && s[0])
            h = hash_bytes64(h, s, strlen(s) + 1);
    }
    return h ? h : 1u;
}

static double tuning_value(unsigned int i)
{
    rd_tune_cvar *t = &tune_vars[i];
    double v = t->cvar ? (double)HOST_CVAR_FLOAT(t->cvar) : atof(t->value);
    if (!isfinite(v))
        return atof(t->value);
    if (v < t->low)
        return t->low;
    if (v > t->high)
        return t->high;
    return v;
}

static int parse_pair(const char *s, double out[2])
{
    double a = 0.0, b = 0.0;
    int n;
    if (!s)
        return 0;
    n = sscanf(s, " %lf %lf", &a, &b);
    if (n <= 0 || !isfinite(a))
        return 0;
    if (n == 1)
        b = 0.0;
    if (!isfinite(b))
        return 0;
    out[0] = a;
    out[1] = b;
    return 1;
}

static int parse_kick_pair(const char *s, int signed_vertical, float out[2])
{
    char *end = NULL;
    double horizontal, vertical;
    if (!s || !s[0])
        return 0;
    horizontal = strtod(s, &end);
    if (end == s)
        return 0;
    while (*end == ' ' || *end == '\t')
        ++end;
    vertical = horizontal;
    if (*end) {
        char *start = end;
        vertical = strtod(start, &end);
        if (end == start)
            return 0;
        while (*end == ' ' || *end == '\t')
            ++end;
        if (*end)
            return 0;
    }
    if (!(horizontal >= 0.0 && horizontal <= 500.0 &&
          vertical >= (signed_vertical ? -500.0 : 0.0) && vertical <= 500.0))
        return 0;
    if (!isfinite(horizontal) || !isfinite(vertical))
        return 0;
    out[0] = (float)horizontal;
    out[1] = (float)vertical;
    return 1;
}

static void joy_weapon_kick_by_name(const char *suffix, const char *fallback, float out[2])
{
    char varname[80];
    unsigned int i;
    if (!parse_kick_pair(fallback, 1, out)) {
        out[0] = 1.0f;
        out[1] = 1.0f;
    }
    if (!suffix || !suffix[0])
        return;
    snprintf(varname, sizeof varname, "cl_ragdoll_kick_%s", suffix);
    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        if (!strcmp(tune_vars[i].name, varname)) {
            const char *str = (tune_vars[i].cvar && HOST_CVAR_STR(tune_vars[i].cvar)[0])
                ? HOST_CVAR_STR(tune_vars[i].cvar) : tune_vars[i].value;
            parse_kick_pair(str, 1, out);
            return;
        }
    }
}

static void joy_resolve_weapon_kick(void *ctx, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out)
{
    float scale[2] = {1.0f, 1.0f};
    const char *name = NULL;
    const char *fallback = "1";
    double base_kick = fallback_kick;
    int is_shotgun = 0;
    int is_melee = 0;
    int wclass = RD_MP_WCLASS_NONE;
    (void)ctx;

    if (!out)
        return;

    switch (weapon) {
    case MZ_PISTOL:
    case MZ_PISTOL_DAMAGE_MOD:
        if (silenced) {
            name = "silenced_pistol";
            fallback = "15 4";
        } else {
            name = "pistol";
            fallback = "20 5";
        }
        base_kick = 2.0;
        wclass = RD_MP_WCLASS_PISTOL;
        break;
    case MZ_SPISTOL:
        name = "silenced_pistol";
        fallback = "15 4";
        base_kick = 2.0;
        wclass = RD_MP_WCLASS_PISTOL;
        break;
    case MZ_SHOTGUN:
    case MZ_SSHOTGUN:
        name = "shotgun";
        fallback = "0.27 0.25";
        base_kick = 50.0;
        is_shotgun = 1;
        wclass = RD_MP_WCLASS_SHOTGUN;
        break;
    case MZ_MACHINEGUN:
    case MZ_CHAINGUN1:
    case MZ_CHAINGUN2:
    case MZ_CHAINGUN3:
        name = "tommygun";
        fallback = "20 10";
        base_kick = 2.0;
        wclass = RD_MP_WCLASS_TOMMYGUN;
        break;
    case MZ_BARMACHINEGUN:
    case MZ_BARMACHINEGUN2:
        name = "hmg";
        fallback = "1.5 0.3";
        base_kick = 50.0;
        wclass = RD_MP_WCLASS_HMG;
        break;
    case MZ_BLACKJACK_HIT:
    case MZ_BLACKJACK_SWING:
        name = "blackjack";
        fallback = "20 1";
        base_kick = 2.0;
        is_melee = 1;
        wclass = RD_MP_WCLASS_MELEE;
        break;
    case MZ_CROWBAR_HIT:
    case MZ_CROWBAR_SWING:
        name = "crowbar";
        fallback = "15 1";
        base_kick = 2.0;
        is_melee = 1;
        wclass = RD_MP_WCLASS_MELEE;
        break;
    case RD_MZ_RAILGUN:
        name = "sniper";
        fallback = "1.8 0.25";
        base_kick = 50.0;
        wclass = RD_MP_WCLASS_SNIPER;
        break;
    case MZ_GRENADE:
        name = "grenade_launcher";
        fallback = "0.8 0.2";
        wclass = RD_MP_WCLASS_GRENADE;
        break;
    case MZ_ROCKET:
        name = "bazooka";
        fallback = "1 0.3";
        wclass = RD_MP_WCLASS_BAZOOKA;
        break;
    case RD_MP_WEAPON_FLAMETHROWER:
        name = "flamethrower";
        fallback = "0 1";
        base_kick = 1.0;
        wclass = RD_MP_WCLASS_FLAME;
        break;
    default:
        if (weapon <= RD_MP_WEAPON_NPC_BASE) {
            /* Cast/NPC muzzleflash2 carries monster flash IDs (-100 - flash); use a solid default kick with 1x scale. */
            base_kick = 10.0;
        } else if (te_type == TE_SHOTGUN) {
            name = "shotgun";
            fallback = "0.27 0.25";
            base_kick = 50.0;
            is_shotgun = 1;
            wclass = RD_MP_WCLASS_SHOTGUN;
        } else if (te_type == TE_IMPACT_CONCUSSION) {
            name = "blackjack";
            fallback = "20 1";
            base_kick = 2.0;
            is_melee = 1;
            wclass = RD_MP_WCLASS_MELEE;
        } else {
            /* Unrecognized / mod weapons (e.g. Crash sniper) inherit tommygun impact values. */
            name = "tommygun";
            fallback = "20 10";
            base_kick = 2.0;
            wclass = RD_MP_WCLASS_TOMMYGUN;
        }
        break;
    }

    if (name)
        joy_weapon_kick_by_name(name, fallback, scale);

    out->base_kick = base_kick;
    out->kickscale = scale[0];
    out->verticalscale = scale[1];
    out->is_shotgun = is_shotgun;
    out->is_melee = is_melee;
    out->is_flesh = (te_type == TE_BLOOD || te_type == TE_BLOOD_POOL || te_type == TE_IMPACT_CONCUSSION) ? 1 : 0;
    out->weapon_class = wclass;
}

static void sp_clear_all(void)
{
    memset(sp_pending, 0, sizeof sp_pending);
    memset(sp_pending_slots, 0, sizeof sp_pending_slots);
    memset(sp_pending_active, 0, sizeof sp_pending_active);
    sp_pending_count = 0;
    memset(sp_motions, 0, sizeof sp_motions);
    memset(sp_motion_keys, 0, sizeof sp_motion_keys);
    sp_game_active = 0;
}

static void sp_pending_clear_slot(uint32_t slot)
{
    uint32_t idx;
    if (slot >= RD_ENTITY_CAPACITY)
        return;
    memset(&sp_pending[slot], 0, sizeof sp_pending[slot]);
    if (!sp_pending_active[slot])
        return;
    sp_pending_active[slot] = 0;
    for (idx = 0; idx < sp_pending_count; ++idx) {
        if (sp_pending_slots[idx] == slot) {
            sp_pending_slots[idx] = sp_pending_slots[--sp_pending_count];
            break;
        }
    }
}

static uint32_t sp_identity_tick(uint32_t snapshot_tick)
{
    return (snapshot_tick > 0u && snapshot_tick < sp_game_tick) ? snapshot_tick : sp_game_tick;
}

static int sp_death_for_key(const rd_entity_key *key, rd_death_event *out)
{
    rd_entity_key cur;
    if (out)
        memset(out, 0, sizeof *out);
    if (!out || !sp_game_active || !game || !rd_key_valid(key) || key->epoch != epoch ||
        key->slot >= RD_ENTITY_CAPACITY || !sp_pending_active[key->slot] ||
        !game->IdentityAt(key->slot, sp_game_tick, &cur) || !rd_key_equal(&cur, key) ||
        !rd_key_equal(&sp_pending[key->slot].key, key) || sp_pending[key->slot].kind != RD_EVENT_DEATH)
        return 0;
    *out = sp_pending[key->slot];
    return 1;
}

static int sp_death_model_names(const rd_death_event *event, const char *names[3])
{
    unsigned int part;
    int max_models = g_host.client_max_models();
    int cs_models = g_host.client_cs_models();
    if (!event)
        return 0;
    for (part = 0; part < 3u; ++part) {
        int32_t index = event->model_indices[part];
        const char *mname;
        if (index <= 0 || index >= max_models)
            return 0;
        mname = g_host.client_configstring(cs_models + index);
        if (!mname || !mname[0])
            return 0;
        names[part] = mname;
    }
    return 1;
}

static int sp_corpse_geometry(const rd_entity_key *key, rd_corpse_geometry *out)
{
    unsigned int saved = rd_numeric_begin();
    rd_death_event ev;
    int res = runtime && !runtime_failed && sp_death_for_key(key, &ev) &&
        rd_runtime_corpse_geometry(runtime, key, out);
    rd_numeric_end(saved);
    return res;
}

static int sp_birth_geometry(const rd_entity_key *key, rd_corpse_geometry *out)
{
    unsigned int saved = rd_numeric_begin();
    rd_death_event ev;
    int res = runtime && !runtime_failed && sp_death_for_key(key, &ev) &&
        rd_runtime_birth_geometry(runtime, key, out);
    rd_numeric_end(saved);
    return res;
}

static int sp_opening_geometry(const rd_death_event *event, int frame, rd_corpse_geometry *out)
{
    unsigned int saved = rd_numeric_begin();
    const char *names[3] = {NULL, NULL, NULL};
    rd_entity_key id;
    int res = 0;
    if (runtime && !runtime_failed && sp_game_active && game && event &&
        event->server_tick == sp_game_tick &&
        game->IdentityAt(event->key.slot, sp_game_tick, &id) &&
        rd_key_equal(&event->key, &id) &&
        sp_death_model_names(event, names)) {
        res = rd_runtime_opening_geometry(runtime, event, names, frame, out);
    }
    rd_numeric_end(saved);
    return res;
}

static int sp_corpse_hit(const rd_entity_key *key, const float *point, const float *direction,
    float kick, float vertical_kick, uint32_t radial)
{
    unsigned int saved = rd_numeric_begin();
    rd_death_event ev;
    int res = runtime && !runtime_failed && radial <= 1u && sp_death_for_key(key, &ev) &&
        rd_runtime_weapon_hit(runtime, key, point, direction, kick, vertical_kick, radial);
    rd_numeric_end(saved);
    return res;
}

static const rd_blast_services sp_game_services = {
    {RD_BRIDGE_VERSION, sizeof(rd_blast_services), sp_corpse_geometry, sp_corpse_hit},
    sp_birth_geometry,
    sp_opening_geometry
};

static void migrate_legacy_mp_impulses(void)
{
    static const char *const models[3] = {"male_thug", "male_runt", "female_chick"};
    static const char *const clips[5] = {"death1", "death2", "death3", "death4", "crouch"};
    static const char *const legacy_vals[5] = {"0 10", "0 10", "0 8", "0 16", "0 10"};
    unsigned int m, c, idx;

    if (!cl_ragdoll_mp_profile_ver)
        cl_ragdoll_mp_profile_ver = g_host.cvar_get("cl_ragdoll_mp_profile_ver", "0", 0);
    if (cl_ragdoll_mp_profile_ver && HOST_CVAR_FLOAT(cl_ragdoll_mp_profile_ver) >= 1.0f)
        return;

    for (m = 0; m < 3u; ++m) {
        unsigned int indices[5];
        int all_legacy = 1;
        for (c = 0; c < 5u; ++c) {
            char expected[80];
            int found = 0;
            snprintf(expected, sizeof expected, "cl_ragdoll_impulse_%s_%s", models[m], clips[c]);
            for (idx = 0; idx < RD_FADE_PROFILES; ++idx) {
                if (!strcmp(impulse_profiles[idx].name, expected)) {
                    indices[c] = idx;
                    found = 1;
                    break;
                }
            }
            if (!found || !impulse_profile_cvars[indices[c]] ||
                strcmp(HOST_CVAR_STR(impulse_profile_cvars[indices[c]]), legacy_vals[c]) != 0) {
                all_legacy = 0;
                break;
            }
        }
        if (all_legacy) {
            for (c = 0; c < 5u; ++c) {
                idx = indices[c];
                g_host.cvar_set(impulse_profiles[idx].name, impulse_profiles[idx].default_value);
            }
        }
    }

    g_host.cvar_set("cl_ragdoll_mp_profile_ver", "1");
    HOST_CVAR_CLRMOD(cl_ragdoll_mp_profile_ver);
}

static void configure_runtime(void)
{
    rd_physics_tuning t;
    double imp[2] = {0.0, 0.0};
    double maximp = 10000.0;
    double roll = 0.002;
    unsigned int i;
    int dirty;

    if (!runtime)
        return;

    migrate_legacy_mp_impulses();
    dirty = !config_initialized || config_runtime != runtime;

    if (!dirty) {
        for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
            if (!tune_vars[i].cvar || HOST_CVAR_MOD(tune_vars[i].cvar)) {
                dirty = 1;
                break;
            }
        }
    }
    if (!dirty && ((!cl_ragdoll_impulse || HOST_CVAR_MOD(cl_ragdoll_impulse)) ||
                   (!cl_ragdoll_maximpulse || HOST_CVAR_MOD(cl_ragdoll_maximpulse)) ||
                   (!cl_ragdoll_rollingfriction || HOST_CVAR_MOD(cl_ragdoll_rollingfriction))))
        dirty = 1;
    if (!dirty) {
        for (i = 0; i < RD_FADE_PROFILES; ++i) {
            if (!impulse_profile_cvars[i] || HOST_CVAR_MOD(impulse_profile_cvars[i])) {
                dirty = 1;
                break;
            }
        }
    }
    if (!dirty)
        return;

    rd_physics_tuning_defaults(&t);
    t.animation = tuning_value(0);
    for (i = 0; i < 7; ++i)
        t.tension[i] = tuning_value(2 + i);
    t.damping = tuning_value(9);
    t.effort = tuning_value(10);
    t.gravity1 = tuning_value(11);
    t.time1 = tuning_value(12);
    t.gravity2 = tuning_value(13);
    t.time2 = tuning_value(14);
    rd_runtime_set_impactscale(runtime, tuning_value(15));
    {
        void *bs = find_tune_cvar("cl_ragdoll_bullet_impactscale");
        double bv = bs ? (double)HOST_CVAR_FLOAT(bs) : 1.0;
        double v = isfinite(bv) ? (bv < 0.0 ? 0.0 : (bv > 20.0 ? 20.0 : bv)) : 1.0;
        rd_runtime_set_bullet_impactscale(runtime, v);
    }
    {
        void *xs = find_tune_cvar("cl_ragdoll_blast_impactscale");
        double xv = xs ? (double)HOST_CVAR_FLOAT(xs) : 1.0;
        double v = isfinite(xv) ? (xv < 0.0 ? 0.0 : (xv > 20.0 ? 20.0 : xv)) : 1.0;
        rd_runtime_set_blast_impactscale(runtime, v);
    }
    t.freeze_time = tuning_value(16);
    t.animation_absolute = 1;
    t.animation_fade = tuning_value(17) != 0.0;
    t.animation_tracking = tuning_value(18) != 0.0;
    rd_runtime_set_wake(runtime, tuning_value(19), tuning_value(20) * rd_thug_runtime_asset.metres_per_unit);
    {
        void *zxy = find_tune_cvar("cl_ragdoll_blast_z_to_xy");
        const char *zs = HOST_CVAR_STR(zxy);
        double v = (zs && zs[0]) ? (double)HOST_CVAR_FLOAT(zxy) : 0.55;
        if (!(v >= 0.0 && v <= 1.0))
            v = 0.55;
        rd_runtime_set_blast_z_to_xy(runtime, v);
    }
    rd_runtime_set_tuning(runtime, &t);

    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        double start = tuning_value(RD_BASE_TUNING_VALUES + i * 2u);
        double dur = tuning_value(RD_BASE_TUNING_VALUES + i * 2u + 1u);
        rd_runtime_set_clip_fade(runtime, fade_profiles[i].model,
            fade_profiles[i].first, fade_profiles[i].last, start, dur);
    }

    if (cl_ragdoll_impulse && parse_pair(HOST_CVAR_STR(cl_ragdoll_impulse), imp) && imp[0] >= 0.0) {
        if (imp[0] > 100.0)
            imp[0] = 100.0;
        if (imp[1] < -100.0)
            imp[1] = -100.0;
        if (imp[1] > 100.0)
            imp[1] = 100.0;
        if (cl_ragdoll_maximpulse) {
            double mv = (double)HOST_CVAR_FLOAT(cl_ragdoll_maximpulse);
            if (isfinite(mv) && mv >= 0.0)
                maximp = (mv > 50000.0) ? 50000.0 : mv;
        }
        rd_runtime_set_impulse_vector(runtime, imp[0], imp[1], maximp);
    }
    if (cl_ragdoll_rollingfriction) {
        double rv = (double)HOST_CVAR_FLOAT(cl_ragdoll_rollingfriction);
        if (isfinite(rv) && rv >= 0.0)
            roll = (rv > 1.0) ? 1.0 : rv;
    }
    rd_runtime_set_rolling_friction(runtime, roll);

    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        const char *str = impulse_profile_cvars[i] ? HOST_CVAR_STR(impulse_profile_cvars[i]) : impulse_profiles[i].default_value;
        if (!str || !_stricmp(str, "inherit")) {
            rd_runtime_set_clip_impulse(runtime, impulse_profiles[i].model,
                impulse_profiles[i].first, impulse_profiles[i].last, 0, 0.0, 0.0);
        } else {
            double pi[2] = {0.0, 0.0};
            if (parse_pair(str, pi) && pi[0] >= 0.0) {
                rd_runtime_set_clip_impulse(runtime, impulse_profiles[i].model,
                    impulse_profiles[i].first, impulse_profiles[i].last, 1, pi[0], pi[1]);
            }
        }
    }

    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        HOST_CVAR_CLRMOD(tune_vars[i].cvar);
    }
    HOST_CVAR_CLRMOD(cl_ragdoll_impulse);
    HOST_CVAR_CLRMOD(cl_ragdoll_maximpulse);
    HOST_CVAR_CLRMOD(cl_ragdoll_rollingfriction);
    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        HOST_CVAR_CLRMOD(impulse_profile_cvars[i]);
    }
    config_initialized = 1;
    config_runtime = runtime;
    if (mp_tracker_ready) {
        void *cd = find_tune_cvar("cl_ragdoll_client_dismember");
        rd_mp_tracker_set_client_dismember(&mp_tracker, (!cd || HOST_CVAR_FLOAT(cd) != 0.0f) ? 1 : 0);
    }
}

static void clear_inline_movers_only(void)
{
    uint32_t i;
    for (i = 0; i < inline_mover_count; ++i) {
        if (runtime && inline_movers[i].mover)
            rd_runtime_remove_mover(runtime, inline_movers[i].mover);
    }
    inline_mover_count = 0;
    free(inline_movers);
    inline_movers = NULL;
    inline_mover_capacity = 0;
}

static void clear_inline_movers(void)
{
    rd_inline_cache *it;
    clear_inline_movers_only();
    while (inline_cache) {
        it = inline_cache;
        inline_cache = it->next;
        free(it->shapes);
        free(it);
    }
}

static rd_inline_cache *inline_geometry(unsigned int model)
{
    rd_inline_cache *at;
    rd_brush_proxy_options options;
    rd_engine_world_stats stats;

    for (at = inline_cache; at; at = at->next) {
        if (at->model == model)
            return at;
    }
    at = (rd_inline_cache *)calloc(1, sizeof *at);
    if (!at)
        return NULL;
    at->model = model;
    options.max_planes = plane_budget;
    options.max_error = brush_error;
    if (!rd_engine_model_shapes(model, rd_thug_runtime_asset.metres_per_unit, clip_mode,
            &options, &at->shapes, &at->count, &stats)) {
        free(at->shapes);
        at->shapes = NULL;
        at->count = 0;
        at->failed = 1;
        if (debug_enabled())
            HOST_PRINTF("cl_ragdoll: skipping inline brush model *%u (proxy build failed)\n", model);
    }
    at->next = inline_cache;
    inline_cache = at;
    return at;
}

static int inline_pose(const float origin[3], const float angles[3], rd_skin_pose *pose)
{
    rd_model_transform transform;
    rd_skin_pose local = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0, 0.0}};
    unsigned int i;

    memset(&transform, 0, sizeof transform);
    for (i = 0; i < 3; ++i) {
        transform.origin[i] = (double)origin[i];
        transform.angles[i] = (double)angles[i];
    }
    /* Brush drawing flips both pitch and roll before RotateForEntity, while
     * the alias path flips only pitch. CM uses the same brush basis. */
    transform.angles[2] = -transform.angles[2];
    if (!rd_model_pose_world(&transform, &local, pose))
        return 0;
    for (i = 0; i < 3; ++i)
        pose->position[i] *= rd_thug_runtime_asset.metres_per_unit;
    return 1;
}

static int sync_inline_entity_cb(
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
    void *user)
{
    rd_inline_mover *entry = NULL;
    rd_inline_cache *geometry;
    rd_skin_pose first, last;
    uint32_t i;
    int use_cont;
    double a, b;

    (void)user;
    if (!runtime || runtime_failed || !inline_model || !cur_origin || !cur_angles)
        return 1;

    for (i = 0; i < inline_mover_count; ++i) {
        if (inline_movers[i].entnum == entnum) {
            entry = &inline_movers[i];
            break;
        }
    }
    if (entry && entry->seen == scene_serial)
        return 1;
    if (entry && entry->mover && entry->model != inline_model) {
        rd_runtime_remove_mover(runtime, entry->mover);
        entry->mover = NULL;
    }
    if (entry && entry->mover && entry->model == inline_model && entry->tick == server_frame) {
        entry->seen = scene_serial;
        return 1;
    }

    geometry = inline_geometry(inline_model);
    if (!geometry || geometry->failed || geometry->count == 0u) {
        if (entry)
            entry->seen = 0u;
        return 1;
    }

    if (!inline_pose(cur_origin, cur_angles, &last))
        return 1;

    if (entry && entry->mover) {
        double tick_sec = mp_tracker_ready ? rd_mp_tick_interval(&mp_tracker) : 0.1;
        int max_gap = (tick_sec > 0.005) ? (int)(0.22 / tick_sec) : 2;
        if (max_gap < 2)
            max_gap = 2;
        if (max_gap > 10)
            max_gap = 10;
        use_cont = (continuous && prev_origin && prev_angles &&
            server_frame > entry->tick && (server_frame - entry->tick) <= max_gap);
    } else
        use_cont = (continuous && prev_origin && prev_angles);

    if (use_cont) {
        if (!inline_pose(prev_origin, prev_angles, &first)) {
            first = last;
            use_cont = 0;
        }
    } else {
        first = last;
    }

    a = (start_time_sec >= 0.0 && start_time_sec <= DBL_MAX) ? start_time_sec : scene_time;
    b = (end_time_sec >= a && end_time_sec <= DBL_MAX) ? end_time_sec : a;

    if (!entry) {
        if (inline_mover_count >= inline_mover_capacity) {
            uint32_t cap = inline_mover_capacity ? (inline_mover_capacity * 2u) : 32u;
            rd_inline_mover *grown = (rd_inline_mover *)realloc(inline_movers, (size_t)cap * sizeof *grown);
            if (!grown)
                return 1;
            inline_movers = grown;
            inline_mover_capacity = cap;
        }
        entry = &inline_movers[inline_mover_count++];
        memset(entry, 0, sizeof *entry);
        entry->entnum = entnum;
    }

    if (entry->mover) {
        if (!rd_runtime_mover_motion(runtime, entry->mover, &first, &last, a, b, !use_cont)) {
            rd_runtime_remove_mover(runtime, entry->mover);
            entry->mover = rd_runtime_add_mover(runtime, geometry->shapes, geometry->count, &first, &last, a, b);
        }
    } else {
        entry->mover = rd_runtime_add_mover(runtime, geometry->shapes, geometry->count, &first, &last, a, b);
    }

    if (entry->mover) {
        entry->model = inline_model;
        entry->tick = server_frame;
        entry->seen = scene_serial;
    } else {
        entry->seen = 0u;
    }
    return 1;
}

static void sync_inline_models(void)
{
    uint32_t i;

    if (!runtime || runtime_failed || !g_host.client_enum_inline_entities)
        return;

    g_host.client_enum_inline_entities(sync_inline_entity_cb, NULL);

    for (i = 0; i < inline_mover_count; ) {
        if (!inline_movers[i].mover || inline_movers[i].seen != scene_serial) {
            if (inline_movers[i].mover)
                rd_runtime_remove_mover(runtime, inline_movers[i].mover);
            inline_movers[i] = inline_movers[--inline_mover_count];
        } else {
            ++i;
        }
    }
}

static void clear_corpses_only(int reset_tracker)
{
    memset(synth_corpses, 0, sizeof synth_corpses);
    memset(pending_gibs, 0, sizeof pending_gibs);
    pending_gib_count = 0;
    memset(gibbed_corpse_marks, 0, sizeof gibbed_corpse_marks);
    memset(slot_lighting, 0, sizeof slot_lighting);
    if (reset_tracker && mp_tracker_ready) {
        if (++epoch == 0u)
            epoch = 1u;
        rd_mp_tracker_reset(&mp_tracker, epoch);
    }
    clear_inline_movers_only();
    if (runtime)
        rd_runtime_clear_actors(runtime, scene_time);
    if (renderer && renderer->Clear)
        renderer->Clear();
}

static void joy_round_reset_cb(void *ctx)
{
    (void)ctx;
    if (!sp_game_active)
        clear_corpses_only(0);
}

static int has_live_mp_corpses(void)
{
    uint32_t i, actors = 0;
    for (i = 0; i < RD_SYNTH_CORPSE_CAP; ++i) {
        if (synth_corpses[i].active)
            return 1;
    }
    if (mp_tracker_ready) {
        for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
            if (mp_tracker.detached[i].active)
                return 1;
        }
        for (i = 0; i < mp_tracker.slot_capacity; ++i) {
            if (mp_tracker.slots[i].active && mp_tracker.slots[i].has_actor)
                return 1;
        }
    }
    if (runtime && !sp_game_active) {
        rd_runtime_stats(runtime, NULL, &actors, NULL);
        if (actors > 0u)
            return 1;
    }
    return 0;
}

static void reset_client_runtime(int reset_tracker, int clear_world)
{
    memset(synth_corpses, 0, sizeof synth_corpses);
    memset(pending_gibs, 0, sizeof pending_gibs);
    pending_gib_count = 0;
    memset(gibbed_corpse_marks, 0, sizeof gibbed_corpse_marks);
    memset(slot_lighting, 0, sizeof slot_lighting);
    if (reset_tracker && mp_tracker_ready) {
        if (++epoch == 0u)
            epoch = 1u;
        rd_mp_tracker_reset(&mp_tracker, epoch);
    }
    mp_was_wanted = 0;

    if (!clear_world && runtime && !runtime_failed && world_shapes) {
        void *sv_grav = g_host.cvar_get ? g_host.cvar_get("sv_gravity", "800", 0) : NULL;
        double grav_z = -(double)(sv_grav ? HOST_CVAR_FLOAT(sv_grav) : 800.0f) * rd_thug_runtime_asset.metres_per_unit;
        clear_inline_movers_only();
        rd_runtime_reset_session(runtime, 0.0, grav_z);
        config_initialized = 0;
        config_runtime = NULL;
        scene_serial = 0;
        scene_time = 0.0;
        next_debug_report = 0.0;
        runtime_failed = 0;
        if (renderer && renderer->Clear)
            renderer->Clear();
        return;
    }
    clear_inline_movers();
    if (runtime) {
        rd_runtime_destroy(runtime);
        runtime = NULL;
    }
    config_initialized = 0;
    config_runtime = NULL;
    scene_serial = 0;
    scene_time = 0.0;
    next_debug_report = 0.0;
    free(world_shapes);
    world_shapes = NULL;
    runtime_failed = 0;
    active = 0;
    active_map[0] = 0;
    active_bsp_checksum = 0u;
    if (renderer && renderer->Clear)
        renderer->Clear();
}

static void destroy_runtime(void)
{
    if (perf_count > 0u)
        perf_log_flush(NULL, 0);
    if (game)
        game->BindServices(NULL);
    sp_clear_all();
    reset_client_runtime(1, 1);
}

static int register_bank(rd_runtime *r, const rd_model_variant *bank, uint32_t n)
{
    uint32_t i;
    if (!r || !bank || !n)
        return 0;
    for (i = 0; i < n; ++i) {
        if (!rd_runtime_register_variant(r, bank[i].rig, bank[i].asset))
            return 0;
    }
    return 1;
}

static int bridge_water_query(void *ctx, const double point_m[3])
{
    float p[3];
    int contents;
    (void)ctx;
    if (!g_host.cm_point_contents)
        return 0;
    p[0] = (float)(point_m[0] / rd_thug_runtime_asset.metres_per_unit);
    p[1] = (float)(point_m[1] / rd_thug_runtime_asset.metres_per_unit);
    p[2] = (float)(point_m[2] / rd_thug_runtime_asset.metres_per_unit);
    contents = g_host.cm_point_contents(p, 0);
    return (contents & MASK_WATER) != 0;
}

static int ensure_runtime_ex(uint64_t known_checksum)
{
    rd_physics_config config;
    rd_brush_proxy_options proxy;
    rd_engine_world_stats stats;
    uint32_t count = 0;
    void *sv_grav;

    if (runtime_failed)
        return 0;
    if (runtime)
        return 1;
    if (!g_host.cm_num_inline_models || g_host.cm_num_inline_models() < 1)
        return 0;

    memset(&config, 0, sizeof config);
    sv_grav = g_host.cvar_get("sv_gravity", "800", 0);
    config.gravity[2] = -(double)(sv_grav ? HOST_CVAR_FLOAT(sv_grav) : 800.0f) * rd_thug_runtime_asset.metres_per_unit;
    config.friction = 0.7;
    config.contact_cfm = 1e-7;
    config.contact_erp = 0.2;
    config.substeps = 2;
    config.iterations = 28;

    clip_mode = clips_wanted();
    plane_budget = planes_wanted();
    brush_error = error_wanted();
    proxy.max_planes = plane_budget;
    proxy.max_error = brush_error;

    runtime = rd_runtime_create(&rd_thug_runtime_asset, &config, scene_time);
    if (!runtime ||
        !rd_runtime_register_asset(runtime, RD_RIG_RUNT, &rd_runt_runtime_asset) ||
        !rd_runtime_register_asset(runtime, RD_RIG_FEMALE, &rd_female_runtime_asset)) {
        destroy_runtime();
        runtime_failed = 1;
        return 0;
    }
    rd_runtime_set_water_query(runtime, bridge_water_query, NULL);

    {
        uint32_t n = 0;
        const rd_model_variant *b1 = rd_compiled_variant_bank(&n);
        if (!register_bank(runtime, b1, n)) {
            destroy_runtime();
            runtime_failed = 1;
            return 0;
        }
    }
    {
        uint32_t n = 0;
        const rd_model_variant *b2 = rd_stock_variant_bank(&n);
        if (!register_bank(runtime, b2, n)) {
            destroy_runtime();
            runtime_failed = 1;
            return 0;
        }
    }
    if (!rd_runtime_register_variant(runtime, RD_RIG_THUG, rd_bum_sit_candidate_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_FEMALE, rd_whore_candidate_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_FEMALE, rd_whore_bald_head_candidate_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_FEMALE, rd_whore_pony_head_candidate_asset())) {
        destroy_runtime();
        runtime_failed = 1;
        return 0;
    }
    {
        uint32_t n = 0, i;
        int thugfloor_active = 0;
        const rd_model_variant *bmp = rd_mp_player_variant_bank(&n);
        if (g_host.fs_load_file && g_host.fs_free_file) {
            void *rb = NULL, *rh = NULL, *rl = NULL;
            int lb = g_host.fs_load_file("players/male_thug/body.mdx", &rb);
            int lh = g_host.fs_load_file("players/male_thug/head.mdx", &rh);
            int ll = g_host.fs_load_file("players/male_thug/legs.mdx", &rl);
            if (lb >= 92 && lh >= 92 && ll >= 92 && rb && rh && rl) {
                int32_t hb[23], hh[23], hl[23];
                memcpy(hb, rb, sizeof hb);
                memcpy(hh, rh, sizeof hh);
                memcpy(hl, rl, sizeof hl);
                if (hb[0] == 0x58504449 && hb[1] == 4 && hb[6] == 262 && hb[9] == 386 &&
                    hh[0] == 0x58504449 && hh[1] == 4 && hh[6] == 649 && hh[9] == 386 &&
                    hl[0] == 0x58504449 && hl[1] == 4 && hl[6] == 181 && hl[9] == 386) {
                    thugfloor_active = 1;
                }
            }
            if (rb) g_host.fs_free_file(rb);
            if (rh) g_host.fs_free_file(rh);
            if (rl) g_host.fs_free_file(rl);
        }
        if (thugfloor_active) {
            if (!rd_runtime_register_variant(runtime, RD_RIG_RUNT, rd_xmas_thugfloor_runtime_asset())) {
                destroy_runtime();
                runtime_failed = 1;
                return 0;
            }
            if (debug_enabled())
                HOST_PRINTF("cl_ragdoll: registered thugfloorxmas Santa male_thug override (RD_RIG_RUNT)\n");
        }
        for (i = 0; i < n; ++i) {
            const rd_runtime_asset *va = bmp[i].asset;
            if (thugfloor_active && va && va->parts[0].name &&
                !strncmp(va->parts[0].name, "players/male_thug/", 18))
                continue;
            if (!rd_runtime_register_variant(runtime, bmp[i].rig, va)) {
                destroy_runtime();
                runtime_failed = 1;
                return 0;
            }
        }
        if (g_host.fs_load_file && g_host.fs_free_file) {
            for (i = 0; i < n; ++i) {
                const rd_runtime_asset *va = bmp[i].asset;
                const float (*rest_verts)[3] = rd_mp_player_rest_vertices(va);
                void *raw[3] = {NULL, NULL, NULL};
                uint32_t bytes[3] = {0u, 0u, 0u};
                int ok = 1;
                unsigned int pi;
                if (!va || !rest_verts)
                    continue;
                if (thugfloor_active && va->parts[0].name &&
                    !strncmp(va->parts[0].name, "players/male_thug/", 18))
                    continue;
                for (pi = 0; pi < 3u; ++pi) {
                    uint32_t slot = va->parts[pi].slot;
                    int flen;
                    if (slot >= 3u || !va->parts[pi].name) {
                        ok = 0;
                        break;
                    }
                    flen = g_host.fs_load_file(va->parts[pi].name, &raw[slot]);
                    if (flen <= 0 || !raw[slot]) {
                        ok = 0;
                        break;
                    }
                    bytes[slot] = (uint32_t)flen;
                }
                if (ok) {
                    const void *craw[3] = {raw[0], raw[1], raw[2]};
                    int adapted = rd_runtime_adapt_variant_mdx(runtime, bmp[i].rig, va, rest_verts, craw, bytes);
                    if (debug_enabled() && adapted > 1)
                        HOST_PRINTF("cl_ragdoll: adapted custom/HD player model %s\n", va->parts[0].name);
                }
                for (pi = 0; pi < 3u; ++pi) {
                    if (raw[pi])
                        g_host.fs_free_file(raw[pi]);
                }
            }
        }
    }
    if (!rd_runtime_register_asset(runtime, RD_RIG_FROSTY, rd_xmas_frosty_runtime_asset()) ||
        !rd_runtime_register_asset(runtime, RD_RIG_HOMER, rd_xmas_homer_runtime_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_FEMALE, rd_xmas_female_elf_runtime_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_THUG, rd_xmas_male_snowman_runtime_asset()) ||
        !rd_runtime_register_variant(runtime, RD_RIG_RUNT, rd_xmas_male_santa_runtime_asset())) {
        destroy_runtime();
        runtime_failed = 1;
        return 0;
    }
    {
        const rd_runtime_asset *vip_asset = rd_vip_stock_runtime_asset();
        uint32_t vip_rig = RD_RIG_VIP_STOCK;
        if (g_host.fs_load_file && g_host.fs_free_file) {
            void *raw = NULL;
            int flen = g_host.fs_load_file("players/male_vip/body.mdx", &raw);
            if (flen >= 92 && raw) {
                int32_t h[23];
                memcpy(h, raw, sizeof h);
                if (h[0] == 0x58504449 && h[1] == 4 && h[6] > 0 && h[4] == 40 + 7 * h[6]) {
                    vip_rig = RD_RIG_VIP_GMAN;
                    vip_asset = rd_vip_gman_runtime_asset();
                }
            }
            if (raw)
                g_host.fs_free_file(raw);
        }
        if (!rd_runtime_register_asset(runtime, vip_rig, vip_asset)) {
            destroy_runtime();
            runtime_failed = 1;
            return 0;
        }
        /* Adapt loose custom/recompiled players/male_vip/{head,legs,body}.mdx when vertex counts match. */
        if (g_host.fs_load_file && g_host.fs_free_file) {
            void *vraw[3] = {NULL, NULL, NULL};
            uint32_t vbytes[3] = {0u, 0u, 0u};
            int vok = 1;
            unsigned int pi;
            for (pi = 0; pi < 3u; ++pi) {
                uint32_t slot = vip_asset->parts[pi].slot;
                int flen;
                if (slot >= 3u || !vip_asset->parts[pi].name) {
                    vok = 0;
                    break;
                }
                flen = g_host.fs_load_file(vip_asset->parts[pi].name, &vraw[slot]);
                if (flen <= 0 || !vraw[slot]) {
                    vok = 0;
                    break;
                }
                vbytes[slot] = (uint32_t)flen;
            }
            if (vok) {
                const void *craw[3] = {vraw[0], vraw[1], vraw[2]};
                int adapted = rd_runtime_adapt_variant_mdx(runtime, vip_rig, vip_asset, NULL, craw, vbytes);
                if (debug_enabled() && adapted > 1)
                    HOST_PRINTF("cl_ragdoll: adapted custom Crash VIP model (%s)\n", vip_asset->parts[0].name);
            }
            for (pi = 0; pi < 3u; ++pi) {
                if (vraw[pi])
                    g_host.fs_free_file(vraw[pi]);
            }
        }
        if (debug_enabled())
            HOST_PRINTF("cl_ragdoll: registered Crash VIP rig (%s)\n",
                vip_rig == RD_RIG_VIP_GMAN ? "Hypov8/G-Man HD" : "stock");
    }

    if (!rd_engine_world_build_proxy(runtime, rd_thug_runtime_asset.metres_per_unit, clip_mode, &proxy,
            &world_shapes, &count, &stats) ||
        !rd_runtime_prepare_world(runtime)) {
        destroy_runtime();
        runtime_failed = 1;
        HOST_PRINTF("cl_ragdoll: collision world unavailable; using original rendering\n");
        return 0;
    }

    configure_runtime();
    /* Pre-warm all inline brush model proxies (doors/movers/platforms) behind the
     * map loading screen so gameplay frames never stall lazily when movers enter PVS. */
    {
        int n_inlines = g_host.cm_num_inline_models ? g_host.cm_num_inline_models() : 0;
        int m;
        for (m = 1; m < n_inlines; ++m)
            inline_geometry((unsigned int)m);
    }
    active = 1;
    active_bsp_checksum = known_checksum ? known_checksum : compute_bsp_checksum();
    if (debug_enabled())
        HOST_PRINTF("cl_ragdoll: initialized runtime (%u brushes)\n", count);
    return 1;
}

static int ensure_runtime(void)
{
    return ensure_runtime_ex(0u);
}

static int ensure_bindings(int needed)
{
    rd_scene_binding *grown;
    uint32_t cap = binding_capacity ? binding_capacity : 512u;
    if (needed <= (int)binding_capacity)
        return 1;
    while ((int)cap < needed)
        cap *= 2u;
    grown = (rd_scene_binding *)realloc(bindings, (size_t)cap * sizeof *grown);
    if (!grown)
        return 0;
    memset(grown + binding_capacity, 0, (size_t)(cap - binding_capacity) * sizeof *grown);
    bindings = grown;
    binding_capacity = cap;
    return 1;
}

static int joy_mesh_cb(const rd_scene_binding *binding, const void *entity, const char *name,
    const void *mdx, uint32_t mdx_bytes, uint32_t vertices, float (*points)[4], float (*normals)[3])
{
    rd_death_event event;
    rd_runtime_sample sample;
    const char *names[3] = {NULL, NULL, NULL};
    int slot_idx = -1, sp_hit = 0, weapon_id = RD_MP_WEAPON_NONE, i;
    (void)normals;

    if (!runtime || runtime_failed || !binding || !entity || !name || !mdx || !points)
        return 0;

    if (sp_death_for_key(&binding->key, &event)) {
        if (!sp_death_model_names(&event, names))
            return 0;
        sp_hit = 1;
    } else {
        rd_synth_corpse *sc = NULL;
        uint32_t sk;
        for (sk = 0u; sk < RD_SYNTH_CORPSE_CAP; ++sk) {
            if (synth_corpses[sk].active && rd_key_equal(&synth_corpses[sk].key, &binding->key)) {
                sc = &synth_corpses[sk];
                break;
            }
        }
        if (sc) {
            if (!rd_runtime_body_mask(runtime, &sc->key) && binding->motion.tick > 0u) {
                sc->birth_tick = binding->motion.tick;
                if (sc->last_scheduled_tick < sc->birth_tick)
                    sc->last_scheduled_tick = sc->birth_tick;
            }
            memset(&event, 0, sizeof event);
            event.version = RD_BRIDGE_VERSION;
            event.bytes = sizeof event;
            event.kind = RD_EVENT_DEATH;
            event.key = sc->key;
            event.rig = sc->rig;
            event.clip = sc->clip;
            event.server_tick = sc->birth_tick;
            event.sequence = 1u;
            event.scale = sc->scale;
            event.impact_valid = (uint32_t)sc->impact_valid;
            memcpy(event.impact_point, sc->impact_point, sizeof event.impact_point);
            memcpy(event.impact_direction, sc->impact_direction, sizeof event.impact_direction);
            event.impact_kick = sc->impact_kick;
            event.impact_delta_valid = (uint32_t)sc->impact_valid;
            memcpy(event.impact_delta, sc->impact_delta, sizeof event.impact_delta);
            event.impact_kickscale_valid = 1u;
            event.impact_kickscale = sc->impact_kickscale;
            event.impact_verticalscale_valid = 1u;
            event.impact_verticalscale = sc->impact_verticalscale;
            event.impact_radial = 1u;
            for (i = 0; i < 3; ++i) {
                event.origin[i] = sc->origin[i];
                event.angles[i] = sc->angles[i];
                event.velocity[i] = sc->velocity[i];
                event.invisible_objects[i] = sc->invisible_objects[i];
                names[i] = sc->model_names[i];
            }
            rd_mp_get_ext_invisible(&mp_tracker, &sc->key, event.invisible_objects);
        } else {
            if (binding->key.slot > 0u) {
                uint32_t k;
                for (k = 0; k < mp_tracker.slot_capacity; ++k) {
                    if (mp_tracker.slots[k].active && mp_tracker.slots[k].has_actor &&
                        rd_key_equal(&mp_tracker.slots[k].key, &binding->key)) {
                        slot_idx = (int)k;
                        break;
                    }
                }
            }
            if (slot_idx < 0)
                return 0;

            {
                const rd_mp_slot_state *s = &mp_tracker.slots[slot_idx];
                memset(&event, 0, sizeof event);
                event.version = RD_BRIDGE_VERSION;
                event.bytes = sizeof event;
                event.kind = RD_EVENT_DEATH;
                event.key = s->key;
                event.rig = s->rig;
                event.clip = s->clip;
                event.server_tick = s->impact_valid ? s->impact_death_tick : ((s->anim_tick > 0u) ? s->anim_tick : 1u);
                event.sequence = s->death_sequence ? s->death_sequence : 1u;
                event.scale = s->scale;
                event.impact_valid = s->impact_valid;
                memcpy(event.impact_point, s->impact_point, sizeof event.impact_point);
                memcpy(event.impact_direction, s->impact_direction, sizeof event.impact_direction);
                event.impact_kick = s->impact_kick;
                event.impact_delta_valid = (uint32_t)s->impact_delta_valid;
                memcpy(event.impact_delta, s->impact_delta, sizeof event.impact_delta);
                event.impact_kickscale_valid = (uint32_t)s->impact_kickscale_valid;
                event.impact_kickscale = s->impact_kickscale;
                event.impact_verticalscale_valid = (uint32_t)s->impact_verticalscale_valid;
                event.impact_verticalscale = s->impact_verticalscale;
                event.impact_radial = s->impact_radial;
                weapon_id = s->impact_weapon;
                for (i = 0; i < 3; ++i) {
                    event.invisible_objects[i] = s->invisible_objects[i];
                    event.origin[i] = s->motion_origin[i];
                    event.angles[i] = s->motion_angles[i];
                    event.velocity[i] = s->launch_velocity[i];
                    names[i] = s->model_names[i];
                }
            }
        }
    }

    {
        float e_origin[3] = {0.0f, 0.0f, 0.0f};
        float e_oldorigin[3] = {0.0f, 0.0f, 0.0f};
        float e_angles[3] = {0.0f, 0.0f, 0.0f};
        int e_frame = 0, e_oldframe = 0;
        float e_backlerp = 0.0f, e_scale = 0.0f;
        g_host.extract_entity_pose(entity, e_origin, e_oldorigin, e_angles, &e_frame, &e_oldframe, &e_backlerp, &e_scale);
        memset(&sample, 0, sizeof sample);
        sample.frame = e_frame;
        sample.old_frame = e_oldframe;
        sample.fraction = 1.0 - (double)e_backlerp;
        sample.transform.scale = e_scale;
        for (i = 0; i < 3; ++i) {
            sample.transform.origin[i] = e_origin[i];
            sample.transform.angles[i] = e_angles[i];
            sample.pose_origin_offset[i] = ((double)e_oldorigin[i] - (double)e_origin[i]) * (double)e_backlerp * (1.0 + (double)e_scale);
            sample.invisible_objects[i] = event.invisible_objects[i];
        }
    }

    if (!rd_runtime_body_mask(runtime, &binding->key)) {
        const rd_runtime_asset *pre_asset = rd_runtime_find_model_tuple(runtime, &binding->key, event.rig, names);
        const rd_runtime_clip *pre_clip = pre_asset ? rd_runtime_asset_clip(pre_asset, event.clip) : NULL;
        if (pre_clip && sample.old_frame != sample.frame &&
            (sample.old_frame < (int)pre_clip->first_frame ||
             sample.old_frame > (int)pre_clip->last_frame ||
             !rd_runtime_clip_pose(pre_asset, pre_clip, sample.old_frame))) {
            /* Snap living-to-death transition frame so initial capture succeeds on the exact death tick. */
            sample.old_frame = sample.frame;
        }
    }

    {
        uint32_t before = 0, after = 0;
        int diagnostic = debug_enabled();
        if (diagnostic)
            rd_runtime_stats(runtime, NULL, &before, NULL);

        if (!rd_runtime_mesh_for_models(runtime, binding, &event, &sample, names, name,
                mdx, mdx_bytes, vertices, points, normals)) {
            if (!sp_hit) {
                rd_runtime_release_horizontal(runtime, &event.key);
                if (event.impact_radial ||
                    event.velocity[2] > 140.0f ||
                    (event.impact_valid && event.impact_delta_valid && event.impact_delta[2] > 140.0f)) {
                    rd_runtime_release_vertical(runtime, &event.key);
                }
            } else {
                const rd_runtime_asset *asset = rd_runtime_find_model_tuple(runtime, &binding->key, event.rig, names);
                const rd_runtime_clip *clip = asset ? rd_runtime_asset_clip(asset, event.clip) : NULL;
                const double *distances = clip ? clip->authored_distances : NULL;
                unsigned int frames = clip ? clip->track.frames : 0;
                if (!distances) {
                    uint32_t k;
                    for (k = 0; k < rd_canonical_authored_clip_count; ++k) {
                        if (rd_canonical_authored_clips[k].rig == event.rig &&
                            rd_canonical_authored_clips[k].clip == event.clip) {
                            distances = rd_canonical_authored_clips[k].distances;
                            frames = rd_canonical_authored_clips[k].frames;
                            break;
                        }
                    }
                }
                if (distances && asset) {
                    void *sub_cvar = find_tune_cvar(event.impact_radial ? "cl_ragdoll_blast_impactscale" : "cl_ragdoll_bullet_impactscale");
                    double sub_v = sub_cvar ? (double)HOST_CVAR_FLOAT(sub_cvar) : 1.0;
                    double sub_scale = (isfinite(sub_v) && sub_v >= 0.0) ? sub_v : 1.0;
                    double vel2[2], gain = tuning_value(15) * sub_scale;
                    double kickscale = event.impact_kickscale_valid ? (double)event.impact_kickscale : 1.0;
                    int extra = event.impact_valid && event.impact_delta_valid && event.impact_kick > 0.0f &&
                        binding->motion.tick >= event.server_tick && binding->motion.tick - event.server_tick <= 1u;
                    unsigned int axis;
                    for (axis = 0; axis < 2; ++axis)
                        vel2[axis] = ((double)event.velocity[axis] + (extra ? (gain * kickscale - 1.0) * (double)event.impact_delta[axis] : 0.0)) * asset->metres_per_unit;
                    rd_runtime_actor_authored_motion(runtime, &event.key, distances, frames, 1.0 + (double)event.scale, vel2);
                }
            }
            if (diagnostic) {
                rd_runtime_stats(runtime, NULL, &after, NULL);
                if (after > before) {
                    rd_runtime_impulse_stats imp;
                    memset(&imp, 0, sizeof imp);
                    rd_runtime_impulses(runtime, &imp);
                    HOST_PRINTF("cl_ragdoll: activated slot=%u sp=%d clip=%u impact=%d weapon=%d kick=%.2f scale=%.2f/%.2f delta=(%.1f,%.1f,%.1f) lethal=%u applied=%u\n",
                        event.key.slot, sp_hit, event.clip, (int)event.impact_valid, weapon_id,
                        event.impact_kick, event.impact_kickscale, event.impact_verticalscale,
                        event.impact_delta[0], event.impact_delta[1], event.impact_delta[2],
                        imp.lethal, imp.applied);
                }
            }
            return 0;
        }
        rd_runtime_publish_birth(runtime, &binding->key);
        return 1;
    }
}

static int joy_bounds_cb(const rd_scene_binding *binding, const void *entity, float bounds[8][3])
{
    (void)entity;
    if (!runtime || runtime_failed || !binding || !bounds)
        return 0;
    return rd_runtime_bounds(runtime, &binding->key, binding->part, bounds);
}

static int clear_light_probe(const rd_entity_key *key, float out[3])
{
    static float mins[3] = {-1.0f, -1.0f, -1.0f};
    static float maxs[3] = {1.0f, 1.0f, 1.0f};
    static float point[3] = {0.0f, 0.0f, 0.0f};
    rd_corpse_geometry geometry;
    float torso[3];
    unsigned int i;
    float endpos[3];
    float frac = 1.0f;
    int startsolid;

    if (!(g_host.cm_point_contents(out, 0) & CONTENTS_SOLID))
        return 1;
    if (!rd_runtime_corpse_geometry(runtime, key, &geometry) || !geometry.count)
        return 0;
    /* Capsule zero is the torso. Approach the blocked sample from the body
     * side of the surface with enough clearance for the baked downward ray. */
    for (i = 0; i < 3; ++i)
        torso[i] = (geometry.capsules[0].first[i] + geometry.capsules[0].last[i]) * 0.5f;
    if (g_host.cm_point_contents(torso, 0) & CONTENTS_SOLID) {
        const float height = torso[2];
        for (i = 4; i <= 32; i *= 2) {
            torso[2] = height + (float)i;
            if (!(g_host.cm_point_contents(torso, 0) & CONTENTS_SOLID))
                break;
        }
        if (i > 32)
            return 0;
    }
    memcpy(endpos, out, sizeof endpos);
    startsolid = g_host.cm_box_trace(torso, out, mins, maxs, 0, CONTENTS_SOLID, &frac, endpos);
    if (startsolid)
        startsolid = g_host.cm_box_trace(torso, out, point, point, 0, CONTENTS_SOLID, &frac, endpos);
    if (startsolid || (g_host.cm_point_contents(endpos, 0) & CONTENTS_SOLID))
        memcpy(out, torso, sizeof torso);
    else {
        if (frac < 0.999f) {
            float dx = torso[0] - endpos[0];
            float dy = torso[1] - endpos[1];
            float dz = torso[2] - endpos[2];
            float len = sqrtf(dx * dx + dy * dy + dz * dz);
            if (len > 2.5f) {
                float pull = 2.0f / len;
                endpos[0] += dx * pull;
                endpos[1] += dy * pull;
                endpos[2] += dz * pull;
            } else {
                memcpy(endpos, torso, sizeof torso);
            }
        }
        memcpy(out, endpos, sizeof torso);
    }
    return 1;
}

static int joy_light_origin_cb(const rd_scene_binding *binding, const void *entity, float origin[3])
{
    int result;
    (void)entity;
    if (!runtime || runtime_failed || !binding || !origin)
        return RD_LIGHT_ORIGIN_NONE;
    result = rd_runtime_lighting_origin(runtime, &binding->key, origin);
    if ((result == RD_LIGHT_ORIGIN_MOVED || result == RD_LIGHT_ORIGIN_STOCK) &&
        !clear_light_probe(&binding->key, origin))
        result = RD_LIGHT_ORIGIN_NONE;
    return result;
}

static int joy_capture_pending_cb(const rd_scene_binding *binding, const void *entity, const char *name)
{
    if (!runtime || runtime_failed || !binding || !entity || !name)
        return 0;
    if (rd_runtime_body_mask(runtime, &binding->key) || rd_runtime_actor_fault(runtime, &binding->key))
        return 0;
    return 1;
}

static const rd_render_lighting_services render_services = {
    {
        RD_BRIDGE_VERSION,
        sizeof(rd_render_lighting_services),
        joy_mesh_cb,
        joy_bounds_cb,
        NULL,
        joy_capture_pending_cb
    },
    joy_light_origin_cb
};

static void cmd_ragdoll_status(void)
{
    uint32_t sim = 0, frz = 0, actors = 0;
    int failed = 0;
    rd_runtime_impulse_stats imp;
    memset(&imp, 0, sizeof imp);
    rd_runtime_population(runtime, &sim, &frz);
    rd_runtime_stats(runtime, NULL, &actors, &failed);
    rd_runtime_impulses(runtime, &imp);
    HOST_PRINTF("cl_ragdoll=%s active=%d actors=%u (simulating=%u frozen=%u) impulses(lethal=%u applied=%u queued=%u missed=%u last=%.2f) failed=%d\n",
        (cl_ragdoll && HOST_CVAR_FLOAT(cl_ragdoll)) ? "1" : "0", active, actors, sim, frz,
        imp.lethal, imp.applied, imp.queued, imp.missed, imp.last_impulse, failed);
}

static void cmd_ragdoll_tuning(void)
{
    unsigned int i;
    HOST_PRINTF("Ragdoll tuning: animstrength 1=full, 2=twice full; gravity profile is sampled per death.\n");
    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        rd_tune_cvar *v = &tune_vars[i];
        const char *vs = (v->cvar && HOST_CVAR_STR(v->cvar)[0]) ? HOST_CVAR_STR(v->cvar) : v->value;
        if (i == 1)
            continue;
        if (!strncmp(v->name, "cl_ragdoll_kick_", 16)) {
            HOST_PRINTF("%s = %s (default %s; horizontal and signed vertical multipliers; scalar sets both)\n",
                v->name, vs, v->value);
            continue;
        }
        if (v->high == 1.0) {
            HOST_PRINTF("%s = %s (default %s; %s)\n",
                v->name, vs, v->value,
                !strcmp(v->name, "cl_ragdoll_nogib") ? "0=normal gibbing, 1=keep bodies from full-gibbing" :
                !strcmp(v->name, "cl_ragdoll_client_dismember") ? "0=server dismemberment only, 1=client bullet/blast dismemberment fallback" :
                !strcmp(v->name, "cl_ragdoll_blast_z_to_xy") ? "0..1 fraction of upward explosion impulse redirected laterally" :
                !strcmp(v->name, "cl_ragdoll_animfade") ? "0=full clip then release, 1=per-animation timing" :
                "0=joint-only drive, 1=full moving animation");
            continue;
        }
        HOST_PRINTF("%s = %s (default %s; %s, no upper limit)\n",
            v->name, vs, v->value,
            v->low < 0.0 ? "signed" : (v->low > 0.0 ? "positive" : "nonnegative"));
    }
    HOST_PRINTF("cl_ragdoll_impulse = %s (default 0 0; shot-direction and signed vertical components)\n",
        (cl_ragdoll_impulse && HOST_CVAR_STR(cl_ragdoll_impulse)[0]) ? HOST_CVAR_STR(cl_ragdoll_impulse) : "0 0");
    HOST_PRINTF("cl_ragdoll_maximpulse = %s (default 10000; nonnegative, no upper limit)\n",
        (cl_ragdoll_maximpulse && HOST_CVAR_STR(cl_ragdoll_maximpulse)[0]) ? HOST_CVAR_STR(cl_ragdoll_maximpulse) : "10000");
    HOST_PRINTF("cl_ragdoll_rollingfriction = %s (default 0.002; nonnegative, no upper limit)\n",
        (cl_ragdoll_rollingfriction && HOST_CVAR_STR(cl_ragdoll_rollingfriction)[0]) ? HOST_CVAR_STR(cl_ragdoll_rollingfriction) : "0.002");
    HOST_PRINTF("Impactscale multiplies cl_ragdoll_impulse and cl_ragdoll_maximpulse together.\n");
    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        void *v = impulse_profile_cvars[i] ? impulse_profile_cvars[i]
            : g_host.cvar_get(impulse_profiles[i].name, impulse_profiles[i].default_value, 0);
        const char *vs = (v && HOST_CVAR_STR(v)[0]) ? HOST_CVAR_STR(v) : impulse_profiles[i].default_value;
        HOST_PRINTF("%s = %s (default %s; inherit global impulse, or away and signed vertical components)\n",
            impulse_profiles[i].name, vs, impulse_profiles[i].default_value);
    }
}

static const char *const preset_extra_names[7][2] = {
    {"cl_ragdoll_impulse", "0 0"},
    {"cl_ragdoll_maximpulse", "10000"},
    {"cl_ragdoll_rollingfriction", "0.002"},
    {"cl_ragdoll_clipbrushes", "0"},
    {"cl_ragdoll_brushplanes", "32"},
    {"cl_ragdoll_brusherror", "1"},
    {"cl_ragdoll", "1"}
};

#define RD_PRESET_EXTRA_BASE (sizeof tune_vars / sizeof tune_vars[0])
#define RD_PRESET_VALUES (RD_PRESET_EXTRA_BASE + 7u + RD_FADE_PROFILES)

static const char *preset_item_name(unsigned int i)
{
    if (i < RD_PRESET_EXTRA_BASE)
        return tune_vars[i].name;
    i -= (unsigned int)RD_PRESET_EXTRA_BASE;
    if (i < 7u)
        return preset_extra_names[i][0];
    return impulse_profiles[i - 7u].name;
}

static const char *preset_item_default(unsigned int i)
{
    if (i < RD_PRESET_EXTRA_BASE)
        return tune_vars[i].value;
    i -= (unsigned int)RD_PRESET_EXTRA_BASE;
    if (i < 7u)
        return preset_extra_names[i][1];
    return impulse_profiles[i - 7u].default_value;
}

static int preset_path(char path[512])
{
    const char *name = (g_host.cmd_argc() <= 1) ? "quick" : g_host.cmd_argv(1);
    unsigned int i;
    int len;
    if (g_host.cmd_argc() > 2 || !name || !name[0] || strlen(name) > 32) {
        HOST_PRINTF("Use an optional preset name of 1-32 letters, digits, underscores, or hyphens.\n");
        return 0;
    }
    for (i = 0; name[i]; ++i) {
        char c = name[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
              (c >= '0' && c <= '9') || c == '_' || c == '-')) {
            HOST_PRINTF("Use an optional preset name of 1-32 letters, digits, underscores, or hyphens.\n");
            return 0;
        }
    }
    len = snprintf(path, 512, "%s/ragdoll_tuning_%s.rgt", g_host.fs_gamedir(), name);
    if (len < 0 || len >= 512) {
        HOST_PRINTF("Use an optional preset name of 1-32 letters, digits, underscores, or hyphens.\n");
        return 0;
    }
    return 1;
}

static void cmd_ragdoll_save_tuning(void)
{
    char path[512], temp[544], values[RD_PRESET_VALUES][128];
    FILE *file;
    unsigned int i, j;
    int ok = 1;
    if (!preset_path(path))
        return;
    for (i = 0; i < RD_PRESET_VALUES; ++i) {
        const char *iname = preset_item_name(i);
        void *v = g_host.cvar_get(iname, preset_item_default(i),
            !strcmp(iname, "cl_ragdoll") ? CVAR_ARCHIVE : 0);
        const char *s = v ? HOST_CVAR_STR(v) : NULL;
        if (!v || !s || strlen(s) >= sizeof values[i]) {
            HOST_PRINTF("Preset not saved: setting text is too long or unavailable.\n");
            return;
        }
        memcpy(values[i], s, strlen(s) + 1);
    }
    snprintf(temp, sizeof temp, "%s.tmp-%lu", path, rd_current_pid());
    file = fopen(temp, "wb");
    if (!file) {
        HOST_PRINTF("Cannot write ragdoll preset %s\n", path);
        return;
    }
    fprintf(file, "Kingpin ragdoll tuning 3 %u\n", (unsigned int)RD_PRESET_VALUES);
    for (i = 0; i < RD_PRESET_VALUES; ++i) {
        fprintf(file, "%s\t", preset_item_name(i));
        for (j = 0; values[i][j]; ++j)
            fprintf(file, "%02x", (unsigned int)(unsigned char)values[i][j]);
        fputc('\n', file);
    }
    if (ferror(file))
        ok = 0;
    if (fclose(file) != 0)
        ok = 0;
    if (!ok || !rd_replace_file(temp, path)) {
        remove(temp);
        HOST_PRINTF("Preset not saved; previous file retained: %s\n", path);
        return;
    }
    HOST_PRINTF("Saved ragdoll tuning: %s\n", path);
}

static int hex_nibble(char c);
static int rgt_decode_value(const char *hex, char *out, int out_size);

static void cmd_ragdoll_restore_tuning(void)
{
    char path[512], line[2200], values[RD_PRESET_VALUES][128], extra;
    unsigned char seen[RD_PRESET_VALUES];
    FILE *file;
    unsigned int i, count = 0;
    int ok = 1;
    if (!preset_path(path))
        return;
    file = fopen(path, "rb");
    if (!file) {
        HOST_PRINTF("No readable ragdoll preset: %s\n", path);
        return;
    }
    memset(seen, 0, sizeof seen);
    for (i = 0; i < RD_PRESET_VALUES; ++i)
        snprintf(values[i], sizeof values[i], "%s", preset_item_default(i));

    if (!fgets(line, sizeof line, file))
        ok = 0;
    else if (!strcmp(line, "Kingpin ragdoll tuning 1\n") || !strcmp(line, "Kingpin ragdoll tuning 1\r\n"))
        count = 28u;
    else if (!strcmp(line, "Kingpin ragdoll tuning 2\n") || !strcmp(line, "Kingpin ragdoll tuning 2\r\n"))
        count = 146u;
    else if (sscanf(line, "Kingpin ragdoll tuning 3 %u %c", &count, &extra) != 1)
        ok = 0;

    if (!count || count > RD_PRESET_VALUES)
        ok = 0;
    for (i = 0; ok && i < count; ++i) {
        char *tab;
        size_t len;
        unsigned int index;
        if (!fgets(line, sizeof line, file)) {
            ok = 0;
            break;
        }
        len = strlen(line);
        while (len > 0 && (line[len - 1] == '\n' || line[len - 1] == '\r'))
            line[--len] = 0;
        tab = strchr(line, '\t');
        if (!tab) {
            ok = 0;
            break;
        }
        *tab++ = 0;
        for (index = 0; index < RD_PRESET_VALUES; ++index) {
            if (!strcmp(line, preset_item_name(index)))
                break;
        }
        if (index == RD_PRESET_VALUES || seen[index] || !rgt_decode_value(tab, values[index], (int)sizeof values[index])) {
            ok = 0;
            break;
        }
        seen[index] = 1;
    }
    if (ok && fgetc(file) != EOF)
        ok = 0;
    if (ferror(file))
        ok = 0;
    if (fclose(file) != 0)
        ok = 0;
    if (!ok) {
        HOST_PRINTF("Invalid ragdoll preset; settings unchanged: %s\n", path);
        return;
    }
    for (i = 0; i < RD_PRESET_VALUES; ++i)
        g_host.cvar_set(preset_item_name(i), values[i]);
    config_runtime = NULL;
    if (runtime)
        configure_runtime();
    HOST_PRINTF("Restored ragdoll tuning: %s\n", path);
}

static void reset_tuning_cvars_to_defaults(void)
{
    unsigned int i;
    g_host.cvar_set("cl_ragdoll_clipbrushes", "0");
    g_host.cvar_set("cl_ragdoll_brushplanes", "32");
    g_host.cvar_set("cl_ragdoll_brusherror", "1");
    g_host.cvar_set("cl_ragdoll_impulse", "0 0");
    g_host.cvar_set("cl_ragdoll_maximpulse", "10000");
    g_host.cvar_set("cl_ragdoll_rollingfriction", "0.002");
    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i)
        g_host.cvar_set(tune_vars[i].name, tune_vars[i].value);
    for (i = 0; i < RD_FADE_PROFILES; ++i)
        g_host.cvar_set(impulse_profiles[i].name, impulse_profiles[i].default_value);
    g_host.cvar_set("cl_ragdoll_mp_profile_ver", "1");
    if (cl_ragdoll_mp_profile_ver)
        HOST_CVAR_CLRMOD(cl_ragdoll_mp_profile_ver);
}

static void cmd_ragdoll_reset(void)
{
    reset_tuning_cvars_to_defaults();
    config_runtime = NULL;
    if (runtime)
        configure_runtime();
    HOST_PRINTF("cl_ragdoll: tuning reset to defaults\n");
}

static int joy_retire_corpse_cb(void *ctx, const rd_entity_key *key, uint32_t orig_slot,
    uint32_t rig, uint32_t clip, int frame, int skinnum,
    const float origin[3], const float angles[3], float scale,
    const uint32_t invisible_objects[3], const char *const model_names[3]);

void rd_joy_init(void)
{
    unsigned int i;

    /* Only the master on/off switch persists in kpx_config.cfg; all tuning cvars
     * stay session-only and revert to approved built-in defaults on every startup
     * so stale config values or ad-hoc console tweaks never persist across launches. */
    cl_ragdoll = g_host.cvar_get("cl_ragdoll", "1", CVAR_ARCHIVE);
    cl_ragdoll_debug = g_host.cvar_get("cl_ragdoll_debug", "0", 0);
    cl_ragdoll_perf_log = g_host.cvar_get("cl_ragdoll_perf_log", "0", 0);
    cl_ragdoll_clipbrushes = g_host.cvar_get("cl_ragdoll_clipbrushes", "0", 0);
    cl_ragdoll_brushplanes = g_host.cvar_get("cl_ragdoll_brushplanes", "32", 0);
    cl_ragdoll_brusherror = g_host.cvar_get("cl_ragdoll_brusherror", "1", 0);
    cl_ragdoll_impulse = g_host.cvar_get("cl_ragdoll_impulse", "0 0", 0);
    cl_ragdoll_maximpulse = g_host.cvar_get("cl_ragdoll_maximpulse", "10000", 0);
    cl_ragdoll_rollingfriction = g_host.cvar_get("cl_ragdoll_rollingfriction", "0.002", 0);
    cl_ragdoll_mp_profile_ver = g_host.cvar_get("cl_ragdoll_mp_profile_ver", "1", 0);
    cl_ragdoll_worldcache = g_host.cvar_get("cl_ragdoll_worldcache", "1", 0);

    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i)
        tune_vars[i].cvar = g_host.cvar_get(tune_vars[i].name, tune_vars[i].value, 0);
    for (i = 0; i < RD_FADE_PROFILES; ++i)
        impulse_profile_cvars[i] = g_host.cvar_get(impulse_profiles[i].name, impulse_profiles[i].default_value, 0);

    reset_tuning_cvars_to_defaults();

    g_host.cmd_add("ragdoll_status", cmd_ragdoll_status);
    g_host.cmd_add("ragdoll_reset", cmd_ragdoll_reset);
    g_host.cmd_add("ragdoll_perf_dump", cmd_ragdoll_perf_dump);
    g_host.cmd_add("cl_ragdoll_tuning", cmd_ragdoll_tuning);
    g_host.cmd_add("cl_ragdoll_reset_tuning", cmd_ragdoll_reset);
    g_host.cmd_add("cl_ragdoll_save_tuning", cmd_ragdoll_save_tuning);
    g_host.cmd_add("cl_ragdoll_restore_tuning", cmd_ragdoll_restore_tuning);
    g_host.cmd_add("cl_ragdoll_load_tuning", cmd_ragdoll_restore_tuning);

    if (!mp_tracker_ready) {
        rd_mp_tracker_init(&mp_tracker, epoch);
        mp_tracker_ready = 1;
    }
    rd_mp_tracker_set_weapon_kick(&mp_tracker, joy_resolve_weapon_kick, NULL);
    rd_mp_tracker_set_gib_fn(&mp_tracker, joy_gib_cb, NULL);
    rd_mp_tracker_set_blast_radii_fn(&mp_tracker, joy_blast_radii_cb, NULL);
    rd_mp_tracker_set_retire_callback(&mp_tracker, joy_retire_corpse_cb, NULL);
    rd_mp_tracker_set_round_reset_fn(&mp_tracker, joy_round_reset_cb, NULL);
    rd_mp_tracker_set_client_dismember(&mp_tracker, 1);
}

void rd_joy_shutdown(void)
{
    destroy_runtime();
    free(perf_ring);
    perf_ring = NULL;
    perf_head = 0u;
    perf_count = 0u;
    perf_seq = 0u;
    perf_was_enabled = 0;
    perf_last_val[0] = 0;
    if (mp_tracker_ready) {
        rd_mp_tracker_destroy(&mp_tracker);
        mp_tracker_ready = 0;
    }
    free(bindings);
    bindings = NULL;
    binding_capacity = 0;
}

static int server_rgt_active = 0;
static char saved_tune_vals[sizeof tune_vars / sizeof tune_vars[0]][64];
static char saved_impulse_vals[sizeof impulse_profiles / sizeof impulse_profiles[0]][64];
static char saved_extra_vals[3][64];

void rd_joy_disconnect(void)
{
    unsigned int i;

    destroy_runtime();
    if (server_rgt_active) {
        for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
            if (saved_tune_vals[i][0])
                g_host.cvar_set(tune_vars[i].name, saved_tune_vals[i]);
        }
        for (i = 0; i < RD_FADE_PROFILES; ++i) {
            if (saved_impulse_vals[i][0])
                g_host.cvar_set(impulse_profiles[i].name, saved_impulse_vals[i]);
        }
        if (saved_extra_vals[0][0]) g_host.cvar_set("cl_ragdoll_impulse", saved_extra_vals[0]);
        if (saved_extra_vals[1][0]) g_host.cvar_set("cl_ragdoll_maximpulse", saved_extra_vals[1]);
        if (saved_extra_vals[2][0]) g_host.cvar_set("cl_ragdoll_rollingfriction", saved_extra_vals[2]);
        server_rgt_active = 0;
    }
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

static int rgt_decode_value(const char *hex, char *out, int out_size)
{
    size_t len = hex ? strlen(hex) : 0;
    size_t i;
    int o = 0;

    if (len < 2 || (len & 1u) != 0 || (int)(len / 2) >= out_size)
        return 0;
    for (i = 0; i < len; i += 2) {
        int hi = hex_nibble(hex[i]);
        int lo = hex_nibble(hex[i + 1]);
        unsigned char ch;
        if (hi < 0 || lo < 0)
            return 0;
        ch = (unsigned char)((hi << 4) | lo);
        if (ch < 0x20 || ch >= 0x7f)
            return 0;
        out[o++] = (char)ch;
    }
    out[o] = 0;
    return 1;
}

static int rgt_cvar_allowed(const char *name)
{
    unsigned int i;
    if (!name || !name[0])
        return 0;
    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        if (!strcmp(tune_vars[i].name, name))
            return 1;
    }
    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        if (!strcmp(impulse_profiles[i].name, name))
            return 1;
    }
    if (!strcmp(name, "cl_ragdoll_impulse") ||
        !strcmp(name, "cl_ragdoll_maximpulse") ||
        !strcmp(name, "cl_ragdoll_rollingfriction"))
        return 1;
    return 0;
}

static int rgt_clamp_cvar_value(const char *name, const char *val, char *out, size_t out_size)
{
    unsigned int i;
    double a = 0.0, b = 0.0;
    char extra = 0;
    int n;

    if (!name || !name[0] || !val || !val[0] || !out || out_size < 16u)
        return 0;

    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        if (!strcmp(tune_vars[i].name, name)) {
            if (!strncmp(name, "cl_ragdoll_kick_", 16)) {
                n = sscanf(val, " %lf %lf %c", &a, &b, &extra);
                if (n < 1 || n > 2 || !isfinite(a) || (n == 2 && !isfinite(b)))
                    return 0;
                if (a < 0.0) a = 0.0;
                if (a > 200.0) a = 200.0;
                if (n == 2) {
                    if (b < -200.0) b = -200.0;
                    if (b > 200.0) b = 200.0;
                    snprintf(out, out_size, "%.6g %.6g", a, b);
                } else {
                    snprintf(out, out_size, "%.6g", a);
                }
                return 1;
            }
            if (!strncmp(name, "cl_ragdoll_gibradius_", 21)) {
                n = sscanf(val, " %lf %lf %c", &a, &b, &extra);
                if (n < 1 || n > 2 || !isfinite(a) || (n == 2 && !isfinite(b)))
                    return 0;
                if (a < 0.0) a = 0.0;
                if (a > 500.0) a = 500.0;
                if (n == 2) {
                    if (b < 0.0) b = 0.0;
                    if (b > 500.0) b = 500.0;
                    snprintf(out, out_size, "%.6g %.6g", a, b);
                } else {
                    snprintf(out, out_size, "%.6g", a);
                }
                return 1;
            }
            n = sscanf(val, " %lf %c", &a, &extra);
            if (n != 1 || !isfinite(a))
                return 0;
            if (a < tune_vars[i].low) a = tune_vars[i].low;
            if (a > tune_vars[i].high) a = tune_vars[i].high;
            snprintf(out, out_size, "%.6g", a);
            return 1;
        }
    }
    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        if (!strcmp(impulse_profiles[i].name, name)) {
            if (!_stricmp(val, "inherit")) {
                snprintf(out, out_size, "inherit");
                return 1;
            }
            n = sscanf(val, " %lf %lf %c", &a, &b, &extra);
            if (n < 1 || n > 2 || !isfinite(a) || (n == 2 && !isfinite(b)))
                return 0;
            if (a < 0.0) a = 0.0;
            if (a > 100.0) a = 100.0;
            if (n == 2) {
                if (b < -100.0) b = -100.0;
                if (b > 100.0) b = 100.0;
                snprintf(out, out_size, "%.6g %.6g", a, b);
            } else {
                snprintf(out, out_size, "%.6g", a);
            }
            return 1;
        }
    }
    if (!strcmp(name, "cl_ragdoll_impulse")) {
        n = sscanf(val, " %lf %lf %c", &a, &b, &extra);
        if (n < 1 || n > 2 || !isfinite(a) || (n == 2 && !isfinite(b)))
            return 0;
        if (a < 0.0) a = 0.0;
        if (a > 100.0) a = 100.0;
        if (n == 2) {
            if (b < -100.0) b = -100.0;
            if (b > 100.0) b = 100.0;
            snprintf(out, out_size, "%.6g %.6g", a, b);
        } else {
            snprintf(out, out_size, "%.6g 0", a);
        }
        return 1;
    }
    if (!strcmp(name, "cl_ragdoll_maximpulse")) {
        n = sscanf(val, " %lf %c", &a, &extra);
        if (n != 1 || !isfinite(a))
            return 0;
        if (a < 0.0) a = 0.0;
        if (a > 50000.0) a = 50000.0;
        snprintf(out, out_size, "%.6g", a);
        return 1;
    }
    if (!strcmp(name, "cl_ragdoll_rollingfriction")) {
        n = sscanf(val, " %lf %c", &a, &extra);
        if (n != 1 || !isfinite(a))
            return 0;
        if (a < 0.0) a = 0.0;
        if (a > 1.0) a = 1.0;
        snprintf(out, out_size, "%.6g", a);
        return 1;
    }
    return 0;
}

static void save_local_rgt_cvars_once(void)
{
    unsigned int i;
    if (server_rgt_active)
        return;
    for (i = 0; i < sizeof tune_vars / sizeof tune_vars[0]; ++i) {
        const char *s = (tune_vars[i].cvar && HOST_CVAR_STR(tune_vars[i].cvar)[0])
            ? HOST_CVAR_STR(tune_vars[i].cvar) : tune_vars[i].value;
        strncpy(saved_tune_vals[i], s ? s : "", sizeof(saved_tune_vals[0]) - 1);
        saved_tune_vals[i][sizeof(saved_tune_vals[0]) - 1] = 0;
    }
    for (i = 0; i < RD_FADE_PROFILES; ++i) {
        const char *s = (impulse_profile_cvars[i] && HOST_CVAR_STR(impulse_profile_cvars[i])[0])
            ? HOST_CVAR_STR(impulse_profile_cvars[i]) : impulse_profiles[i].default_value;
        strncpy(saved_impulse_vals[i], s ? s : "", sizeof(saved_impulse_vals[0]) - 1);
        saved_impulse_vals[i][sizeof(saved_impulse_vals[0]) - 1] = 0;
    }
    strncpy(saved_extra_vals[0], (cl_ragdoll_impulse && HOST_CVAR_STR(cl_ragdoll_impulse)[0]) ? HOST_CVAR_STR(cl_ragdoll_impulse) : "0 0", 63);
    strncpy(saved_extra_vals[1], (cl_ragdoll_maximpulse && HOST_CVAR_STR(cl_ragdoll_maximpulse)[0]) ? HOST_CVAR_STR(cl_ragdoll_maximpulse) : "10000", 63);
    strncpy(saved_extra_vals[2], (cl_ragdoll_rollingfriction && HOST_CVAR_STR(cl_ragdoll_rollingfriction)[0]) ? HOST_CVAR_STR(cl_ragdoll_rollingfriction) : "0.002", 63);
    server_rgt_active = 1;
}

void rd_joy_apply_server_rgt(const char *vfs_path)
{
    unsigned char *buf = NULL;
    int len;
    char *p, *end;
    int applied = 0;

    if (!vfs_path || !vfs_path[0])
        return;
    len = g_host.fs_load_file(vfs_path, (void **)&buf);
    if (len <= 0 || !buf)
        return;

    /* Validate header before saving/mutating local cvar state. */
    if (len < 23 || memcmp(buf, "Kingpin ragdoll tuning ", 23) != 0) {
        g_host.fs_free_file(buf);
        return;
    }

    {
        char *text = (char *)malloc((size_t)len + 1);
        if (!text) {
            g_host.fs_free_file(buf);
            return;
        }
        memcpy(text, buf, (size_t)len);
        text[len] = 0;
        g_host.fs_free_file(buf);

        p = text;
        end = text + len;
        while (p < end && *p != '\n')
            p++;
        if (p < end && *p == '\n')
            p++;

        while (p < end) {
            char *line_end = p;
            char *tab;
            char val[64];
            char clamped[64];

            while (line_end < end && *line_end != '\n' && *line_end != '\r')
                line_end++;
            if (line_end < end) {
                *line_end++ = 0;
                while (line_end < end && (*line_end == '\n' || *line_end == '\r'))
                    line_end++;
            }

            tab = strchr(p, '\t');
            if (tab) {
                *tab++ = 0;
                if (rgt_cvar_allowed(p) && rgt_decode_value(tab, val, sizeof(val)) &&
                    rgt_clamp_cvar_value(p, val, clamped, sizeof(clamped))) {
                    save_local_rgt_cvars_once();
                    g_host.cvar_set(p, clamped);
                    applied++;
                }
            }
            p = line_end;
        }
        free(text);
    }

    if (applied > 0) {
        config_runtime = NULL;
        if (runtime)
            configure_runtime();
        HOST_PRINTF("cl_ragdoll: applied %d server tuning values from %s\n", applied, vfs_path);
    }
}

void rd_joy_attach_renderer(void *reflib_hinstance)
{
    rd_renderer_query_fn query;
    renderer = NULL;
    if (!reflib_hinstance)
        return;
    query = (rd_renderer_query_fn)rd_module_symbol(reflib_hinstance, "KP_RagdollRendererAPI");
    if (query) {
        const rd_renderer_api *api = query(RD_BRIDGE_VERSION, sizeof(rd_renderer_api));
        if (rd_renderer_api_valid(api))
            renderer = api;
    }
}

void rd_joy_detach_renderer(void)
{
    if (renderer && renderer->Clear)
        renderer->Clear();
    if (runtime)
        rd_runtime_detach_models(runtime);
    renderer = NULL;
}

void rd_joy_attach_game(void *game_hinstance)
{
    rd_game_query_fn query;
    game = NULL;
    if (!game_hinstance)
        return;
    query = (rd_game_query_fn)rd_module_symbol(game_hinstance, "KP_RagdollGameAPI");
    if (query) {
        const rd_game_api *api = query(RD_BRIDGE_VERSION, sizeof(rd_game_api));
        if (rd_game_api_valid(api))
            game = api;
    }
}

void rd_joy_detach_game(void)
{
    if (game)
        game->BindServices(NULL);
    sp_clear_all();
    game = NULL;
}

static int same_cached_world(const char *mapname, uint64_t current_bsp_checksum)
{
    if (!worldcache_enabled() || !runtime || runtime_failed || !world_shapes)
        return 0;
    if (!mapname || !mapname[0] || !active_map[0] || strcmp(active_map, mapname) != 0)
        return 0;
    if (current_bsp_checksum == 0u || active_bsp_checksum != current_bsp_checksum)
        return 0;
    if (clip_mode != clips_wanted() || plane_budget != planes_wanted() || brush_error != error_wanted())
        return 0;
    return 1;
}

void rd_joy_server_spawn(const char *mapname)
{
    uint64_t cur_csum;
    int clear_world;

    if (game)
        game->BindServices(NULL);
    sp_clear_all();
    cur_csum = compute_bsp_checksum();
    clear_world = !same_cached_world(mapname, cur_csum);
    reset_client_runtime(1, clear_world);
    if (mapname && mapname[0])
        snprintf(active_map, sizeof active_map, "%s", mapname);
}

void rd_joy_server_boundary(int server_frame)
{
    uint32_t tick = (server_frame >= 0) ? (uint32_t)server_frame : 0u;
    if (game)
        game->BindServices(NULL);
    sp_clear_all();
    sp_game_tick = tick;
    if (sp_game_wanted() && ensure_runtime() &&
        game->Reset(epoch, RD_SESSION_LOCAL_SINGLE_PLAYER, tick) &&
        game->BindServices(&sp_game_services.base)) {
        sp_game_active = 1;
    } else if (game) {
        game->Reset(epoch, 0u, tick);
    }
}

void rd_joy_server_frame_begin(int server_frame)
{
    uint32_t tick = (server_frame >= 0) ? (uint32_t)server_frame : 0u;
    int want_sp = sp_game_wanted();
    if (want_sp != sp_game_active) {
        sp_clear_all();
        if (runtime)
            rd_runtime_clear_actors(runtime, scene_time);
        if (++epoch == 0u)
            epoch = 1u;
        if (want_sp && ensure_runtime() &&
            game->Reset(epoch, RD_SESSION_LOCAL_SINGLE_PLAYER, tick) &&
            game->BindServices(&sp_game_services.base)) {
            sp_game_active = 1;
        } else if (game) {
            game->BindServices(NULL);
            game->Reset(epoch, 0u, tick);
        }
    }
    if (sp_game_active && game) {
        if (runtime)
            configure_runtime();
        if (game->BeginTick(tick))
            sp_game_tick = tick;
        else {
            game->BindServices(NULL);
            sp_clear_all();
        }
    }
}

static int sp_drain_deaths(void)
{
    rd_death_event events[RD_EVENT_CAPACITY];
    uint32_t count, i;
    if (!sp_game_active || !game)
        return 0;
    count = game->Drain(events, RD_EVENT_CAPACITY);
    if (count > RD_EVENT_CAPACITY) {
        game->BindServices(NULL);
        sp_clear_all();
        return 0;
    }
    for (i = 0; i < count; ++i) {
        rd_entity_key cur;
        const rd_death_event *ev = &events[i];
        uint32_t slot = ev->key.slot;
        if (ev->version != RD_BRIDGE_VERSION || ev->bytes != sizeof *ev ||
            !rd_key_valid(&ev->key) || ev->key.epoch != epoch ||
            slot >= RD_ENTITY_CAPACITY ||
            !game->IdentityAt(slot, sp_game_tick, &cur) || !rd_key_equal(&cur, &ev->key))
            continue;
        if (ev->kind == RD_EVENT_DEATH && ev->sequence) {
            sp_pending[slot] = *ev;
            if (!sp_pending_active[slot]) {
                sp_pending_active[slot] = 1;
                sp_pending_slots[sp_pending_count++] = (uint16_t)slot;
            }
            if (debug_enabled())
                HOST_PRINTF("cl_ragdoll: sp death slot=%u clip=%u tick=%u\n", slot, ev->clip, ev->server_tick);
        } else if (ev->kind == RD_EVENT_RETIRE) {
            sp_pending_clear_slot(slot);
            if (runtime)
                rd_runtime_remove(runtime, &ev->key);
        }
    }
    return 1;
}

void rd_joy_server_packets_done(void)
{
    sp_drain_deaths();
}

void rd_joy_server_frame_end(void)
{
    rd_shot_event shots[RD_SHOT_CAPACITY];
    uint32_t count, i;
    if (!sp_drain_deaths())
        return;
    count = game->DrainShots(shots, RD_SHOT_CAPACITY);
    if (count > RD_SHOT_CAPACITY) {
        game->BindServices(NULL);
        sp_clear_all();
        return;
    }
    for (i = 0; i < count; ++i) {
        if (runtime && shots[i].epoch == epoch &&
            shots[i].server_tick <= sp_game_tick && sp_game_tick - shots[i].server_tick <= 1u) {
            rd_runtime_shot(runtime, &shots[i]);
        }
    }
    if (runtime)
        configure_runtime();
}

void rd_joy_server_shutdown(void)
{
    if (game)
        game->BindServices(NULL);
    sp_clear_all();
    /* Never tear down an active client ODE runtime during listen/demo server
     * shutdown (e.g. demo EOF before client receives svc_disconnect): client
     * rd_joy_disconnect() / rd_joy_client_map() own client runtime teardown. */
    if (!g_host.client_is_active || !g_host.client_is_active())
        destroy_runtime();
}

void rd_joy_client_map(const char *mapname)
{
    uint64_t cur_csum;
    int clear_world;

    if (!mapname || !mapname[0])
        return;
    /* Same-map restart / C.R.A.S.H. round reset: verify BSP fingerprint +
     * geometry settings, keeping static ODE world & assets intact (< 1 ms). */
    cur_csum = compute_bsp_checksum();
    clear_world = !same_cached_world(mapname, cur_csum);
    reset_client_runtime(!sp_game_active, clear_world);
    snprintf(active_map, sizeof active_map, "%s", mapname);

    /* Eagerly pre-warm ODE runtime + BSP world shapes behind the loading plaque
     * while CL_PrepRefresh() is running so wf=1 avoids a 184-642 ms hitch. */
    if (worldcache_enabled() && cl_ragdoll && HOST_CVAR_FLOAT(cl_ragdoll) != 0.0f &&
        !runtime && !runtime_failed &&
        g_host.cm_num_inline_models && g_host.cm_num_inline_models() >= 1) {
        if (ensure_runtime_ex(cur_csum))
            active_bsp_checksum = cur_csum ? cur_csum : active_bsp_checksum;
    }
}

void rd_joy_clear_corpses(void)
{
    if (!sp_game_active)
        clear_corpses_only(1);
}

void rd_joy_set_clientinfo_models(int client_idx, const char *dir, const char *head_override)
{
    char (*dst)[MAX_QPATH];
    if (!dir || !dir[0])
        return;
    if (client_idx < 0)
        dst = base_part_names;
    else if (client_idx < MAX_CLIENTS)
        dst = client_part_names[client_idx];
    else
        return;

    if (head_override && head_override[0])
        snprintf(dst[0], MAX_QPATH, "%s", head_override);
    else
        snprintf(dst[0], MAX_QPATH, "%shead.mdx", dir);
    snprintf(dst[1], MAX_QPATH, "%slegs.mdx", dir);
    snprintf(dst[2], MAX_QPATH, "%sbody.mdx", dir);
}

void rd_joy_scene_clear(void)
{
    binding_max_index = 0;
    if (bindings && binding_capacity)
        memset(bindings, 0, (size_t)binding_capacity * sizeof *bindings);
}

void rd_joy_begin_snapshot(uint32_t server_frame, double cl_time_sec)
{
    if (!mp_tracker_ready)
        return;
    if (!wanted()) {
        if (!sp_game_active && (mp_was_wanted || has_live_mp_corpses())) {
            clear_corpses_only(1);
            mp_was_wanted = 0;
        }
        return;
    }
    mp_was_wanted = 1;
    if (!sp_game_active && g_host.client_sv_fps)
        rd_mp_tracker_set_sv_fps(&mp_tracker, g_host.client_sv_fps());
    if ((!runtime || scene_serial == 0u) && cl_time_sec >= 0.0) {
        scene_time = cl_time_sec;
        if (runtime)
            rd_runtime_rebase_empty(runtime, scene_time);
    }
    if (runtime && !sp_game_active) {
        rd_runtime_set_tick_seconds(runtime, rd_mp_tick_interval(&mp_tracker));
        if (mp_tracker.pending_impact_count > 0u)
            rd_mp_flush_impacts(&mp_tracker, runtime, cl_time_sec);
    }
    rd_mp_begin_snapshot(&mp_tracker, server_frame, cl_time_sec);
    if (runtime && !sp_game_active)
        rd_runtime_set_tick_seconds(runtime, rd_mp_tick_interval(&mp_tracker));
}

void rd_joy_observe_alive_info(uint32_t entnum, int skinnum, const float origin[3], const float angles[3], float scale)
{
    const char *resolved[3] = {NULL, NULL, NULL};
    if (!wanted() || !mp_tracker_ready || sp_game_active)
        return;
    if (skinnum >= 0) {
        int cidx = skinnum & 0xff;
        const char (*src)[MAX_QPATH] = (cidx >= 0 && cidx < MAX_CLIENTS && client_part_names[cidx][0][0])
            ? client_part_names[cidx] : base_part_names;
        if (src[0][0] && src[1][0] && src[2][0]) {
            resolved[0] = src[0];
            resolved[1] = src[1];
            resolved[2] = src[2];
        }
    }
    rd_mp_observe_alive_info(&mp_tracker, entnum, skinnum, origin, angles, scale,
        resolved[0] ? resolved : NULL, g_host.client_time_sec());
}

void rd_joy_observe_alive(uint32_t entnum, const float origin[3], const float angles[3])
{
    rd_joy_observe_alive_info(entnum, -1, origin, angles, 0.0f);
}

void rd_joy_observe_lighting(uint32_t entnum, const void *model_lighting, size_t lighting_bytes, int renderfx2, int flags)
{
    if (!wanted() || sp_game_active || entnum >= RD_ENTITY_CAPACITY ||
        !model_lighting || lighting_bytes == 0u || lighting_bytes > sizeof(slot_lighting[entnum].lighting_blob))
        return;
    slot_lighting[entnum].valid = 1;
    memcpy(slot_lighting[entnum].lighting_blob, model_lighting, lighting_bytes);
    slot_lighting[entnum].lighting_bytes = lighting_bytes;
    slot_lighting[entnum].renderfx2 = renderfx2;
    slot_lighting[entnum].flags = flags;
}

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
    const char *const model_names[3])
{
    const char *resolved[3] = {NULL, NULL, NULL};
    int has_ragdoll = 0;
    rd_scene_binding b;
    rd_death_event ev;

    if (!wanted() || !ensure_runtime() || !mp_tracker_ready)
        return;

    if (sp_game_active && game && !is_player && entnum < RD_ENTITY_CAPACITY) {
        uint32_t sv_tick = (mp_tracker.server_tick > 0u) ? mp_tracker.server_tick : sp_game_tick;
        rd_entity_key cur_key;
        if (game->IdentityAt(entnum, sp_identity_tick(sv_tick), &cur_key)) {
            rd_snapshot_motion *m = &sp_motions[entnum];
            int same_ent = (m->valid && rd_key_equal(&sp_motion_keys[entnum], &cur_key));
            if (!same_ent || m->tick != sv_tick) {
                if (same_ent && m->tick + 1u == sv_tick) {
                    m->previous_tick = m->tick;
                    m->previous_frame = m->frame;
                    m->previous_scale = m->scale;
                    memcpy(m->previous_origin, m->origin, sizeof m->previous_origin);
                    memcpy(m->previous_angles, m->angles, sizeof m->previous_angles);
                } else {
                    int use_vel = (sp_pending_active[entnum] && rd_key_equal(&sp_pending[entnum].key, &cur_key) &&
                        sv_tick >= sp_pending[entnum].server_tick && sv_tick - sp_pending[entnum].server_tick <= 1u);
                    m->previous_tick = (sv_tick > 0u) ? (sv_tick - 1u) : 0u;
                    m->previous_frame = frame;
                    m->previous_scale = scale;
                    memcpy(m->previous_angles, angles, sizeof m->previous_angles);
                    for (int k = 0; k < 3; ++k)
                        m->previous_origin[k] = origin[k] - (use_vel ? sp_pending[entnum].velocity[k] * 0.1f : 0.0f);
                }
                m->valid = 1u;
                m->tick = sv_tick;
                m->frame = frame;
                m->scale = scale;
                memcpy(m->origin, origin, sizeof m->origin);
                memcpy(m->angles, angles, sizeof m->angles);
                sp_motion_keys[entnum] = cur_key;
            }
            if (sp_pending_active[entnum] && sp_pending[entnum].kind == RD_EVENT_DEATH &&
                rd_key_equal(&sp_pending[entnum].key, &cur_key)) {
                uint32_t hidden[3];
                int vis_ok;
                hidden[0] = invisible_objects ? invisible_objects[0] : 0u;
                hidden[1] = invisible_objects ? invisible_objects[1] : 0u;
                hidden[2] = invisible_objects ? invisible_objects[2] : 0u;
                sp_pending[entnum].invisible_objects[0] = hidden[0];
                sp_pending[entnum].invisible_objects[1] = hidden[1];
                sp_pending[entnum].invisible_objects[2] = hidden[2];
                vis_ok = rd_runtime_visibility(runtime, &cur_key, hidden);
                if (vis_ok < 0) {
                    sp_pending_clear_slot(entnum);
                    rd_runtime_remove(runtime, &cur_key);
                } else if (vis_ok > 0) {
                    rd_runtime_schedule_animation_motion(runtime, &cur_key, m,
                        (double)m->tick * 0.1, mp_tracker.now);
                }
            }
        } else {
            sp_motions[entnum].valid = 0u;
        }
        return;
    }

    if (model_names && model_names[0] && model_names[1] && model_names[2]) {
        resolved[0] = model_names[0];
        resolved[1] = model_names[1];
        resolved[2] = model_names[2];
    } else if (modelindex == 255) {
        int cidx = skinnum & 0xff;
        const char (*src)[MAX_QPATH] = (cidx >= 0 && cidx < MAX_CLIENTS && client_part_names[cidx][0][0])
            ? client_part_names[cidx] : base_part_names;
        if (!src[0][0] || !src[1][0] || !src[2][0])
            return;
        resolved[0] = src[0];
        resolved[1] = src[1];
        resolved[2] = src[2];
    } else {
        return;
    }

    rd_mp_observe_entity(&mp_tracker, runtime, entnum, is_player, max_clients,
        modelindex, skinnum, event_id, frame, origin, render_z, angles, scale,
        invisible_objects, resolved, &b, &ev, &has_ragdoll);

    if (has_ragdoll) {
        int vis_ok = rd_runtime_visibility(runtime, &b.key, ev.invisible_objects);
        if (vis_ok < 0) {
            rd_runtime_remove(runtime, &b.key);
        } else if (vis_ok > 0) {
            double anim_end = mp_tracker.now + 0.1;
            double anim_dur = 0.1;
            double anim_avail = mp_tracker.now;
            if (rd_mp_slot_motion_timing(&mp_tracker, entnum, &anim_end, &anim_dur, &anim_avail)) {
                rd_runtime_schedule_animation_motion_span(runtime, &b.key, &b.motion,
                    anim_end, anim_dur, anim_avail);
            } else {
                rd_runtime_schedule_animation_motion(runtime, &b.key, &b.motion,
                    mp_tracker.now + 0.1, mp_tracker.now);
            }
        }
    }
}

void rd_joy_get_invisible(uint32_t entnum, uint32_t out_inv[3])
{
    if (!out_inv)
        return;
    out_inv[0] = out_inv[1] = out_inv[2] = 0u;
    if (!wanted() || !mp_tracker_ready || sp_game_active || entnum >= mp_tracker.slot_capacity)
        return;
    if (mp_tracker.slots[entnum].active && mp_tracker.slots[entnum].has_actor) {
        out_inv[0] = mp_tracker.slots[entnum].client_invisible[0];
        out_inv[1] = mp_tracker.slots[entnum].client_invisible[1];
        out_inv[2] = mp_tracker.slots[entnum].client_invisible[2];
    }
}

int rd_joy_has_actor(uint32_t entnum)
{
    if (!wanted() || !runtime || runtime_failed)
        return 0;
    if (sp_game_active) {
        return (entnum < RD_ENTITY_CAPACITY && sp_pending_active[entnum] &&
            sp_pending[entnum].kind == RD_EVENT_DEATH &&
            rd_runtime_body_mask(runtime, &sp_pending[entnum].key) != 0u) ? 1 : 0;
    }
    if (!mp_tracker_ready || entnum >= mp_tracker.slot_capacity)
        return 0;
    return (mp_tracker.slots[entnum].active && mp_tracker.slots[entnum].has_actor &&
        rd_runtime_body_mask(runtime, &mp_tracker.slots[entnum].key) != 0u) ? 1 : 0;
}

static void joy_bind_synthetic(int render_ent_index, const rd_synth_corpse *sc)
{
    uint32_t i, tick;
    if (render_ent_index < 0 || !sc || !ensure_bindings(render_ent_index + 1))
        return;
    tick = (sc->last_scheduled_tick > 0u) ? sc->last_scheduled_tick
        : (sc->birth_tick > 0u ? sc->birth_tick : 1u);
    bindings[render_ent_index].key = sc->key;
    bindings[render_ent_index].part = 0u;
    memset(&bindings[render_ent_index].motion, 0, sizeof bindings[render_ent_index].motion);
    bindings[render_ent_index].motion.valid = 1u;
    bindings[render_ent_index].motion.tick = tick;
    bindings[render_ent_index].motion.previous_tick = tick - 1u;
    bindings[render_ent_index].motion.frame = sc->frame;
    bindings[render_ent_index].motion.previous_frame = sc->prev_frame;
    for (i = 0; i < 3u; ++i) {
        bindings[render_ent_index].motion.origin[i] = sc->origin[i];
        bindings[render_ent_index].motion.previous_origin[i] = (sc->last_scheduled_tick > sc->birth_tick) ? sc->origin[i] : sc->prev_origin[i];
        bindings[render_ent_index].motion.angles[i] = sc->angles[i];
        bindings[render_ent_index].motion.previous_angles[i] = sc->angles[i];
    }
    bindings[render_ent_index].motion.scale = sc->scale;
    bindings[render_ent_index].motion.previous_scale = sc->scale;
    if (render_ent_index + 1 > binding_max_index)
        binding_max_index = render_ent_index + 1;
}

void rd_joy_bind_entity(int render_ent_index, uint32_t slot, uint32_t part)
{
    uint32_t i;
    if (render_ent_index < 0 || !mp_tracker_ready || !ensure_bindings(render_ent_index + 1))
        return;
    if (sp_game_active && slot < RD_ENTITY_CAPACITY && sp_pending_active[slot] &&
        sp_pending[slot].kind == RD_EVENT_DEATH && sp_motions[slot].valid &&
        rd_key_equal(&sp_motion_keys[slot], &sp_pending[slot].key)) {
        bindings[render_ent_index].key = sp_pending[slot].key;
        bindings[render_ent_index].part = part;
        bindings[render_ent_index].motion = sp_motions[slot];
        if (render_ent_index + 1 > binding_max_index)
            binding_max_index = render_ent_index + 1;
        return;
    }
    for (i = 0; i < mp_tracker.slot_capacity; ++i) {
        const rd_mp_slot_state *s = &mp_tracker.slots[i];
        if (s->active && s->has_actor && i == slot) {
            uint32_t tick = (s->anim_tick > 0u) ? s->anim_tick
                : (mp_tracker.server_tick > 0u ? mp_tracker.server_tick : 1u);
            bindings[render_ent_index].key = s->key;
            bindings[render_ent_index].part = part;
            memset(&bindings[render_ent_index].motion, 0, sizeof bindings[render_ent_index].motion);
            bindings[render_ent_index].motion.valid = 1u;
            bindings[render_ent_index].motion.tick = tick;
            bindings[render_ent_index].motion.previous_tick = tick - 1u;
            bindings[render_ent_index].motion.frame = s->anim_frame;
            bindings[render_ent_index].motion.previous_frame = s->anim_prev_frame;
            memcpy(bindings[render_ent_index].motion.origin, s->motion_origin, sizeof s->motion_origin);
            memcpy(bindings[render_ent_index].motion.previous_origin, s->motion_prev_origin, sizeof s->motion_prev_origin);
            memcpy(bindings[render_ent_index].motion.angles, s->motion_angles, sizeof s->motion_angles);
            memcpy(bindings[render_ent_index].motion.previous_angles, s->motion_prev_angles, sizeof s->motion_prev_angles);
            bindings[render_ent_index].motion.scale = s->scale;
            bindings[render_ent_index].motion.previous_scale = s->scale;
            if (render_ent_index + 1 > binding_max_index)
                binding_max_index = render_ent_index + 1;
            break;
        }
    }
}

static int joy_retire_corpse_cb(void *ctx, const rd_entity_key *key, uint32_t orig_slot,
    uint32_t rig, uint32_t clip, int frame, int skinnum,
    const float origin[3], const float angles[3], float scale,
    const uint32_t invisible_objects[3], const char *const model_names[3])
{
    uint32_t m;
    int slot_free = -1, evict = 0;
    double now = g_host.client_time_sec();
    rd_synth_corpse *sc;
    int cidx = skinnum & 0xff;
    (void)ctx;

    if (!runtime || runtime_failed || !key || !origin || !angles || !model_names || !model_names[0])
        return 0;
    if (rd_runtime_body_mask(runtime, key) == 0u)
        return 0;
    for (m = 0u; m < RD_SYNTH_CORPSE_CAP; ++m) {
        if (synth_corpses[m].active && rd_key_equal(&synth_corpses[m].key, key))
            return 1;
        if (!synth_corpses[m].active && slot_free < 0)
            slot_free = (int)m;
    }
    if (slot_free < 0) {
        int found_retiring = 0;
        for (m = 0u; m < RD_SYNTH_CORPSE_CAP; ++m) {
            if (synth_corpses[m].retiring) {
                if (!found_retiring || synth_corpses[m].sink_start < synth_corpses[evict].sink_start) {
                    evict = (int)m;
                    found_retiring = 1;
                }
            } else if (!found_retiring && synth_corpses[m].birth_time < synth_corpses[evict].birth_time) {
                evict = (int)m;
            }
        }
        rd_mp_unregister_ext_corpse(&mp_tracker, &synth_corpses[evict].key);
        rd_runtime_remove(runtime, &synth_corpses[evict].key);
        slot_free = evict;
    }
    sc = &synth_corpses[slot_free];
    memset(sc, 0, sizeof *sc);
    sc->active = 1;
    sc->promoted = 1;
    sc->retiring = 1;
    sc->sinking = 1;
    sc->orig_slot = orig_slot;
    sc->rig = rig;
    sc->clip = clip;
    sc->first_frame = frame;
    sc->last_frame = frame;
    sc->frame = frame;
    sc->prev_frame = frame;
    sc->skinnum = skinnum;
    sc->ci_idx = (cidx >= 0 && cidx < MAX_CLIENTS) ? cidx : 0;
    sc->key = *key;
    sc->scale = scale;
    sc->birth_time = now;
    sc->sink_start = now;
    if (!rd_runtime_torso_origin(runtime, key, sc->origin))
        memcpy(sc->origin, origin, sizeof sc->origin);
    memcpy(sc->death_origin, origin, sizeof sc->death_origin);
    memcpy(sc->prev_origin, sc->origin, sizeof sc->prev_origin);
    memcpy(sc->angles, angles, sizeof sc->angles);
    for (m = 0u; m < 3u; ++m) {
        sc->invisible_objects[m] = invisible_objects ? invisible_objects[m] : 0u;
        snprintf(sc->model_names[m], sizeof sc->model_names[m], "%s",
            (model_names[m] && model_names[m][0]) ? model_names[m] : "");
    }
    if (orig_slot > 0u && orig_slot < RD_ENTITY_CAPACITY && slot_lighting[orig_slot].valid) {
        sc->has_lighting = 1;
        sc->lighting_bytes = slot_lighting[orig_slot].lighting_bytes;
        memcpy(sc->lighting_blob, slot_lighting[orig_slot].lighting_blob, sc->lighting_bytes);
        sc->renderfx2 = slot_lighting[orig_slot].renderfx2;
        sc->flags = slot_lighting[orig_slot].flags;
    }
    rd_runtime_set_visual_z_offset(runtime, &sc->key, 0.0, 1);
    rd_mp_register_ext_corpse(&mp_tracker, &sc->key, sc->invisible_objects);
    return 1;
}

void rd_joy_emit_synthetic_corpses(void)
{
    uint32_t k, i;
    double now = g_host.client_time_sec();
    int parental;
    if (!wanted() || !runtime || runtime_failed || !mp_tracker_ready || sp_game_active)
        return;
    parental = (g_host.cvar_var_value("cl_parental_lock") != 0.0f && g_host.cvar_var_value("cl_parental_override") == 0.0f);

    /* Promote any gibbed BodyQue corpse whose server slot vanished this frame */
    for (k = 0; k < RD_SYNTH_CORPSE_CAP; ++k) {
        rd_gibbed_corpse_mark *gm = &gibbed_corpse_marks[k];
        if (!gm->active)
            continue;
        if (now - gm->mark_time > 0.5) {
            gm->active = 0;
            continue;
        }
        for (i = 0; i < mp_tracker.slot_capacity; ++i) {
            rd_mp_slot_state *s = &mp_tracker.slots[i];
            if (!s->active || !s->has_actor || s->is_player || s->seen_this_frame)
                continue;
            if (rd_key_equal(&s->key, &gm->key)) {
                int slot_free = -1;
                uint32_t m;
                for (m = 0; m < RD_SYNTH_CORPSE_CAP; ++m) {
                    if (!synth_corpses[m].active) {
                        slot_free = (int)m;
                        break;
                    }
                }
                if (slot_free >= 0) {
                    rd_synth_corpse *sc = &synth_corpses[slot_free];
                    int ax;
                    memset(sc, 0, sizeof *sc);
                    sc->active = 1;
                    sc->promoted = 1;
                    sc->orig_slot = i;
                    sc->rig = s->rig;
                    sc->clip = s->clip;
                    sc->birth_tick = mp_tracker.server_tick > 0u ? mp_tracker.server_tick : 1u;
                    sc->last_scheduled_tick = sc->birth_tick;
                    sc->first_frame = s->frame;
                    sc->last_frame = s->frame;
                    sc->frame = s->frame;
                    sc->prev_frame = s->frame;
                    sc->skinnum = s->skinnum;
                    sc->ci_idx = s->skinnum & 0xff;
                    sc->key = s->key;
                    sc->scale = s->scale;
                    if (i < RD_ENTITY_CAPACITY && slot_lighting[i].valid) {
                        sc->has_lighting = 1;
                        sc->lighting_bytes = slot_lighting[i].lighting_bytes;
                        memcpy(sc->lighting_blob, slot_lighting[i].lighting_blob, sc->lighting_bytes);
                        sc->renderfx2 = slot_lighting[i].renderfx2;
                        sc->flags = slot_lighting[i].flags;
                    }
                    sc->birth_time = now;
                    if (!rd_runtime_torso_origin(runtime, &s->key, sc->origin))
                        memcpy(sc->origin, s->locked_origin, sizeof sc->origin);
                    memcpy(sc->death_origin, s->death_origin, sizeof sc->death_origin);
                    for (ax = 0; ax < 3; ++ax) {
                        sc->prev_origin[ax] = sc->origin[ax];
                        sc->angles[ax] = s->locked_angles[ax];
                        sc->invisible_objects[ax] = s->invisible_objects[ax] | s->client_invisible[ax];
                        snprintf(sc->model_names[ax], sizeof sc->model_names[ax], "%s", s->model_names[ax]);
                    }
                    rd_mp_register_ext_corpse(&mp_tracker, &sc->key, sc->invisible_objects);
                    s->has_actor = 0;
                    s->active = 0;
                    memset(s->client_invisible, 0, sizeof s->client_invisible);
                    memset(s->limb_damage, 0, sizeof s->limb_damage);
                }
                gm->active = 0;
                break;
            }
        }
    }

    for (k = 0; k < RD_SYNTH_CORPSE_CAP; ++k) {
        rd_synth_corpse *sc = &synth_corpses[k];
        double age;
        int j;
        if (!sc->active)
            continue;
        age = now - sc->birth_time;
        if (age < 0.0) {
            sc->birth_time = now;
            age = 0.0;
        }
        if (sc->retiring) {
            double sink_age = now - sc->sink_start;
            double dz;
            if (sink_age < 0.0) {
                sc->sink_start = now;
                sink_age = 0.0;
            }
            if (sink_age >= 2.5) {
                rd_mp_unregister_ext_corpse(&mp_tracker, &sc->key);
                rd_runtime_remove(runtime, &sc->key);
                sc->active = 0;
                continue;
            }
            dz = -32.0 * (sink_age / 2.5);
            sc->sinking = 1;
            rd_runtime_set_visual_z_offset(runtime, &sc->key, dz, 1);
        } else {
            /* Deduplicate if server kept/spawned a real player/BodyQue corpse or player is still alive */
            if (!sc->promoted && age <= 0.6) {
                int dup = 0;
                if (sc->orig_slot > 0u && sc->orig_slot < mp_tracker.slot_capacity) {
                    const rd_mp_slot_state *orig = &mp_tracker.slots[sc->orig_slot];
                    if (orig->active && orig->seen_this_frame && !orig->has_actor &&
                        orig->has_alive_state && orig->alive_tick == mp_tracker.server_tick) {
                        float dx = orig->alive_origin[0] - sc->origin[0];
                        float dy = orig->alive_origin[1] - sc->origin[1];
                        float dz = orig->alive_origin[2] - sc->origin[2];
                        if (dx * dx + dy * dy + dz * dz < 96.0f * 96.0f)
                            dup = 1;
                    }
                }
                for (i = 0; !dup && i < mp_tracker.slot_capacity; ++i) {
                    const rd_mp_slot_state *s = &mp_tracker.slots[i];
                    float dx, dy, dz;
                    if (!s->active || !s->has_actor || !s->seen_this_frame || s->modelindex != 255)
                        continue;
                    if ((s->skinnum & 0xff) != sc->ci_idx)
                        continue;
                    if (fabs(s->birth_time - sc->birth_time) > 0.35)
                        continue;
                    dx = s->origin[0] - sc->origin[0];
                    dy = s->origin[1] - sc->origin[1];
                    dz = s->origin[2] - sc->origin[2];
                    if (dx * dx + dy * dy + dz * dz < 96.0f * 96.0f) {
                        dup = 1;
                        break;
                    }
                }
                if (dup) {
                    rd_mp_unregister_ext_corpse(&mp_tracker, &sc->key);
                    rd_runtime_remove(runtime, &sc->key);
                    sc->active = 0;
                    continue;
                }
            }
            if (age >= 10.5) {
                rd_mp_unregister_ext_corpse(&mp_tracker, &sc->key);
                rd_runtime_remove(runtime, &sc->key);
                sc->active = 0;
                continue;
            }
            if (age >= 8.0) {
                double dz = -32.0 * ((age - 8.0) / 2.5);
                sc->sinking = 1;
                rd_runtime_set_visual_z_offset(runtime, &sc->key, dz, 1);
            } else if (!sc->promoted && !sc->sinking) {
                uint32_t target_step = (age > 0.0) ? (uint32_t)floor(age / 0.1) : 0u;
                if (target_step > sc->anim_step) {
                    uint32_t step_end_idx = target_step;
                    if (step_end_idx > sc->anim_step + 4u)
                        sc->anim_step = step_end_idx - 1u;
                    while (sc->anim_step < step_end_idx) {
                        int next_frame;
                        sc->anim_step++;
                        next_frame = sc->first_frame + (int)sc->anim_step;
                        if (next_frame > sc->last_frame)
                            next_frame = sc->last_frame;
                        if (next_frame != sc->frame) {
                            sc->prev_frame = sc->frame;
                            sc->frame = next_frame;
                            if (rd_runtime_body_mask(runtime, &sc->key) != 0u) {
                                rd_snapshot_motion m;
                                uint32_t anim_tick;
                                double step_avail = sc->birth_time + (double)sc->anim_step * 0.1;
                                double step_end = step_avail + 0.1;
                                int ax;
                                if (step_avail > now)
                                    step_avail = now;
                                if (step_end < now + 0.02) {
                                    step_avail = now;
                                    step_end = now + 0.1;
                                }
                                if (sc->last_scheduled_tick == 0u)
                                    sc->last_scheduled_tick = (sc->birth_tick > 0u) ? sc->birth_tick : 1u;
                                anim_tick = sc->last_scheduled_tick + 1u;
                                if (anim_tick == 0u)
                                    anim_tick = 1u;
                                memset(&m, 0, sizeof m);
                                m.valid = 1u;
                                m.tick = anim_tick;
                                m.previous_tick = anim_tick - 1u;
                                m.frame = sc->frame;
                                m.previous_frame = sc->prev_frame;
                                for (ax = 0; ax < 3; ++ax) {
                                    m.origin[ax] = sc->origin[ax];
                                    m.previous_origin[ax] = sc->origin[ax];
                                    m.angles[ax] = sc->angles[ax];
                                    m.previous_angles[ax] = sc->angles[ax];
                                }
                                m.scale = sc->scale;
                                m.previous_scale = sc->scale;
                                rd_runtime_schedule_animation_motion_span(runtime, &sc->key, &m, step_end, 0.1, step_avail);
                                sc->last_scheduled_tick = anim_tick;
                            }
                        } else {
                            sc->prev_frame = sc->frame;
                            sc->anim_step = step_end_idx;
                            break;
                        }
                    }
                }
            }
        }
        rd_mp_get_ext_invisible(&mp_tracker, &sc->key, sc->invisible_objects);

        {
            int bright_team = 0;
            float bt = g_host.cvar_var_value("r_brightteam");
            if (bt > 0.0f && g_host.client_is_team_game())
                bright_team = (int)bt;
            for (j = 0; j < 3; ++j) {
                int use_lerp = (!sc->promoted && !sc->sinking && sc->frame != sc->prev_frame) ? 1 : 0;
                uint32_t inv = parental ? 0u : sc->invisible_objects[j];
                int ent_idx = g_host.add_synthetic_part(
                    sc->ci_idx, j,
                    sc->origin, sc->angles,
                    sc->frame, sc->prev_frame, use_lerp, sc->scale,
                    sc->has_lighting ? sc->lighting_blob : NULL,
                    sc->has_lighting ? sc->lighting_bytes : 0u,
                    sc->has_lighting, sc->renderfx2, bright_team, inv);
                if (ent_idx >= 0) {
                    joy_bind_synthetic(ent_idx, sc);
                    if (bindings[ent_idx].key.slot == sc->key.slot)
                        bindings[ent_idx].part = (uint32_t)j;
                }
            }
        }
    }
}

void rd_joy_end_snapshot(void)
{
    if (!mp_tracker_ready)
        return;
    if (!wanted()) {
        if (!sp_game_active && (mp_was_wanted || has_live_mp_corpses())) {
            clear_corpses_only(1);
            mp_was_wanted = 0;
        }
        return;
    }
    rd_mp_end_snapshot(&mp_tracker, runtime, g_host.client_time_sec());
    if (runtime && !sp_game_active)
        rd_runtime_set_tick_seconds(runtime, rd_mp_tick_interval(&mp_tracker));
}

void rd_joy_scene_sort(void *entities, size_t count, size_t stride,
    int (*compare)(const void *, const void *))
{
    if (!entities || !count || !compare)
        return;
    if (wanted() && active && bindings && count <= (size_t)binding_capacity) {
        if (rd_scene_sort(entities, count, stride, bindings, compare))
            return;
    }
    qsort(entities, count, stride, compare);
}

void rd_joy_before_render(double cl_time_sec, const void *entities, int count)
{
    rd_scene_frame frame;
    int advanced;

    if (!renderer || !renderer->BindFrame || !renderer->Clear)
        return;
    if (!wanted() || count <= 0 || !entities) {
        if (!wanted() && !sp_game_active && (mp_was_wanted || has_live_mp_corpses())) {
            clear_corpses_only(1);
            mp_was_wanted = 0;
        }
        renderer->Clear();
        return;
    }
    if (runtime) {
        if (scene_serial == 0u) {
            scene_time = (cl_time_sec >= 0.0) ? cl_time_sec : 0.0;
            rd_runtime_rebase_empty(runtime, scene_time);
        } else if (cl_time_sec < scene_time - 2.0) {
            const char *cur_map = current_client_mapname();
            uint64_t cur_csum = compute_bsp_checksum();
            int clear_world;
            if (!cur_map || !cur_map[0])
                cur_map = active_map;
            clear_world = !same_cached_world(cur_map, cur_csum);
            reset_client_runtime(!sp_game_active, clear_world);
            scene_time = (cl_time_sec >= 0.0) ? cl_time_sec : 0.0;
            if (runtime)
                rd_runtime_rebase_empty(runtime, scene_time);
        } else if (cl_time_sec > scene_time) {
            scene_time = cl_time_sec;
        }
    } else {
        scene_time = (cl_time_sec >= 0.0) ? cl_time_sec : 0.0;
    }
    if (!ensure_runtime()) {
        renderer->Clear();
        return;
    }
    if (clip_mode != clips_wanted() || plane_budget != planes_wanted() || brush_error != error_wanted()) {
        destroy_runtime();
        if (!ensure_runtime()) {
            renderer->Clear();
            return;
        }
    }
    configure_runtime();
    if (sp_game_active && game) {
        uint32_t i = 0;
        while (i < sp_pending_count) {
            uint32_t slot = sp_pending_slots[i];
            rd_entity_key cur;
            if (!game->IdentityAt(slot, sp_game_tick, &cur) || !rd_key_equal(&cur, &sp_pending[slot].key)) {
                rd_entity_key old_key = sp_pending[slot].key;
                sp_pending_clear_slot(slot);
                rd_runtime_remove(runtime, &old_key);
                continue;
            }
            ++i;
        }
    }
    if (scene_serial == UINT32_MAX)
        scene_serial = 0;
    ++scene_serial;

    sync_inline_models();

    {
        const char *perf_str = cl_ragdoll_perf_log ? HOST_CVAR_STR(cl_ragdoll_perf_log) : "";
        char perf_chk[512];
        int perf_on = perf_val_enabled(perf_str) && perf_resolve_path(perf_str, perf_chk);
        if (perf_was_enabled && (!perf_on || strcmp(perf_last_val, perf_str) != 0)) {
            if (perf_count > 0u)
                perf_log_flush(perf_last_val, 0);
        }
        if (perf_on) {
            uint64_t q0, q1;
            double qfreq = rd_perf_ticks_freq();
            if (!perf_was_enabled || strcmp(perf_last_val, perf_str) != 0)
                snprintf(perf_last_val, sizeof perf_last_val, "%s", perf_str);
            perf_was_enabled = 1;
            q0 = rd_perf_now_ticks();
            advanced = rd_runtime_frame(runtime, scene_time, scene_serial);
            q1 = rd_perf_now_ticks();
            if (advanced && qfreq > 0.0) {
                unsigned int fsteps = 0u, fsub = 0u;
                int fskip = 0;
                rd_runtime_last_step_info(runtime, &fsteps, &fsub, &fskip);
                if (fsteps > 0u || fskip) {
                    uint32_t sim = 0u, frz = 0u;
                    double frame_us = (double)(q1 - q0) * 1e6 / qfreq;
                    double step_us = (fsteps > 0u) ? (frame_us / (double)fsteps) : frame_us;
                    uint32_t substeps = (fsteps > 0u) ? (uint32_t)((fsub + fsteps / 2u) / fsteps) : 0u;
                    rd_runtime_population(runtime, &sim, &frz);
                    perf_log_record(scene_time, sim, frz, rd_runtime_movers(runtime), step_us, substeps);
                }
            }
        } else {
            perf_was_enabled = 0;
            perf_last_val[0] = 0;
            advanced = rd_runtime_frame(runtime, scene_time, scene_serial);
        }
    }
    if (!advanced) {
        runtime_failed = 1;
        renderer->Clear();
        HOST_PRINTF("cl_ragdoll: simulation failed; retaining original rendering\n");
        return;
    }

    if (debug_enabled() && scene_time >= next_debug_report) {
        rd_physics_stats stats;
        rd_runtime_impulse_stats imp;
        uint32_t actors = 0, sim = 0, frz = 0;
        memset(&stats, 0, sizeof stats);
        memset(&imp, 0, sizeof imp);
        rd_runtime_stats(runtime, &stats, &actors, NULL);
        rd_runtime_population(runtime, &sim, &frz);
        rd_runtime_impulses(runtime, &imp);
        HOST_PRINTF("cl_ragdoll: sp=%d actors=%u (sim=%u frz=%u) movers=%u lethal_hits=%u shots=%u hits=%u misses=%u last=%.3f max_speed=%.3f\n",
            sp_game_active, actors, sim, frz, rd_runtime_movers(runtime), imp.lethal, imp.queued, imp.applied, imp.missed, imp.last_impulse, stats.max_speed);
        next_debug_report = scene_time + 5.0;
    }

    if (!ensure_bindings(count)) {
        renderer->Clear();
        return;
    }

    memset(&frame, 0, sizeof frame);
    frame.version = RD_BRIDGE_VERSION;
    frame.bytes = sizeof frame;
    frame.epoch = epoch;
    frame.count = (uint32_t)count;
    frame.stride = (uint32_t)g_host.entity_stride;
    frame.entities = entities;
    frame.bindings = bindings;
    frame.services = &render_services.base;
    if (!renderer->BindFrame(&frame))
        renderer->Clear();
}

void rd_joy_muzzleflash(int entnum, const float origin[3], const float angles[3], int weapon, int silenced, int origin_is_eye)
{
    int is_melee;
    if (!wanted() || !mp_tracker_ready)
        return;
    /* Ignore non-weapon status flashes and projectile/flame weapons (explosions use rd_joy_explosion). */
    if (weapon == MZ_LOGIN || weapon == MZ_LOGOUT || weapon == MZ_RESPAWN || weapon == MZ_ITEMRESPAWN ||
        weapon == MZ_ROCKET || weapon == MZ_GRENADE || weapon == RD_MP_WEAPON_FLAMETHROWER)
        return;
    is_melee = (weapon == MZ_BLACKJACK_SWING || weapon == MZ_BLACKJACK_HIT ||
        weapon == MZ_CROWBAR_SWING || weapon == MZ_CROWBAR_HIT);
    rd_mp_record_muzzle_ex(&mp_tracker, entnum, origin, angles, weapon, silenced,
        origin_is_eye, is_melee, g_host.client_time_sec());
}

void rd_joy_bullet_impact(int te_type, const float pos[3], const float dir[3], int has_dir)
{
    double fallback_kick = 2.0;
    if (!wanted() || !runtime || !mp_tracker_ready || sp_game_active)
        return;
    if (te_type == TE_SHOTGUN)
        fallback_kick = 50.0;
    else if (te_type == TE_IMPACT_CONCUSSION)
        fallback_kick = 2.0;
    rd_mp_queue_bullet_impact(&mp_tracker, te_type, pos, dir, has_dir, fallback_kick, g_host.client_time_sec());
}

static int joy_explosion_los(void *ctx, const float start[3], const float end[3])
{
    static const float mins[3] = {0.0f, 0.0f, 0.0f};
    float endpos[3];
    float frac = 0.0f;
    int startsolid;
    (void)ctx;
    startsolid = g_host.cm_box_trace(start, end, mins, mins, 0, MASK_SOLID, &frac, endpos);
    return !startsolid && frac >= 0.99f;
}

static const rd_runtime_asset *joy_find_asset_any_rig(const char *const names[3], uint32_t *out_rig)
{
    static const uint32_t rigs[7] = {
        RD_RIG_THUG, RD_RIG_RUNT, RD_RIG_FEMALE,
        RD_RIG_VIP_STOCK, RD_RIG_VIP_GMAN, RD_RIG_FROSTY, RD_RIG_HOMER
    };
    uint32_t i;
    if (out_rig)
        *out_rig = 0u;
    if (!runtime || !names || !names[0] || !names[1] || !names[2])
        return NULL;
    for (i = 0u; i < 7u; ++i) {
        const rd_runtime_asset *a = rd_runtime_find_model_tuple(runtime, NULL, rigs[i], names);
        if (a) {
            if (out_rig)
                *out_rig = rigs[i];
            return a;
        }
    }
    return NULL;
}

int rd_joy_should_defer_gibs(void)
{
    void *nogib;
    if (!wanted() || !runtime || !mp_tracker_ready || sp_game_active)
        return 0;
    nogib = find_tune_cvar("cl_ragdoll_nogib");
    return (nogib && HOST_CVAR_FLOAT(nogib) != 0.0f) ? 1 : 0;
}

void rd_joy_queue_gib(const float pos[3], const float dir[3], int cnt, int k, int r, float w)
{
    rd_pending_gib *pg;
    if (!pos || pending_gib_count >= RD_PENDING_GIB_CAP)
        return;
    pg = &pending_gibs[pending_gib_count++];
    memset(pg, 0, sizeof *pg);
    pg->valid = 1;
    memcpy(pg->pos, pos, sizeof pg->pos);
    if (dir)
        memcpy(pg->dir, dir, sizeof pg->dir);
    pg->cnt = cnt;
    pg->k = k;
    pg->r = r;
    pg->w = w;
    pg->time = g_host.client_time_sec();
}

static void flush_pending_gibs(double now)
{
    uint32_t gi;
    void *nogib = find_tune_cvar("cl_ragdoll_nogib");
    if (!nogib || HOST_CVAR_FLOAT(nogib) == 0.0f || !runtime || !mp_tracker_ready) {
        pending_gib_count = 0u;
        return;
    }

    for (gi = 0u; gi < pending_gib_count; ++gi) {
        const rd_pending_gib *pg = &pending_gibs[gi];
        const rd_mp_recent_hit *best_exp = NULL;
        float best_exp_dist = 1e30f;
        const rd_mp_slot_state *best_alive = NULL;
        float best_alive_dist = 72.0f;
        uint32_t best_alive_slot = 0u;
        const rd_mp_slot_state *best_corpse = NULL;
        float best_corpse_dist = 96.0f;
        uint32_t k;
        int handled = 0;

        if (!pg->valid)
            continue;

        for (k = 0u; k < RD_MP_RECENT_HIT_CAP; ++k) {
            const rd_mp_recent_hit *rh = &mp_tracker.recent_hits[k];
            float dx, dy, dz, d;
            if (!rh->valid || !rh->radial || fabs(now - rh->time) > 0.25)
                continue;
            dx = rh->point[0] - pg->pos[0];
            dy = rh->point[1] - pg->pos[1];
            dz = rh->point[2] - pg->pos[2];
            d = sqrtf(dx * dx + dy * dy + dz * dz);
            if (d <= rh->radius + 64.0f && d < best_exp_dist) {
                best_exp_dist = d;
                best_exp = rh;
            }
        }

        for (k = 1u; k < mp_tracker.slot_capacity; ++k) {
            const rd_mp_slot_state *s = &mp_tracker.slots[k];
            if (!s->active)
                continue;
            if (s->has_alive_state && !s->has_actor && fabs(now - s->alive_time) <= 0.5) {
                float dx = s->alive_origin[0] - pg->pos[0];
                float dy = s->alive_origin[1] - pg->pos[1];
                float dz = s->alive_origin[2] - pg->pos[2];
                float d = sqrtf(dx * dx + dy * dy + dz * dz);
                if (d < best_alive_dist) {
                    best_alive_dist = d;
                    best_alive = s;
                    best_alive_slot = k;
                }
            }
            if (s->has_actor && !s->is_player && !s->sinking) {
                float dx = s->origin[0] - pg->pos[0];
                float dy = s->origin[1] - pg->pos[1];
                float dz = s->origin[2] - pg->pos[2];
                float d = sqrtf(dx * dx + dy * dy + dz * dz);
                if (d < best_corpse_dist) {
                    best_corpse_dist = d;
                    best_corpse = s;
                }
            }
        }

        if (best_exp && best_alive && best_alive->alive_model_names[0][0]) {
            uint32_t rig = 0u, m;
            int already = 0;
            for (m = 0u; m < RD_SYNTH_CORPSE_CAP; ++m) {
                if (synth_corpses[m].active && synth_corpses[m].orig_slot == best_alive_slot &&
                    fabs(now - synth_corpses[m].birth_time) <= 0.35) {
                    already = 1;
                    break;
                }
            }
            if (already) {
                handled = 1;
            } else {
                const char *mnames[3] = {
                    best_alive->alive_model_names[0],
                    best_alive->alive_model_names[1],
                    best_alive->alive_model_names[2]
                };
                const rd_runtime_asset *asset = joy_find_asset_any_rig(mnames, &rig);
                if (asset && asset->clip_count > 0u) {
                    int slot_free = -1, oldest = 0;
                    for (m = 0u; m < RD_SYNTH_CORPSE_CAP; ++m) {
                    if (!synth_corpses[m].active) {
                        slot_free = (int)m;
                        break;
                    }
                    if (synth_corpses[m].birth_time < synth_corpses[oldest].birth_time)
                        oldest = (int)m;
                }
                if (slot_free < 0) {
                    rd_mp_unregister_ext_corpse(&mp_tracker, &synth_corpses[oldest].key);
                    rd_runtime_remove(runtime, &synth_corpses[oldest].key);
                    slot_free = oldest;
                }
                {
                    rd_synth_corpse *sc = &synth_corpses[slot_free];
                    rd_death_event ev_open;
                    rd_corpse_geometry geom;
                    float radii[2] = {0.0f, 0.0f};
                    uint32_t cur_inv[3] = {0u, 0u, 0u}, new_inv[3] = {0u, 0u, 0u};
                    float gpts[5][3], gdirs[5][3];
                    int rmask = 0, removed = 0;
                    float dvec[3], vxy_len, tick_sec;
                    double falloff, eff_kick;
                    int ax, cidx = best_alive->alive_skinnum & 0xff;

                    memset(sc, 0, sizeof *sc);
                    sc->active = 1;
                    sc->orig_slot = best_alive_slot;
                    sc->rig = rig;
                    {
                        const rd_runtime_clip *chosen = &asset->clips[0];
                        const rd_runtime_clip *cands[16];
                        uint32_t ncands = 0u, ci;
                        for (ci = 0u; ci < asset->clip_count && ncands < 16u; ++ci) {
                            const rd_runtime_clip *c = &asset->clips[ci];
                            if (c->last_frame <= c->first_frame)
                                continue;
                            if (ncands > 0u && c->first_frame > cands[ncands - 1u]->last_frame + 4u)
                                break;
                            cands[ncands++] = c;
                        }
                        if (ncands > 0u)
                            chosen = cands[synth_gen % ncands];
                        sc->clip = chosen->id;
                        sc->first_frame = (int)chosen->first_frame;
                        sc->last_frame = (int)chosen->last_frame;
                        sc->frame = sc->first_frame;
                        sc->prev_frame = sc->first_frame;
                    }
                    sc->birth_tick = (g_host.client_serverframe() > 0) ? (uint32_t)g_host.client_serverframe()
                        : (mp_tracker.server_tick > 0u ? mp_tracker.server_tick : 1u);
                    sc->last_scheduled_tick = sc->birth_tick;
                    sc->skinnum = best_alive->alive_skinnum;
                    sc->ci_idx = (cidx >= 0 && cidx < MAX_CLIENTS) ? cidx : 0;
                    sc->key.epoch = epoch;
                    sc->key.slot = (uint32_t)(RD_ENTITY_CAPACITY - RD_SYNTH_CORPSE_CAP + (uint32_t)slot_free);
                    sc->key.generation = ++synth_gen;
                    sc->scale = best_alive->alive_scale;
                    if (best_alive_slot < RD_ENTITY_CAPACITY && slot_lighting[best_alive_slot].valid) {
                        sc->has_lighting = 1;
                        sc->lighting_bytes = slot_lighting[best_alive_slot].lighting_bytes;
                        memcpy(sc->lighting_blob, slot_lighting[best_alive_slot].lighting_blob, sc->lighting_bytes);
                        sc->renderfx2 = slot_lighting[best_alive_slot].renderfx2;
                        sc->flags = slot_lighting[best_alive_slot].flags;
                    }
                    sc->birth_time = now;
                    tick_sec = (float)rd_mp_tick_interval(&mp_tracker);
                    if (tick_sec < 0.005f || tick_sec > 0.25f)
                        tick_sec = 0.1f;
                    for (ax = 0; ax < 3; ++ax) {
                        sc->origin[ax] = best_alive->alive_origin[ax];
                        sc->death_origin[ax] = best_alive->alive_origin[ax];
                        sc->pre_velocity[ax] = best_alive->alive_velocity[ax];
                        sc->angles[ax] = best_alive->alive_angles[ax];
                        snprintf(sc->model_names[ax], sizeof sc->model_names[ax], "%s", mnames[ax]);
                    }
                    vxy_len = (float)sqrt((double)sc->pre_velocity[0] * (double)sc->pre_velocity[0] +
                        (double)sc->pre_velocity[1] * (double)sc->pre_velocity[1]);
                    if (vxy_len > 600.0f) {
                        float vscale = 600.0f / vxy_len;
                        sc->pre_velocity[0] *= vscale;
                        sc->pre_velocity[1] *= vscale;
                    }
                    if (sc->pre_velocity[2] > 400.0f) sc->pre_velocity[2] = 400.0f;
                    if (sc->pre_velocity[2] < -400.0f) sc->pre_velocity[2] = -400.0f;
                    for (ax = 0; ax < 3; ++ax)
                        sc->prev_origin[ax] = sc->origin[ax] - sc->pre_velocity[ax] * tick_sec;

                    memset(&ev_open, 0, sizeof ev_open);
                    ev_open.version = RD_BRIDGE_VERSION;
                    ev_open.bytes = sizeof ev_open;
                    ev_open.kind = RD_EVENT_DEATH;
                    ev_open.key = sc->key;
                    ev_open.rig = sc->rig;
                    ev_open.clip = sc->clip;
                    ev_open.scale = sc->scale;
                    memcpy(ev_open.origin, sc->origin, sizeof ev_open.origin);
                    memcpy(ev_open.angles, sc->angles, sizeof ev_open.angles);
                    joy_blast_radii_cb(NULL, best_exp->weapon, radii);
                    if ((radii[0] > 0.0f || radii[1] > 0.0f) &&
                        rd_runtime_opening_geometry(runtime, &ev_open, mnames, sc->frame, &geom)) {
                        removed = rd_mp_compute_blast_dismember(&geom, best_exp->point, radii[0], radii[1],
                            joy_explosion_los, NULL, cur_inv, new_inv, &rmask, gpts, gdirs);
                        memcpy(sc->invisible_objects, new_inv, sizeof sc->invisible_objects);
                    }

                    rd_mp_compute_blast_dir(sc->origin, sc->angles, best_exp->point, dvec);
                    falloff = (best_exp_dist < 36.0f) ? 1.0 : (1.0 - (double)best_exp_dist / (double)best_exp->radius);
                    if (falloff < 0.1)
                        falloff = 0.1;
                    eff_kick = best_exp->kick * falloff;
                    sc->impact_valid = 1;
                    sc->impact_kick = (float)eff_kick;
                    sc->impact_kickscale = best_exp->kickscale;
                    sc->impact_verticalscale = best_exp->verticalscale;
                    memcpy(sc->impact_point, best_exp->point, sizeof sc->impact_point);
                    memcpy(sc->impact_direction, dvec, sizeof sc->impact_direction);
                    for (ax = 0; ax < 3; ++ax) {
                        sc->impact_delta[ax] = dvec[ax] * (float)(2.5 * eff_kick);
                        sc->velocity[ax] = sc->pre_velocity[ax] + sc->impact_delta[ax];
                    }
                    rd_mp_register_ext_corpse(&mp_tracker, &sc->key, sc->invisible_objects);

                    if (removed > 0) {
                        int limb_gibs = removed * 3;
                        if (pg->cnt > 0 && limb_gibs > pg->cnt)
                            limb_gibs = pg->cnt;
                        g_host.spawn_local_gibs(pg->pos, pg->dir, limb_gibs, pg->k, pg->r, pg->w);
                    }
                    handled = 1;
                }
            }
            }
        } else if (best_corpse) {
            uint32_t m;
            for (m = 0u; m < RD_SYNTH_CORPSE_CAP; ++m) {
                if (!gibbed_corpse_marks[m].active || rd_key_equal(&gibbed_corpse_marks[m].key, &best_corpse->key)) {
                    gibbed_corpse_marks[m].active = 1;
                    gibbed_corpse_marks[m].key = best_corpse->key;
                    gibbed_corpse_marks[m].mark_time = now;
                    break;
                }
            }
            handled = 1;
        }

        if (!handled)
            g_host.spawn_local_gibs(pg->pos, pg->dir, pg->cnt, pg->k, pg->r, pg->w);
    }
    pending_gib_count = 0u;
}

void rd_joy_flush_impacts(void)
{
    uint32_t i;
    double now = g_host.client_time_sec();
    int local_ent = g_host.client_playernum ? (g_host.client_playernum() + 1) : 1;
    int max_edicts = g_host.client_max_edicts ? g_host.client_max_edicts() : 1024;
    if (!wanted() || !runtime || !mp_tracker_ready || sp_game_active) {
        pending_gib_count = 0u;
        return;
    }
    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        const rd_mp_muzzle *m = &mp_tracker.muzzles[i];
        int entnum;
        float org[3], ang[3];
        if (!m->valid || m->packet_seq != mp_tracker.packet_seq)
            continue;
        entnum = m->entnum;
        if (entnum == local_ent && m->origin_is_eye) {
            /* Synchronize local-player muzzle ORIGIN to the exact server-tick pose so
             * live client prediction cannot overshoot same-packet impacts, while PRESERVING
             * the exact cl.viewangles aim direction (server ent->s.angles[PITCH] is quantized
             * to 15-degree steps in p_view.c, which breaks looking down at lying corpses!). */
            if (g_host.client_get_live_entity && g_host.client_get_live_entity(entnum, org, ang)) {
                float dx = org[0] - m->origin[0], dy = org[1] - m->origin[1], dz = (org[2] + 22.0f) - m->origin[2];
                if (dx * dx + dy * dy + dz * dz < 256.0f * 256.0f) {
                    float eye_dz = m->origin[2] - org[2];
                    if (eye_dz < -4.0f || eye_dz > 28.0f)
                        eye_dz = 22.0f;
                    org[2] += eye_dz;
                    rd_mp_refresh_muzzle_origin(&mp_tracker, entnum, org);
                }
            } else if (g_host.client_pmove_origin) {
                g_host.client_pmove_origin(org);
                if (fabsf(org[0]) < 4094.0f && fabsf(org[1]) < 4094.0f && fabsf(org[2]) < 4094.0f) {
                    float dx = org[0] - m->origin[0], dy = org[1] - m->origin[1], dz = (org[2] + 22.0f) - m->origin[2];
                    if (dx * dx + dy * dy + dz * dz < 256.0f * 256.0f) {
                        float eye_dz = m->origin[2] - org[2];
                        if (eye_dz < -4.0f || eye_dz > 28.0f)
                            eye_dz = 22.0f;
                        org[2] += eye_dz;
                        rd_mp_refresh_muzzle_origin(&mp_tracker, entnum, org);
                    }
                }
            }
        } else if (m->weapon > RD_MP_WEAPON_NPC_BASE) {
            /* Reject kpded2/kpxded2 out-of-PVS sound-proxy slots (> MAX_CLIENTS, e.g. 2043..2047)
             * and entities missing from this snapshot whose stale/zero angles produce fake (+1,0,0) rays. */
            if (entnum < 1 || entnum > MAX_CLIENTS || entnum >= max_edicts ||
                !g_host.client_get_live_entity || !g_host.client_get_live_entity(entnum, org, ang)) {
                rd_mp_invalidate_muzzle(&mp_tracker, entnum);
            } else {
                ang[0] *= 3.0f;
                rd_mp_refresh_muzzle(&mp_tracker, entnum, org, ang);
            }
        } else if (entnum >= 1 && entnum < max_edicts &&
                   g_host.client_get_live_entity && g_host.client_get_live_entity(entnum, org, ang)) {
            ang[0] *= 3.0f;
            rd_mp_refresh_muzzle(&mp_tracker, entnum, org, ang);
        }
    }
    rd_mp_flush_impacts(&mp_tracker, runtime, now);
    flush_pending_gibs(now);
}

void rd_joy_explosion(int te_type, const float pos[3], int raw_cnt)
{
    float radius = 180.0f;
    double base_kick = 120.0;
    int weapon = MZ_ROCKET;
    if (!wanted() || !runtime || !mp_tracker_ready || sp_game_active)
        return;
    if (te_type == TE_CONCUSSION_EXPLOSION_BIG ||
        te_type == TE_GRENADE_EXPLOSION || te_type == TE_GRENADE_EXPLOSION_WATER ||
        te_type == TE_EXPLOSION2 ||
        ((te_type == TE_CONCUSSION_EXPLOSION || te_type == TE_CONCUSSION_EXPLOSION_WATER) && raw_cnt >= 100)) {
        weapon = MZ_GRENADE;
        radius = 360.0f;
        base_kick = (raw_cnt >= 100) ? (double)raw_cnt : 240.0;
    } else if (raw_cnt > 0 && raw_cnt < 100) {
        weapon = MZ_ROCKET;
        radius = 180.0f;
        base_kick = (raw_cnt >= 40) ? 120.0 : (double)raw_cnt * 2.0;
    }
    rd_mp_explosion_ex(&mp_tracker, runtime, weapon, pos, radius, base_kick, joy_explosion_los, NULL, g_host.client_time_sec());
}

static float dist2_3f(const float a[3], const float b[3])
{
    float dx = a[0] - b[0];
    float dy = a[1] - b[1];
    float dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz;
}

static float dist2_3f_clamp_aware(const float a[3], const float ref[3])
{
    float dx = a[0] - ref[0];
    float dy = a[1] - ref[1];
    float dz = a[2] - ref[2];
    if ((ref[0] >= 4094.0f && a[0] >= 4094.0f) || (ref[0] <= -4094.0f && a[0] <= -4094.0f))
        dx = 0.0f;
    if ((ref[1] >= 4094.0f && a[1] >= 4094.0f) || (ref[1] <= -4094.0f && a[1] <= -4094.0f))
        dy = 0.0f;
    if ((ref[2] >= 4094.0f && a[2] >= 4094.0f) || (ref[2] <= -4094.0f && a[2] <= -4094.0f))
        dz = 0.0f;
    return dx * dx + dy * dy + dz * dz;
}

static void nudge_camera_anchor(float pos[3], const float death_ref[3])
{
    static const float cam_mins[3] = {-8.0f, -8.0f, -8.0f};
    static const float cam_maxs[3] = { 8.0f,  8.0f,  8.0f};
    static const float pt[3] = {0.0f, 0.0f, 0.0f};
    static const float dirs8[8][2] = {
        { 1.0f,  0.0f}, {-1.0f,  0.0f}, { 0.0f,  1.0f}, { 0.0f, -1.0f},
        { 0.70710678f,  0.70710678f}, {-0.70710678f,  0.70710678f},
        { 0.70710678f, -0.70710678f}, {-0.70710678f, -0.70710678f}
    };
    static const float vert_only[5] = {4.0f, 8.0f, 12.0f, -4.0f, -8.0f};
    static const float radii[5] = {4.0f, 8.0f, 12.0f, 16.0f, 20.0f};
    static const float dzs[4] = {0.0f, 4.0f, 8.0f, -4.0f};
    float probe[3], ep[3], frac = 1.0f;
    int best_los = -1;
    float best_cost2 = 1e30f;
    float best_delta[3] = {0.0f, 0.0f, 0.0f};
    unsigned int ri, di, zi;

    if (!g_host.cm_box_trace)
        return;

    probe[0] = pos[0];
    probe[1] = pos[1];
    probe[2] = pos[2] + 10.0f;
    if (!g_host.cm_box_trace(probe, probe, cam_mins, cam_maxs, 0, RD_CAM_PROBE_MASK, &frac, ep))
        return;

#define TRY_NUDGE(DX, DY, DZ) \
    do { \
        float cand[3], nep[3], nfrac = 1.0f; \
        float cost2 = (DX) * (DX) + (DY) * (DY) + (DZ) * (DZ); \
        cand[0] = probe[0] + (DX); \
        cand[1] = probe[1] + (DY); \
        cand[2] = probe[2] + (DZ); \
        if (!g_host.cm_box_trace(cand, cand, cam_mins, cam_maxs, 0, RD_CAM_PROBE_MASK, &nfrac, nep)) { \
            float lfrac = 1.0f, lep[3]; \
            int lss = g_host.cm_box_trace(cand, pos, pt, pt, 0, MASK_SOLID, &lfrac, lep); \
            int has_los = (!lss && lfrac >= 0.99f) ? 1 : 0; \
            if (has_los > best_los || (has_los == best_los && cost2 < best_cost2)) { \
                best_los = has_los; \
                best_cost2 = cost2; \
                best_delta[0] = (DX); \
                best_delta[1] = (DY); \
                best_delta[2] = (DZ); \
            } \
        } \
    } while (0)

    for (zi = 0; zi < 5u; ++zi)
        TRY_NUDGE(0.0f, 0.0f, vert_only[zi]);

    for (ri = 0; ri < 5u; ++ri) {
        for (zi = 0; zi < 4u; ++zi) {
            for (di = 0; di < 8u; ++di) {
                TRY_NUDGE(dirs8[di][0] * radii[ri], dirs8[di][1] * radii[ri], dzs[zi]);
            }
        }
    }

    if (death_ref) {
        float vx = death_ref[0] - probe[0];
        float vy = death_ref[1] - probe[1];
        float vz = death_ref[2] - probe[2];
        float vlen = sqrtf(vx * vx + vy * vy + vz * vz);
        if (vlen > 1.0f) {
            float max_step = (vlen < 24.0f) ? vlen : 24.0f;
            float inv = 1.0f / vlen;
            for (ri = 1u; ri <= 4u; ++ri) {
                float s = max_step * ((float)ri * 0.25f) * inv;
                TRY_NUDGE(vx * s, vy * s, vz * s);
                TRY_NUDGE(vx * s, vy * s, vz * s + 8.0f);
            }
        }
    }
#undef TRY_NUDGE

    if (best_los >= 0) {
        pos[0] += best_delta[0];
        pos[1] += best_delta[1];
        pos[2] += best_delta[2];
    }
}

int rd_joy_actor_position(uint32_t entnum, float out_pos[3])
{
    uint32_t i;
    int found = 0;
    int is_local = 0;
    int own_far_found = 0;
    float own_far_pos[3] = {0.0f, 0.0f, 0.0f};
    double best_time = -1e30;
    int best_tier = -1;
    float best_dist2 = 1e30f;
    float best_pos[3] = {0.0f, 0.0f, 0.0f};
    float death_ref[3];
    const float own_gate_d2 = 256.0f * 256.0f;

    if (!wanted() || !runtime || runtime_failed || !out_pos)
        return 0;
    if (sp_game_active) {
        if (entnum < RD_ENTITY_CAPACITY && sp_pending_active[entnum] &&
            sp_pending[entnum].kind == RD_EVENT_DEATH &&
            rd_runtime_torso_origin(runtime, &sp_pending[entnum].key, out_pos)) {
            nudge_camera_anchor(out_pos, NULL);
            return 1;
        }
        return 0;
    }
    if (!mp_tracker_ready)
        return 0;

    g_host.client_pmove_origin(death_ref);
    is_local = (!g_host.client_playernum || entnum == (uint32_t)(g_host.client_playernum() + 1)) ? 1 : 0;

#define TRY_CAND(KEY_PTR, BIRTH_T, TIER, ORG_A, ORG_B) \
    do { \
        float cand_pos[3]; \
        if (rd_runtime_torso_origin(runtime, (KEY_PTR), cand_pos)) { \
            float d2 = dist2_3f_clamp_aware(cand_pos, death_ref); \
            float gate_d2 = d2; \
            if ((ORG_A) != NULL) { \
                float da = dist2_3f_clamp_aware((ORG_A), death_ref); \
                if (da < gate_d2) gate_d2 = da; \
            } \
            if ((ORG_B) != NULL) { \
                float db = dist2_3f_clamp_aware((ORG_B), death_ref); \
                if (db < gate_d2) gate_d2 = db; \
            } \
            if (!is_local || gate_d2 <= own_gate_d2) { \
                double dt = (BIRTH_T) - best_time; \
                int take = !found || (dt > 0.02) || \
                    (dt >= -0.02 && ((TIER) > best_tier || ((TIER) == best_tier && d2 < best_dist2))); \
                if (take) { \
                    found = 1; \
                    best_time = (BIRTH_T); \
                    best_tier = (TIER); \
                    best_dist2 = d2; \
                    best_pos[0] = cand_pos[0]; \
                    best_pos[1] = cand_pos[1]; \
                    best_pos[2] = cand_pos[2]; \
                } \
            } \
        } \
    } while (0)

    if (entnum < mp_tracker.slot_capacity && mp_tracker.slots[entnum].active &&
        mp_tracker.slots[entnum].has_actor) {
        const rd_mp_slot_state *self_s = &mp_tracker.slots[entnum];
        TRY_CAND(&self_s->key, self_s->birth_time, 2, self_s->origin, self_s->death_origin);
        if (!found && is_local && rd_runtime_torso_origin(runtime, &self_s->key, own_far_pos))
            own_far_found = 1;
    }
    if (entnum >= 1u) {
        int skin = (int)(entnum - 1u);
        for (i = 0; i < mp_tracker.slot_capacity; ++i) {
            const rd_mp_slot_state *s = &mp_tracker.slots[i];
            if (!s->active || !s->has_actor || s->is_player || s->modelindex != 255)
                continue;
            if ((s->skinnum & 0xff) == skin)
                TRY_CAND(&s->key, s->birth_time, 1, s->origin, s->death_origin);
        }
        for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
            const rd_mp_detached *d = &mp_tracker.detached[i];
            if (!d->active || d->skinnum != skin)
                continue;
            TRY_CAND(&d->key, d->birth_time, 1, d->death_origin, d->last_dead_origin);
        }
        for (i = 0; i < RD_SYNTH_CORPSE_CAP; ++i) {
            const rd_synth_corpse *sc = &synth_corpses[i];
            if (!sc->active || sc->retiring || sc->ci_idx != skin)
                continue;
            TRY_CAND(&sc->key, sc->birth_time, 2, sc->origin, sc->death_origin);
        }
    }
#undef TRY_CAND

    /* Spectator 3rd-person fallback: when chasing a dying player/bot whose server origin
     * anchors our pmove.origin (death_ref), track their live ragdoll torso across slots[],
     * detached[], and synth_corpses[] without hijacking a self-gibbed local player's cam. */
    if (!found) {
        double now = g_host.client_time_sec();
        int self_alive_or_gibbed = 0;

        if (entnum < mp_tracker.slot_capacity) {
            const rd_mp_slot_state *self_s = &mp_tracker.slots[entnum];
            if (self_s->active && self_s->seen_this_frame && !self_s->has_actor) {
                self_alive_or_gibbed = 1;
            } else if (self_s->has_alive_state) {
                double alive_age = now - self_s->alive_time;
                float self_d2 = dist2_3f(self_s->alive_origin, death_ref);
                if ((alive_age >= -0.25 && alive_age <= 1.0 && self_d2 <= 128.0f * 128.0f) ||
                    (alive_age >= -0.25 && alive_age <= 15.0 && self_d2 <= 72.0f * 72.0f)) {
                    self_alive_or_gibbed = 1;
                }
            }
        }

        if (!self_alive_or_gibbed) {
            const float max_anchor_d2 = 72.0f * 72.0f;
            const double max_age = 12.0;

#define TRY_SPEC_CAND(KEY_PTR, BIRTH_T, ANCHOR_D2, TIER) \
            do { \
                float cand_pos[3]; \
                float cand_ad2 = (ANCHOR_D2); \
                double cand_age = now - (BIRTH_T); \
                if (cand_ad2 <= max_anchor_d2 && cand_age >= -0.5 && cand_age <= max_age && \
                    rd_runtime_torso_origin(runtime, (KEY_PTR), cand_pos)) { \
                    double dt = (BIRTH_T) - best_time; \
                    int take = !found || (dt > 0.25) || \
                        (dt >= -0.25 && (cand_ad2 + 1.0f < best_dist2 || \
                            (cand_ad2 <= best_dist2 + 1.0f && (TIER) > best_tier))); \
                    if (take) { \
                        found = 1; \
                        best_time = (BIRTH_T); \
                        best_tier = (TIER); \
                        best_dist2 = cand_ad2; \
                        best_pos[0] = cand_pos[0]; \
                        best_pos[1] = cand_pos[1]; \
                        best_pos[2] = cand_pos[2]; \
                    } \
                } \
            } while (0)

            for (i = 0; i < mp_tracker.slot_capacity; ++i) {
                const rd_mp_slot_state *s = &mp_tracker.slots[i];
                float d0, d1, ad2;
                if (!s->active || !s->has_actor || s->modelindex != 255)
                    continue;
                d0 = dist2_3f(s->origin, death_ref);
                d1 = dist2_3f(s->death_origin, death_ref);
                ad2 = (d0 < d1) ? d0 : d1;
                TRY_SPEC_CAND(&s->key, s->birth_time, ad2, s->is_player ? 2 : 1);
            }
            for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
                const rd_mp_detached *d = &mp_tracker.detached[i];
                float d0, d1, ad2;
                if (!d->active)
                    continue;
                d0 = dist2_3f(d->death_origin, death_ref);
                d1 = dist2_3f(d->last_dead_origin, death_ref);
                ad2 = (d0 < d1) ? d0 : d1;
                TRY_SPEC_CAND(&d->key, d->birth_time, ad2, 1);
            }
            for (i = 0; i < RD_SYNTH_CORPSE_CAP; ++i) {
                const rd_synth_corpse *sc = &synth_corpses[i];
                float d0, d1, ad2;
                if (!sc->active || sc->retiring)
                    continue;
                d0 = dist2_3f(sc->origin, death_ref);
                d1 = dist2_3f(sc->death_origin, death_ref);
                ad2 = (d0 < d1) ? d0 : d1;
                TRY_SPEC_CAND(&sc->key, sc->birth_time, ad2, 2);
            }
#undef TRY_SPEC_CAND
        }
    }

    if (!found && own_far_found) {
        found = 1;
        best_pos[0] = own_far_pos[0];
        best_pos[1] = own_far_pos[1];
        best_pos[2] = own_far_pos[2];
    }
    if (!found)
        return 0;
    nudge_camera_anchor(best_pos, death_ref);
    out_pos[0] = best_pos[0];
    out_pos[1] = best_pos[1];
    out_pos[2] = best_pos[2];
    return 1;
}
