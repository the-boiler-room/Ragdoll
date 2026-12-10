#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kpx_ragdoll_plugin.h"

static int g_fails = 0;
static int g_saw_cl_ragdoll = 0;
static int g_saw_bullet_scale = 0;
static int g_saw_blast_scale = 0;
static int g_cmd_count = 0;

typedef struct {
    char name[64];
    char val[64];
    float fval;
    int modified;
} mock_cvar_t;

static mock_cvar_t g_cvars[256];
static int g_cvar_count = 0;

static void check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        g_fails++;
    }
}

static void mock_printf(const char *fmt, ...)
{
    (void)fmt;
}

static void *mock_cvar_get(const char *name, const char *val, int flags)
{
    int i;
    (void)flags;
    if (!name)
        return NULL;
    if (strcmp(name, "cl_ragdoll") == 0) g_saw_cl_ragdoll = 1;
    if (strcmp(name, "cl_ragdoll_bullet_impactscale") == 0) g_saw_bullet_scale = 1;
    if (strcmp(name, "cl_ragdoll_blast_impactscale") == 0) g_saw_blast_scale = 1;
    for (i = 0; i < g_cvar_count; ++i) {
        if (strcmp(g_cvars[i].name, name) == 0)
            return &g_cvars[i];
    }
    if (g_cvar_count >= 256)
        return NULL;
    {
        mock_cvar_t *c = &g_cvars[g_cvar_count++];
        snprintf(c->name, sizeof c->name, "%s", name);
        snprintf(c->val, sizeof c->val, "%s", val ? val : "");
        c->fval = val ? (float)atof(val) : 0.0f;
        c->modified = 1;
        return c;
    }
}

static void mock_cvar_set(const char *name, const char *val)
{
    mock_cvar_t *c = (mock_cvar_t *)mock_cvar_get(name, val, 0);
    if (c) {
        snprintf(c->val, sizeof c->val, "%s", val ? val : "");
        c->fval = val ? (float)atof(val) : 0.0f;
        c->modified = 1;
    }
}

static float mock_cvar_float(void *h) { return h ? ((mock_cvar_t *)h)->fval : 0.0f; }
static const char *mock_cvar_string(void *h) { return h ? ((mock_cvar_t *)h)->val : ""; }
static int mock_cvar_modified(void *h) { return h ? ((mock_cvar_t *)h)->modified : 0; }
static void mock_cvar_clear_modified(void *h) { if (h) ((mock_cvar_t *)h)->modified = 0; }
static float mock_cvar_var_value(const char *name)
{
    int i;
    for (i = 0; i < g_cvar_count; ++i) {
        if (strcmp(g_cvars[i].name, name) == 0)
            return g_cvars[i].fval;
    }
    return 0.0f;
}
static void mock_cmd_add(const char *name, void (*fn)(void)) { (void)name; (void)fn; g_cmd_count++; }
static int mock_cmd_argc(void) { return 1; }
static const char *mock_cmd_argv(int idx) { (void)idx; return ""; }
static int mock_fs_load(const char *path, void **buf) { (void)path; if (buf) *buf = NULL; return -1; }
static void mock_fs_free(void *buf) { (void)buf; }
static const char *mock_fs_gamedir(void) { return "main"; }
static int mock_client_active(void) { return 0; }
static int mock_server_game(void) { return 0; }
static double mock_time(void) { return 1.0; }
static int mock_sframe(void) { return 10; }
static float mock_lerp(void) { return 1.0f; }
static int mock_playernum(void) { return 0; }
static int mock_max_edicts(void) { return 1024; }
static int mock_max_models(void) { return 256; }
static int mock_cs_models(void) { return 32; }
static void mock_pmove_origin(float out[3]) { out[0] = out[1] = out[2] = 0.0f; }
static int mock_live_ent(int entnum, float o[3], float a[3]) { (void)entnum; (void)o; (void)a; return 0; }
static const char *mock_cs(int idx) { (void)idx; return ""; }
static int mock_team(void) { return 0; }
static int mock_num_inlines(void) { return 0; }
static int mock_point_contents(const float pt[3], int hn) { (void)pt; (void)hn; return 0; }
static int mock_box_trace(const float s[3], const float e[3], const float mn[3], const float mx[3],
    int hn, int m, float *frac, float ep[3])
{
    (void)s; (void)mn; (void)mx; (void)hn; (void)m;
    if (frac) *frac = 1.0f;
    if (ep && e) { ep[0] = e[0]; ep[1] = e[1]; ep[2] = e[2]; }
    return 0;
}
static int mock_enum_brushes(unsigned int mdl, kpx_ragdoll_brush_cb_t cb, void *user)
{
    (void)mdl; (void)cb; (void)user;
    return 0;
}
static void mock_gibs(const float p[3], const float d[3], int c, int k, int r, float w)
{
    (void)p; (void)d; (void)c; (void)k; (void)r; (void)w;
}
static int mock_add_synth(int ci, int pj, const float o[3], const float a[3], int f, int of, int ul,
    float sc, const void *ml, size_t lb, int hl, int r2, int bt, uint32_t inv)
{
    (void)ci; (void)pj; (void)o; (void)a; (void)f; (void)of; (void)ul;
    (void)sc; (void)ml; (void)lb; (void)hl; (void)r2; (void)bt; (void)inv;
    return -1;
}
static void mock_extract_pose(const void *ent, float o[3], float oo[3], float a[3],
    int *f, int *of, float *bl, float *sc)
{
    (void)ent;
    memset(o, 0, 12); memset(oo, 0, 12); memset(a, 0, 12);
    *f = 0; *of = 0; *bl = 0.0f; *sc = 0.0f;
}

int main(int argc, char **argv)
{
    const char *dll_path = (argc > 1 && argv[1][0]) ? argv[1] : "build-opt\\ragdoll.dll";
    HMODULE mod;
    kpx_ragdoll_get_api_fn get_api;
    kpx_ragdoll_host_t host;
    const kpx_ragdoll_plugin_t *api;

    mod = LoadLibraryA(dll_path);
    check(mod != NULL, "LoadLibraryA loads ragdoll.dll");
    if (!mod)
        return 1;

    get_api = (kpx_ragdoll_get_api_fn)GetProcAddress(mod, "KPX_GetRagdollPluginAPI");
    check(get_api != NULL, "KPX_GetRagdollPluginAPI export present");
    if (!get_api) {
        FreeLibrary(mod);
        return 1;
    }

    memset(&host, 0, sizeof host);
    host.abi_version = KPX_RAGDOLL_PLUGIN_ABI;
    host.struct_bytes = (uint32_t)sizeof host;
    host.entity_stride = 128u;
    host.com_printf = mock_printf;
    host.cvar_get = mock_cvar_get;
    host.cvar_set = mock_cvar_set;
    host.cvar_float = mock_cvar_float;
    host.cvar_string = mock_cvar_string;
    host.cvar_modified = mock_cvar_modified;
    host.cvar_clear_modified = mock_cvar_clear_modified;
    host.cvar_var_value = mock_cvar_var_value;
    host.cmd_add = mock_cmd_add;
    host.cmd_argc = mock_cmd_argc;
    host.cmd_argv = mock_cmd_argv;
    host.fs_load_file = mock_fs_load;
    host.fs_free_file = mock_fs_free;
    host.fs_gamedir = mock_fs_gamedir;
    host.client_is_active = mock_client_active;
    host.server_is_game = mock_server_game;
    host.client_time_sec = mock_time;
    host.client_serverframe = mock_sframe;
    host.client_lerpfrac = mock_lerp;
    host.client_playernum = mock_playernum;
    host.client_max_edicts = mock_max_edicts;
    host.client_max_models = mock_max_models;
    host.client_cs_models = mock_cs_models;
    host.client_pmove_origin = mock_pmove_origin;
    host.client_get_live_entity = mock_live_ent;
    host.client_configstring = mock_cs;
    host.client_is_team_game = mock_team;
    host.cm_num_inline_models = mock_num_inlines;
    host.cm_point_contents = mock_point_contents;
    host.cm_box_trace = mock_box_trace;
    host.cm_enum_model_brushes = mock_enum_brushes;
    host.spawn_local_gibs = mock_gibs;
    host.add_synthetic_part = mock_add_synth;
    host.extract_entity_pose = mock_extract_pose;

    check(get_api(NULL) == NULL, "rejects NULL host");
    api = get_api(&host);
    check(api != NULL, "valid host handshake succeeds");
    if (api) {
        check(api->abi_version == KPX_RAGDOLL_PLUGIN_ABI, "plugin ABI matches");
        check(api->struct_bytes >= sizeof *api, "plugin struct size valid");
        check(api->plugin_version != NULL && api->plugin_version[0] != 0, "plugin version non-empty");
        check(api->init != NULL && api->shutdown != NULL && api->before_render != NULL, "core callbacks present");

        api->init();
        check(g_saw_cl_ragdoll == 1, "init registered cl_ragdoll");
        check(g_saw_bullet_scale == 1, "init registered cl_ragdoll_bullet_impactscale");
        check(g_saw_blast_scale == 1, "init registered cl_ragdoll_blast_impactscale");
        check(g_cmd_count >= 7, "init registered tuning/status commands");

        api->begin_snapshot(10u, 1.0);
        api->end_snapshot();
        check(api->has_actor(1u) == 0, "has_actor returns 0 before any entity");
        api->disconnect();
        api->shutdown();
    }

    FreeLibrary(mod);
    if (g_fails == 0) {
        printf("ragdoll_plugin_test: ALL PASSED\n");
        return 0;
    }
    fprintf(stderr, "ragdoll_plugin_test: %d FAILURE(S)\n", g_fails);
    return 1;
}
