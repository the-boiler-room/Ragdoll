#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "kpx_ragdoll_plugin.h"
#include "rd_bridge.h"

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
static int g_client_active = 0;
static double g_now = 1.0;
static int g_sframe = 10;
static float g_pmove_origin[3] = {0.0f, 0.0f, 0.0f};

typedef struct {
    float origin[3];
    float oldorigin[3];
    float angles[3];
    int frame;
    int oldframe;
    float backlerp;
    float scale;
    int part_idx;
    unsigned char pad[128 - (3 + 3 + 3 + 5) * 4];
} mock_render_ent_t;

typedef struct {
    char name[128];
    unsigned char *raw;
    uint32_t bytes;
    uint32_t frame_size;
    uint32_t vcount;
    uint32_t fcount;
    uint32_t frames_off;
} mock_mdx_t;

static mock_render_ent_t g_render_ents[64];
static int g_render_ent_count = 0;
static mock_mdx_t g_mdx[3];
static int g_mdx_loaded = 0;
static float g_mesh_verts[2048][4];
static float g_mesh_norms[2048][3];

static int mock_client_active(void) { return g_client_active; }
static int mock_server_game(void) { return 0; }
static double mock_time(void) { return g_now; }
static int mock_sframe(void) { return g_sframe; }
static float mock_lerp(void) { return 1.0f; }
static int mock_playernum(void) { return 0; }
static int mock_max_edicts(void) { return 1024; }
static int mock_max_models(void) { return 256; }
static int mock_cs_models(void) { return 32; }
static void mock_pmove_origin(float out[3])
{
    out[0] = g_pmove_origin[0];
    out[1] = g_pmove_origin[1];
    out[2] = g_pmove_origin[2];
}
static int mock_live_ent(int entnum, float o[3], float a[3]) { (void)entnum; (void)o; (void)a; return 0; }
static const char *mock_cs(int idx) { (void)idx; return ""; }
static int mock_team(void) { return 0; }
static int mock_num_inlines(void) { return g_client_active ? 3 : 0; }

typedef struct {
    int active;
    uint32_t entnum;
    unsigned int model;
    int server_frame;
    double start_sec;
    double end_sec;
    float prev_origin[3];
    float prev_angles[3];
    float cur_origin[3];
    float cur_angles[3];
    int continuous;
} mock_inline_ent_t;

static mock_inline_ent_t g_mock_inlines[4];

static int mock_enum_inline_entities(kpx_ragdoll_inline_ent_cb_t cb, void *user)
{
    int i;
    if (!cb)
        return 0;
    for (i = 0; i < 4; ++i) {
        const mock_inline_ent_t *e = &g_mock_inlines[i];
        if (!e->active)
            continue;
        if (!cb(e->entnum, e->model, e->server_frame, e->start_sec, e->end_sec,
            e->prev_origin, e->prev_angles, e->cur_origin, e->cur_angles, e->continuous, user))
            return 0;
    }
    return 1;
}
static int mock_point_contents(const float pt[3], int hn)
{
    (void)hn;
    return (pt && pt[2] < 0.0f) ? 1 : 0;
}
static int mock_box_trace(const float s[3], const float e[3], const float mn[3], const float mx[3],
    int hn, int m, float *frac, float ep[3])
{
    float zmin;
    (void)mx; (void)hn; (void)m;
    zmin = mn ? mn[2] : 0.0f;
    if (s && e && e[2] + zmin < 0.0f && s[2] + zmin > 0.0f) {
        float t = (s[2] + zmin) / ((s[2] + zmin) - (e[2] + zmin));
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        if (frac) *frac = t;
        if (ep) {
            ep[0] = s[0] + (e[0] - s[0]) * t;
            ep[1] = s[1] + (e[1] - s[1]) * t;
            ep[2] = s[2] + (e[2] - s[2]) * t;
        }
        return 1;
    }
    if (frac) *frac = 1.0f;
    if (ep && e) { ep[0] = e[0]; ep[1] = e[1]; ep[2] = e[2]; }
    return 0;
}
static int mock_enum_brushes(unsigned int mdl, kpx_ragdoll_brush_cb_t cb, void *user)
{
    static const double floor_planes[24] = {
        1.0,  0.0,  0.0, 4096.0,
       -1.0,  0.0,  0.0, 4096.0,
        0.0,  1.0,  0.0, 4096.0,
        0.0, -1.0,  0.0, 4096.0,
        0.0,  0.0,  1.0,    0.0,
        0.0,  0.0, -1.0,   64.0
    };
    /* Solid platform / elevator brush (*1): 256x256x16 in model-local coords, top at z=0, bottom at z=-16. */
    static const double plat_planes[24] = {
        1.0,  0.0,  0.0, 128.0,
       -1.0,  0.0,  0.0, 128.0,
        0.0,  1.0,  0.0, 128.0,
        0.0, -1.0,  0.0, 128.0,
        0.0,  0.0,  1.0,   0.0,
        0.0,  0.0, -1.0,  16.0
    };
    if (!g_client_active || !cb)
        return 0;
    if (mdl == 0u) {
        cb(1, floor_planes, 6u, user);
        return 1;
    }
    if (mdl == 1u) {
        cb(1, plat_planes, 6u, user);
        return 1;
    }
    if (mdl == 2u) {
        /* CONTENTS_MIST (0x40) decorative brush: must NOT collide with ragdolls. */
        cb(0x40, plat_planes, 6u, user);
        return 1;
    }
    return 0;
}
static void mock_gibs(const float p[3], const float d[3], int c, int k, int r, float w)
{
    (void)p; (void)d; (void)c; (void)k; (void)r; (void)w;
}
static int mock_add_synth(int ci, int pj, const float o[3], const float a[3], int f, int of, int ul,
    float sc, const void *ml, size_t lb, int hl, int r2, int bt, uint32_t inv)
{
    mock_render_ent_t *e;
    (void)ci; (void)ul; (void)ml; (void)lb; (void)hl; (void)r2; (void)bt; (void)inv;
    if (g_render_ent_count >= 64)
        return -1;
    e = &g_render_ents[g_render_ent_count];
    memset(e, 0, sizeof *e);
    memcpy(e->origin, o, sizeof e->origin);
    memcpy(e->oldorigin, o, sizeof e->oldorigin);
    memcpy(e->angles, a, sizeof e->angles);
    e->frame = f;
    e->oldframe = of;
    e->backlerp = 0.0f;
    e->scale = sc;
    e->part_idx = (pj >= 0 && pj < 3) ? pj : 0;
    return g_render_ent_count++;
}
static void mock_extract_pose(const void *ent, float o[3], float oo[3], float a[3],
    int *f, int *of, float *bl, float *sc)
{
    const mock_render_ent_t *e = (const mock_render_ent_t *)ent;
    if (!e) {
        memset(o, 0, 12); memset(oo, 0, 12); memset(a, 0, 12);
        *f = 0; *of = 0; *bl = 0.0f; *sc = 0.0f;
        return;
    }
    memcpy(o, e->origin, 12);
    memcpy(oo, e->oldorigin, 12);
    memcpy(a, e->angles, 12);
    *f = e->frame;
    *of = e->oldframe;
    *bl = e->backlerp;
    *sc = e->scale;
}

static void mock_ren_clear(void) {}

static int sample_mock_mdx(const mock_mdx_t *m, int frame, float points[][4])
{
    const unsigned char *fp;
    const float *sc, *tr;
    const unsigned char *v;
    uint32_t i, j;
    if (!m || !m->raw || frame < 0 || (uint32_t)frame >= m->fcount || m->vcount > 2048u)
        return 0;
    fp = m->raw + m->frames_off + (size_t)frame * m->frame_size;
    sc = (const float *)fp;
    tr = (const float *)(fp + 12);
    v = fp + 40;
    for (i = 0u; i < m->vcount; ++i) {
        for (j = 0u; j < 3u; ++j)
            points[i][j] = (float)((double)v[i * 4u + j] * sc[j] + tr[j]);
        points[i][3] = 1.0f;
    }
    return 1;
}

static int mock_ren_bind_frame(const rd_scene_frame *frame)
{
    uint32_t i;
    if (!frame || !frame->entities || !frame->bindings || !frame->services || !frame->services->Mesh || !g_mdx_loaded)
        return 1;
    for (i = 0u; i < frame->count; ++i) {
        const rd_scene_binding *b = &frame->bindings[i];
        const mock_render_ent_t *e;
        int part;
        if (b->key.slot == 0u)
            continue;
        e = (const mock_render_ent_t *)((const unsigned char *)frame->entities + (size_t)i * (size_t)frame->stride);
        part = (e->part_idx >= 0 && e->part_idx < 3) ? e->part_idx : 0;
        if (sample_mock_mdx(&g_mdx[part], e->frame, g_mesh_verts)) {
            frame->services->Mesh(b, e, g_mdx[part].name, g_mdx[part].raw, g_mdx[part].bytes,
                g_mdx[part].vcount, g_mesh_verts, g_mesh_norms);
        }
    }
    return 1;
}

static int mock_ren_sample_mdx(const struct kp_ref_model_s *m, int f, uint32_t cap,
    float (*pts)[4], rd_mdx_sample *out)
{
    (void)m; (void)f; (void)cap; (void)pts; (void)out;
    return 0;
}

static const rd_renderer_api g_mock_renderer = {
    RD_BRIDGE_VERSION,
    (uint32_t)sizeof(rd_renderer_api),
    mock_ren_clear,
    mock_ren_bind_frame,
    mock_ren_sample_mdx
};

__declspec(dllexport) const rd_renderer_api *KP_RagdollRendererAPI(uint32_t version, uint32_t bytes)
{
    if (version != RD_BRIDGE_VERSION || bytes < sizeof g_mock_renderer)
        return NULL;
    return &g_mock_renderer;
}

static int load_test_mdx_set(void)
{
    static const char *const rels[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    const char *env_dir = getenv("KPX_TEST_MAIN_DIR");
    const char *candidates[5];
    const char *base_dir = NULL;
    int i;

    candidates[0] = (env_dir && env_dir[0]) ? env_dir : NULL;
    candidates[1] = "build\\play\\main";
    candidates[2] = "..\\kingpin\\build\\play\\main";
    candidates[3] = "C:\\Repos\\kingpin_decomp-stevecarratt\\build\\play\\main";
    candidates[4] = "C:\\Games\\kingpin2\\main";

    for (i = 0; i < 5; ++i) {
        char probe[540];
        FILE *pf;
        if (!candidates[i])
            continue;
        snprintf(probe, sizeof probe, "%s\\players\\male_thug\\head.mdx", candidates[i]);
        pf = fopen(probe, "rb");
        if (pf) {
            fclose(pf);
            base_dir = candidates[i];
            break;
        }
    }
    if (!base_dir)
        return 0;

    for (i = 0; i < 3; ++i) {
        char path[540];
        FILE *f;
        long sz;
        int32_t hdr[23];
        snprintf(g_mdx[i].name, sizeof g_mdx[i].name, "%s", rels[i]);
        snprintf(path, sizeof path, "%s\\%s", base_dir, rels[i]);
        f = fopen(path, "rb");
        if (!f)
            return 0;
        if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) <= (long)sizeof hdr || fseek(f, 0, SEEK_SET) != 0) {
            fclose(f);
            return 0;
        }
        g_mdx[i].raw = (unsigned char *)malloc((size_t)sz);
        if (!g_mdx[i].raw || fread(g_mdx[i].raw, 1, (size_t)sz, f) != (size_t)sz) {
            fclose(f);
            return 0;
        }
        fclose(f);
        memcpy(hdr, g_mdx[i].raw, sizeof hdr);
        if (hdr[0] != 0x58504449 || hdr[1] != 4 || hdr[22] > sz)
            return 0;
        g_mdx[i].bytes = (uint32_t)hdr[22];
        g_mdx[i].frame_size = (uint32_t)hdr[4];
        g_mdx[i].vcount = (uint32_t)hdr[6];
        g_mdx[i].fcount = (uint32_t)hdr[9];
        g_mdx[i].frames_off = (uint32_t)hdr[15];
    }
    g_mdx_loaded = 1;
    return 1;
}

static void free_test_mdx_set(void)
{
    int i;
    for (i = 0; i < 3; ++i) {
        free(g_mdx[i].raw);
        g_mdx[i].raw = NULL;
    }
    g_mdx_loaded = 0;
}

static float vec3_dist_f(const float a[3], const float b[3])
{
    float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

static void bind_player_parts(const kpx_ragdoll_plugin_t *api, uint32_t slot,
    const float origin[3], const float angles[3], int frame)
{
    int p;
    for (p = 0; p < 3 && g_render_ent_count < 64; ++p) {
        mock_render_ent_t *e = &g_render_ents[g_render_ent_count];
        memset(e, 0, sizeof *e);
        memcpy(e->origin, origin, sizeof e->origin);
        memcpy(e->oldorigin, origin, sizeof e->oldorigin);
        memcpy(e->angles, angles, sizeof e->angles);
        e->frame = frame;
        e->oldframe = frame;
        e->backlerp = 0.0f;
        e->scale = 0.0f;
        e->part_idx = p;
        api->bind_entity(g_render_ent_count, slot, (uint32_t)p);
        g_render_ent_count++;
    }
}

static void run_spectator_camera_tests(const kpx_ragdoll_plugin_t *api)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    uint32_t inv0[3] = {0u, 0u, 0u};
    float angles[3] = {0.0f, 0.0f, 0.0f};
    float bot2_org[3] = {200.0f, 300.0f, 24.0f};
    float bot2_blast[3] = {180.0f, 300.0f, 12.0f};
    float bot3_org[3] = {-200.0f, 100.0f, 24.0f};
    float bot3_blast[3] = {-215.0f, 100.0f, 12.0f};
    float p4_org[3] = {216.0f, 300.0f, 24.0f};
    float bot5_org[3] = {600.0f, 0.0f, 24.0f};
    float bot6_org[3] = {655.0f, 0.0f, 24.0f};
    float bot7_org[3] = {620.0f, 0.0f, 24.0f};
    float pos[3], ref_pos[3], pos5[3], pos7[3];
    int step;

    if (!load_test_mdx_set()) {
        printf("ragdoll_plugin_test: skipping live ODE spectator tests (male_thug MDX not found)\n");
        return;
    }

    g_client_active = 1;
    g_now = 10.0;
    g_sframe = 100;
    api->attach_renderer((void *)GetModuleHandleA(NULL));
    api->client_map("spectator_test");
    api->set_clientinfo_models(-1, "male_thug", NULL);
    for (step = 0; step < 8; ++step)
        api->set_clientinfo_models(step, "male_thug", NULL);

    /* Tick 100: Bot 2 alive at (200, 300, 24); Bot 3 alive at (-200, 100, 24);
     * Player 4 alive right next to Bot 2 at (216, 300, 24). Spectator 1 is never alive. */
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot(100u, g_now);
    api->observe_entity(2u, 1, 32, 255, 1, 0, 0, bot2_org, bot2_org[2], angles, 0.0f, inv0, mnames);
    api->observe_entity(3u, 1, 32, 255, 2, 0, 0, bot3_org, bot3_org[2], angles, 0.0f, inv0, mnames);
    api->observe_alive_info(4u, 3, p4_org, angles, 0.0f);
    api->end_snapshot();

    /* Tick 101: Explosion launches Bot 2 into death frame 231; Bot 3 gibs into a synth_corpse. */
    g_now = 10.1;
    g_sframe = 101;
    api->explosion(2, bot2_blast, 32);
    api->explosion(2, bot3_blast, 32);
    api->queue_gib(bot3_org, angles, 8, 0, 0, 1.0f);

    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot(101u, g_now);
    api->observe_entity(2u, 1, 32, 255, 1, 0, 231, bot2_org, bot2_org[2], angles, 0.0f, inv0, mnames);
    api->flush_impacts();
    bind_player_parts(api, 2u, bot2_org, angles, 231);
    api->emit_synthetic_corpses();
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    /* Step physics 0.5s so Bot 2 & Bot 3 ragdolls fly/tumble away from their anchors */
    for (step = 1; step <= 30; ++step) {
        g_now = 10.1 + (double)step * (1.0 / 60.0);
        g_sframe = 101 + step / 6;
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(2u, 1, 32, 255, 1, 0, 231 + (step / 6), bot2_org, bot2_org[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 2u, bot2_org, angles, 231 + (step / 6));
        api->emit_synthetic_corpses();
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    /* 1. Spectator tracks live flying Bot 2 in mp_tracker.slots[] via anchored death_ref = origin + (0,0,12) */
    g_pmove_origin[0] = bot2_org[0];
    g_pmove_origin[1] = bot2_org[1];
    g_pmove_origin[2] = bot2_org[2] + 12.0f;
    check(api->actor_position(2u, ref_pos) == 1, "Bot 2 own actor_position succeeds");
    check(vec3_dist_f(ref_pos, bot2_org) > 20.0f, "Bot 2 ragdoll actually moved away from death anchor");
    check(api->actor_position(1u, pos) == 1, "spectator tracks active dead bot slot");
    check(vec3_dist_f(pos, ref_pos) < 0.01f, "spectator tracks Bot 2 live flying torso");

    /* 2. Out-of-range spectator does NOT snap to Bot 2 */
    g_pmove_origin[0] = bot2_org[0] + 300.0f;
    g_pmove_origin[1] = bot2_org[1];
    g_pmove_origin[2] = bot2_org[2] + 12.0f;
    check(api->actor_position(1u, pos) == 0, "out-of-range spectator does not snap to distant ragdoll");

    /* 3. Self-gibbed local player guard: Player 4 (just alive 16u from Bot 2, no ragdoll of own) must NOT hijack Bot 2 */
    g_pmove_origin[0] = p4_org[0];
    g_pmove_origin[1] = p4_org[1];
    g_pmove_origin[2] = p4_org[2];
    check(api->actor_position(4u, pos) == 0, "self-gibbed player does not hijack nearby corpse");

    /* 4. Spectator tracks gibbed Bot 3 in synth_corpses[] */
    g_pmove_origin[0] = bot3_org[0];
    g_pmove_origin[1] = bot3_org[1];
    g_pmove_origin[2] = bot3_org[2] + 12.0f;
    check(api->actor_position(3u, ref_pos) == 1, "Bot 3 synth_corpse actor_position succeeds");
    check(api->actor_position(1u, pos) == 1, "spectator tracks gibbed synth_corpse");
    check(vec3_dist_f(pos, ref_pos) < 0.01f, "spectator tracks Bot 3 live synth_corpse torso");

    /* 5. Former player 4 switched to spectator chasing Bot 3 across the map DOES track Bot 3 */
    check(api->actor_position(4u, pos) == 1, "former player now spectating across map tracks target");
    check(vec3_dist_f(pos, ref_pos) < 0.01f, "former player spectator gets Bot 3 live torso");

    /* 6. Detached handoff: Bot 2 disappears from snapshot -> parked in mp_tracker.detached[] */
    g_now += 0.1;
    g_sframe++;
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->emit_synthetic_corpses();
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    g_pmove_origin[0] = bot2_org[0];
    g_pmove_origin[1] = bot2_org[1];
    g_pmove_origin[2] = bot2_org[2] + 12.0f;
    check(api->actor_position(2u, ref_pos) == 1, "Bot 2 detached actor_position succeeds");
    check(api->actor_position(1u, pos) == 1, "spectator tracks detached corpse");
    check(vec3_dist_f(pos, ref_pos) < 0.01f, "spectator detached pos matches Bot 2 torso");

    /* 7. BodyQue handoff: slot 33 (is_player=0, modelindex=255) claims detached Bot 2 */
    g_now += 0.1;
    g_sframe++;
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->observe_entity(33u, 0, 32, 255, 1, 0, 236, bot2_org, bot2_org[2], angles, 0.0f, inv0, mnames);
    bind_player_parts(api, 33u, bot2_org, angles, 236);
    api->emit_synthetic_corpses();
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    check(api->actor_position(2u, ref_pos) == 1, "Bot 2 BodyQue actor_position succeeds");
    check(api->actor_position(1u, pos) == 1, "spectator tracks BodyQue corpse");
    check(vec3_dist_f(pos, ref_pos) < 0.01f, "spectator BodyQue pos matches Bot 2 torso");

    /* 8. Tie-breaking: simultaneous deaths pick closest anchor; later death (>0.25s) beats older nearby corpse */
    g_now = 12.0;
    g_sframe = 120;
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot(120u, g_now);
    api->observe_entity(5u, 1, 32, 255, 4, 0, 0, bot5_org, bot5_org[2], angles, 0.0f, inv0, mnames);
    api->observe_entity(6u, 1, 32, 255, 5, 0, 0, bot6_org, bot6_org[2], angles, 0.0f, inv0, mnames);
    api->observe_entity(7u, 1, 32, 255, 6, 0, 0, bot7_org, bot7_org[2], angles, 0.0f, inv0, mnames);
    api->end_snapshot();

    for (step = 0; step < 3; ++step) {
        g_now = 12.1 + (double)step * (1.0 / 60.0);
        g_sframe = 121;
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot(121u, g_now);
        api->observe_entity(5u, 1, 32, 255, 4, 0, 231, bot5_org, bot5_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(6u, 1, 32, 255, 5, 0, 231, bot6_org, bot6_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(7u, 1, 32, 255, 6, 0, 0, bot7_org, bot7_org[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 5u, bot5_org, angles, 231);
        bind_player_parts(api, 6u, bot6_org, angles, 231);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    g_pmove_origin[0] = bot5_org[0];
    g_pmove_origin[1] = bot5_org[1];
    g_pmove_origin[2] = bot5_org[2] + 12.0f;
    check(api->actor_position(5u, pos5) == 1, "Bot 5 simultaneous death active");
    check(api->actor_position(1u, pos) == 1 && vec3_dist_f(pos, pos5) < 0.01f,
        "simultaneous double kill picks closest anchor (Bot 5 over Bot 6)");

    /* 2 seconds later Bot 7 dies 20u away; spectator chasing Bot 7 must prefer newer Bot 7 over older Bot 5 */
    for (step = 0; step < 3; ++step) {
        g_now = 14.1 + (double)step * (1.0 / 60.0);
        g_sframe = 141;
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot(141u, g_now);
        api->observe_entity(5u, 1, 32, 255, 4, 0, 235, bot5_org, bot5_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(7u, 1, 32, 255, 6, 0, 231, bot7_org, bot7_org[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 5u, bot5_org, angles, 235);
        bind_player_parts(api, 7u, bot7_org, angles, 231);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    g_pmove_origin[0] = bot7_org[0];
    g_pmove_origin[1] = bot7_org[1];
    g_pmove_origin[2] = bot7_org[2] + 12.0f;
    check(api->actor_position(7u, pos7) == 1, "Bot 7 newer death active");
    check(api->actor_position(1u, pos) == 1 && vec3_dist_f(pos, pos7) < 0.01f,
        "newer death within 72u beats older corpse (Bot 7 over Bot 5)");

    printf("ragdoll_plugin_test: spectator camera live ODE checks passed\n");

    api->detach_renderer();
    g_client_active = 0;
    free_test_mdx_set();
}

static void run_inline_brush_tests(const kpx_ragdoll_plugin_t *api)
{
    static const uint32_t inv0[3] = {0u, 0u, 0u};
    static const float angles[3] = {0.0f, 0.0f, 0.0f};
    const char *mnames[3];
    float plat_spawn[3] = {0.0f, 0.0f, 148.0f};
    float mist_spawn[3] = {300.0f, 0.0f, 148.0f};
    float pos[3] = {0.0f, 0.0f, 0.0f};
    int step, snap;

    if (!load_test_mdx_set()) {
        printf("ragdoll_plugin_test: skipping inline brush ODE checks (male_thug MDX not found)\n");
        return;
    }

    mnames[0] = g_mdx[0].name;
    mnames[1] = g_mdx[1].name;
    mnames[2] = g_mdx[2].name;

    memset(g_mock_inlines, 0, sizeof g_mock_inlines);
    g_client_active = 1;
    mock_cvar_set("cl_ragdoll", "1");
    api->attach_renderer((void *)GetModuleHandleA(NULL));
    api->set_clientinfo_models(1, "players/male_thug/", NULL);
    api->set_clientinfo_models(2, "players/male_thug/", NULL);
    api->client_map("maps/team_embm_b10.bsp");

    /* Place solid inline platform (*1) at z=120 and non-solid MIST brush (*2) at (300,0,120). */
    g_mock_inlines[0].active = 1;
    g_mock_inlines[0].entnum = 320u; /* >256 to verify dynamic capacity beyond old 256 cap */
    g_mock_inlines[0].model = 1u;
    g_mock_inlines[0].server_frame = 200;
    g_mock_inlines[0].start_sec = 19.9;
    g_mock_inlines[0].end_sec = 20.0;
    g_mock_inlines[0].prev_origin[2] = 120.0f;
    g_mock_inlines[0].cur_origin[2] = 120.0f;
    g_mock_inlines[0].continuous = 1;

    g_mock_inlines[1].active = 1;
    g_mock_inlines[1].entnum = 321u;
    g_mock_inlines[1].model = 2u;
    g_mock_inlines[1].server_frame = 200;
    g_mock_inlines[1].start_sec = 19.9;
    g_mock_inlines[1].end_sec = 20.0;
    g_mock_inlines[1].prev_origin[0] = 300.0f;
    g_mock_inlines[1].prev_origin[2] = 120.0f;
    g_mock_inlines[1].cur_origin[0] = 300.0f;
    g_mock_inlines[1].cur_origin[2] = 120.0f;
    g_mock_inlines[1].continuous = 1;

    /* 1. Alive snapshot on top of static inline brush and MIST brush */
    g_now = 20.0;
    g_sframe = 200;
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot(200u, g_now);
    api->observe_entity(2u, 1, 32, 255, 1, 0, 0, plat_spawn, plat_spawn[2], angles, 0.0f, inv0, mnames);
    api->observe_entity(3u, 1, 32, 255, 2, 0, 0, mist_spawn, mist_spawn[2], angles, 0.0f, inv0, mnames);
    bind_player_parts(api, 2u, plat_spawn, angles, 0);
    bind_player_parts(api, 3u, mist_spawn, angles, 0);
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    /* 2. Both players die; simulate 2.0s. Actor 2 must rest ON z=120 brush; Actor 3 must fall through MIST to z=0. */
    for (step = 0; step < 120; ++step) {
        int df = 231 + (step / 6);
        if (df > 246)
            df = 246;
        g_now = 20.0 + (double)(step + 1) * (1.0 / 60.0);
        g_sframe = 201 + (step / 6);
        g_mock_inlines[0].server_frame = g_sframe;
        g_mock_inlines[0].start_sec = (double)(g_sframe - 1) * 0.1;
        g_mock_inlines[0].end_sec = (double)g_sframe * 0.1;
        g_mock_inlines[1].server_frame = g_sframe;
        g_mock_inlines[1].start_sec = (double)(g_sframe - 1) * 0.1;
        g_mock_inlines[1].end_sec = (double)g_sframe * 0.1;

        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(2u, 1, 32, 255, 1, 0, df, plat_spawn, plat_spawn[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(3u, 1, 32, 255, 2, 0, df, mist_spawn, mist_spawn[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 2u, plat_spawn, angles, df);
        bind_player_parts(api, 3u, mist_spawn, angles, df);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    check(api->actor_position(2u, pos) == 1 && pos[2] >= 116.0f && pos[2] <= 170.0f,
        "ragdoll rests on static solid inline brush platform (z=120) instead of falling through");
    check(api->actor_position(3u, pos) == 1 && pos[2] < 45.0f,
        "ragdoll passes through non-solid CONTENTS_MIST inline brush to floor (z=0)");

    /* 3. Elevator rises fast (600 u/s, matching team_embm_b10 func_train) from z=120 to z=360 over 0.4s, then settles 2.0s */
    for (snap = 0; snap < 24; ++snap) {
        float z_prev = (snap < 4) ? (120.0f + (float)snap * 60.0f) : 360.0f;
        float z_cur  = (snap < 4) ? (120.0f + (float)(snap + 1) * 60.0f) : 360.0f;
        int sf = 221 + snap;
        double t0 = (double)(sf - 1) * 0.1;
        double t1 = (double)sf * 0.1;
        int sub;

        g_mock_inlines[0].server_frame = sf;
        g_mock_inlines[0].start_sec = t0;
        g_mock_inlines[0].end_sec = t1;
        g_mock_inlines[0].prev_origin[2] = z_prev;
        g_mock_inlines[0].cur_origin[2] = z_cur;
        g_mock_inlines[0].continuous = 1;

        for (sub = 1; sub <= 6; ++sub) {
            g_now = t0 + (double)sub * (0.1 / 6.0);
            g_sframe = sf;
            api->scene_clear();
            g_render_ent_count = 0;
            api->begin_snapshot((uint32_t)sf, g_now);
            api->observe_entity(2u, 1, 32, 255, 1, 0, 246, plat_spawn, plat_spawn[2], angles, 0.0f, inv0, mnames);
            bind_player_parts(api, 2u, plat_spawn, angles, 246);
            api->end_snapshot();
            api->before_render(g_now, g_render_ents, g_render_ent_count);
        }
        if (snap == 3) {
            check(api->actor_position(2u, pos) == 1 && pos[2] >= 355.0f && pos[2] <= 385.0f,
                "ragdoll rides rising 600 u/s elevator (z=120 -> z=360) without clipping through");
        }
    }

    check(api->actor_position(2u, pos) == 1 && pos[2] >= 355.0f && pos[2] <= 405.0f,
        "ragdoll lands back and settles on z=360 elevator after upward launch without tunneling");

    /* 4. Remove inline platform (simulating destroyed func_explosive or toggled-off func_wall): ragdoll must fall to z=0 */
    g_mock_inlines[0].active = 0;
    for (step = 0; step < 180; ++step) {
        g_now = 24.4 + (double)(step + 1) * (1.0 / 60.0);
        g_sframe = 245 + (step / 6);
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(2u, 1, 32, 255, 1, 0, 246, plat_spawn, plat_spawn[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 2u, plat_spawn, angles, 246);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    check(api->actor_position(2u, pos) == 1 && pos[2] < 45.0f,
        "ragdoll wakes and falls to world floor when inline brush support is removed");

    printf("ragdoll_plugin_test: inline brush mover live ODE checks passed\n");

    memset(g_mock_inlines, 0, sizeof g_mock_inlines);
    api->detach_renderer();
    g_client_active = 0;
    free_test_mdx_set();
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
    host.client_enum_inline_entities = mock_enum_inline_entities;

    check(get_api(NULL) == NULL, "rejects NULL host");
    {
        /* Backward-compat check: older host without client_enum_inline_entities still loads cleanly. */
        kpx_ragdoll_host_t legacy_host = host;
        legacy_host.struct_bytes = (uint32_t)offsetof(kpx_ragdoll_host_t, client_enum_inline_entities);
        legacy_host.client_enum_inline_entities = NULL;
        check(get_api(&legacy_host) != NULL, "legacy host struct without client_enum_inline_entities accepted");
    }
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
        run_spectator_camera_tests(api);
        run_inline_brush_tests(api);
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
