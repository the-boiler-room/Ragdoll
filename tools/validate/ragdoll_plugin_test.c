#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#define RD_TEST_EXPORT __declspec(dllexport)
typedef HMODULE rd_dynlib_t;
static rd_dynlib_t rd_dynlib_open(const char *path) { return LoadLibraryA(path); }
static void *rd_dynlib_sym(rd_dynlib_t lib, const char *name) { return (void *)GetProcAddress(lib, name); }
static void rd_dynlib_close(rd_dynlib_t lib) { if (lib) FreeLibrary(lib); }
static void *rd_dynlib_self(void) { return (void *)GetModuleHandleA(NULL); }
#else
#include <dlfcn.h>
#include <stddef.h>
#include <strings.h>
#define _stricmp strcasecmp
#if defined(__GNUC__) && __GNUC__ >= 4
#define RD_TEST_EXPORT __attribute__((visibility("default")))
#else
#define RD_TEST_EXPORT
#endif
typedef void *rd_dynlib_t;
static rd_dynlib_t rd_dynlib_open(const char *path) { return dlopen(path, RTLD_NOW); }
static void *rd_dynlib_sym(rd_dynlib_t lib, const char *name) { return dlsym(lib, name); }
static void rd_dynlib_close(rd_dynlib_t lib) { if (lib) dlclose(lib); }
static void *rd_dynlib_self(void) { return dlopen(NULL, RTLD_NOW); }
#endif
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
    int flags;
    int modified;
} mock_cvar_t;

static mock_cvar_t g_cvars[512];
static int g_cvar_count = 0;

static void check(int cond, const char *msg)
{
    if (!cond) {
        fprintf(stderr, "FAIL: %s\n", msg);
        g_fails++;
    }
}

static int g_print_host_logs = 0;

static void mock_printf(const char *fmt, ...)
{
    if (g_print_host_logs && fmt) {
        va_list ap;
        va_start(ap, fmt);
        vfprintf(stderr, fmt, ap);
        va_end(ap);
    }
}

static void *mock_cvar_get(const char *name, const char *val, int flags)
{
    int i;
    if (!name)
        return NULL;
    if (strcmp(name, "cl_ragdoll") == 0) g_saw_cl_ragdoll = 1;
    if (strcmp(name, "cl_ragdoll_bullet_impactscale") == 0) g_saw_bullet_scale = 1;
    if (strcmp(name, "cl_ragdoll_blast_impactscale") == 0) g_saw_blast_scale = 1;
    for (i = 0; i < g_cvar_count; ++i) {
        if (strcmp(g_cvars[i].name, name) == 0) {
            g_cvars[i].flags |= flags;
            return &g_cvars[i];
        }
    }
    if (g_cvar_count >= 512)
        return NULL;
    {
        mock_cvar_t *c = &g_cvars[g_cvar_count++];
        snprintf(c->name, sizeof c->name, "%s", name);
        snprintf(c->val, sizeof c->val, "%s", val ? val : "");
        c->fval = val ? (float)atof(val) : 0.0f;
        c->flags = flags;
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

typedef enum {
    MOCK_FS_NONE = 0,
    MOCK_FS_SYNTH_HD = 1,
    MOCK_FS_PAK = 2,
    MOCK_FS_STOCK = 3
} mock_fs_mode_t;

typedef struct {
    char name[128];
    unsigned char *raw;
    uint32_t bytes;
} mock_fs_mem_t;

static mock_fs_mode_t g_mock_fs_mode = MOCK_FS_NONE;
static mock_fs_mem_t g_mock_fs_mem[4];
static int g_mock_fs_mem_count = 0;
static char g_mock_pak_path[512];
static char g_mock_stock_dir[512];

static int read_file_bytes(const char *path, unsigned char **out_buf, uint32_t *out_len)
{
    FILE *f;
    long sz;
    unsigned char *buf;
    if (!path || !out_buf || !out_len)
        return 0;
    f = fopen(path, "rb");
    if (!f)
        return 0;
    if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) <= 0 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    buf = (unsigned char *)malloc((size_t)sz);
    if (!buf || fread(buf, 1, (size_t)sz, f) != (size_t)sz) {
        free(buf);
        fclose(f);
        return 0;
    }
    fclose(f);
    *out_buf = buf;
    *out_len = (uint32_t)sz;
    return 1;
}

static int read_pak_entry_bytes(const char *pak_path, const char *rel_name,
    unsigned char **out_buf, uint32_t *out_len)
{
    FILE *f;
    unsigned char phdr[12];
    uint32_t dir_off = 0u, dir_len = 0u, count, i;
    uint32_t entry_off = 0u, entry_len = 0u;
    int found = 0;
    unsigned char *buf;

    if (!pak_path || !pak_path[0] || !rel_name || !out_buf || !out_len)
        return 0;
    f = fopen(pak_path, "rb");
    if (!f)
        return 0;
    if (fread(phdr, 1, 12, f) != 12 || memcmp(phdr, "PACK", 4) != 0) {
        fclose(f);
        return 0;
    }
    memcpy(&dir_off, phdr + 4, 4);
    memcpy(&dir_len, phdr + 8, 4);
    count = dir_len / 64u;
    if (fseek(f, (long)dir_off, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    for (i = 0u; i < count; ++i) {
        unsigned char ent[64];
        char ename[57];
        if (fread(ent, 1, 64, f) != 64)
            break;
        memcpy(ename, ent, 56);
        ename[56] = '\0';
        if (_stricmp(ename, rel_name) == 0) {
            memcpy(&entry_off, ent + 56, 4);
            memcpy(&entry_len, ent + 60, 4);
            found = 1;
            break;
        }
    }
    if (!found || entry_len == 0u || fseek(f, (long)entry_off, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    buf = (unsigned char *)malloc(entry_len);
    if (!buf || fread(buf, 1, entry_len, f) != entry_len) {
        free(buf);
        fclose(f);
        return 0;
    }
    fclose(f);
    *out_buf = buf;
    *out_len = entry_len;
    return 1;
}

static int mock_fs_load(const char *path, void **buf)
{
    unsigned char *raw = NULL;
    uint32_t len = 0u;
    int i;

    if (buf)
        *buf = NULL;
    if (!path || !path[0] || g_mock_fs_mode == MOCK_FS_NONE)
        return -1;
    if (g_mock_fs_mode == MOCK_FS_SYNTH_HD) {
        for (i = 0; i < g_mock_fs_mem_count; ++i) {
            if (_stricmp(g_mock_fs_mem[i].name, path) == 0 && g_mock_fs_mem[i].raw && g_mock_fs_mem[i].bytes > 0u) {
                raw = (unsigned char *)malloc(g_mock_fs_mem[i].bytes);
                if (!raw)
                    return -1;
                memcpy(raw, g_mock_fs_mem[i].raw, g_mock_fs_mem[i].bytes);
                if (buf)
                    *buf = raw;
                else
                    free(raw);
                return (int)g_mock_fs_mem[i].bytes;
            }
        }
        return -1;
    }
    if (g_mock_fs_mode == MOCK_FS_PAK) {
        if (read_pak_entry_bytes(g_mock_pak_path, path, &raw, &len)) {
            if (buf)
                *buf = raw;
            else
                free(raw);
            return (int)len;
        }
    }
    if ((g_mock_fs_mode == MOCK_FS_PAK || g_mock_fs_mode == MOCK_FS_STOCK) && g_mock_stock_dir[0]) {
        char full[640];
        snprintf(full, sizeof full, "%s/%s", g_mock_stock_dir, path);
        if (read_file_bytes(full, &raw, &len)) {
            if (buf)
                *buf = raw;
            else
                free(raw);
            return (int)len;
        }
    }
    return -1;
}
static void mock_fs_free(void *buf) { free(buf); }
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
static int g_mock_cam_wall_enabled = 0;
static float g_mock_cam_wall_mins[3] = {0.0f, 0.0f, 0.0f};
static float g_mock_cam_wall_maxs[3] = {0.0f, 0.0f, 0.0f};
static int g_mock_cam_wall_mask = 1;
static int g_mock_sv_fps = 0;

static int mock_sv_fps(void) { return g_mock_sv_fps; }

static int mock_box_trace(const float s[3], const float e[3], const float mn[3], const float mx[3],
    int hn, int m, float *frac, float ep[3])
{
    float zmin;
    (void)hn;
    if (g_mock_cam_wall_enabled && s && e && (m & g_mock_cam_wall_mask)) {
        float bmin[3], bmax[3];
        int j, inside = 1;
        for (j = 0; j < 3; ++j) {
            bmin[j] = g_mock_cam_wall_mins[j] - (mx ? mx[j] : 0.0f);
            bmax[j] = g_mock_cam_wall_maxs[j] - (mn ? mn[j] : 0.0f);
            if (s[j] <= bmin[j] || s[j] >= bmax[j])
                inside = 0;
        }
        if (inside) {
            if (frac) *frac = 0.0f;
            if (ep) { ep[0] = s[0]; ep[1] = s[1]; ep[2] = s[2]; }
            return 1;
        }
    }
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

static int g_mesh_override_count = 0;
static int g_mesh_override_parts = 0;
static int g_mesh_bad_verts = 0;
static int g_mesh_bad_norms = 0;

static int sample_mock_mdx(const mock_mdx_t *m, int frame, float points[][4])
{
    const unsigned char *fp;
    const float *sc, *tr;
    const unsigned char *v;
    const signed char *fracs = NULL;
    uint32_t i, j;
    if (!m || !m->raw || frame < 0 || (uint32_t)frame >= m->fcount || m->vcount > 2048u)
        return 0;
    fp = m->raw + m->frames_off + (size_t)frame * m->frame_size;
    sc = (const float *)fp;
    tr = (const float *)(fp + 12);
    v = fp + 40;
    if (m->frame_size == 40u + 7u * m->vcount)
        fracs = (const signed char *)(fp + 40u + 4u * m->vcount);
    for (i = 0u; i < m->vcount; ++i) {
        for (j = 0u; j < 3u; ++j) {
            double p = (double)v[i * 4u + j];
            if (fracs) {
                p += (double)fracs[i * 3u + j] / 256.0;
                if (p < 0.0) p = 0.0;
                else if (p > 255.0) p = 255.0;
            }
            points[i][j] = (float)(p * (double)sc[j] + (double)tr[j]);
        }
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
            int ok = frame->services->Mesh(b, e, g_mdx[part].name, g_mdx[part].raw, g_mdx[part].bytes,
                g_mdx[part].vcount, g_mesh_verts, g_mesh_norms);
            if (ok) {
                uint32_t vi, k;
                g_mesh_override_count++;
                g_mesh_override_parts |= (1 << part);
                for (vi = 0u; vi < g_mdx[part].vcount; ++vi) {
                    double n2 = 0.0;
                    for (k = 0u; k < 3u; ++k) {
                        if (!isfinite(g_mesh_verts[vi][k]) || fabsf(g_mesh_verts[vi][k]) > 10000.0f)
                            g_mesh_bad_verts++;
                        if (!isfinite(g_mesh_norms[vi][k]))
                            g_mesh_bad_norms++;
                        n2 += (double)g_mesh_norms[vi][k] * (double)g_mesh_norms[vi][k];
                    }
                    if (n2 < 0.01 || n2 > 1.25)
                        g_mesh_bad_norms++;
                }
            }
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

RD_TEST_EXPORT const rd_renderer_api *KP_RagdollRendererAPI(uint32_t version, uint32_t bytes)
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
        snprintf(probe, sizeof probe, "%s/players/male_thug/head.mdx", candidates[i]);
        pf = fopen(probe, "rb");
        if (pf) {
            fclose(pf);
            base_dir = candidates[i];
            break;
        }
    }
    if (!base_dir)
        return 0;
    snprintf(g_mock_stock_dir, sizeof g_mock_stock_dir, "%s", base_dir);

    for (i = 0; i < 3; ++i) {
        char path[540];
        FILE *f;
        long sz;
        int32_t hdr[23];
        snprintf(g_mdx[i].name, sizeof g_mdx[i].name, "%s", rels[i]);
        snprintf(path, sizeof path, "%s/%s", base_dir, rels[i]);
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
    api->attach_renderer(rd_dynlib_self());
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
    api->attach_renderer(rd_dynlib_self());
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

static int parse_mock_mdx_buf(const char *rel_name, unsigned char *raw, uint32_t len, mock_mdx_t *out)
{
    int32_t hdr[23];
    memset(out, 0, sizeof *out);
    if (!rel_name || !raw || len < sizeof hdr)
        return 0;
    memcpy(hdr, raw, sizeof hdr);
    if (hdr[0] != 0x58504449 || hdr[1] != 4 || (uint32_t)hdr[22] > len)
        return 0;
    snprintf(out->name, sizeof out->name, "%s", rel_name);
    out->raw = raw;
    out->bytes = (uint32_t)hdr[22];
    out->frame_size = (uint32_t)hdr[4];
    out->vcount = (uint32_t)hdr[6];
    out->fcount = (uint32_t)hdr[9];
    out->frames_off = (uint32_t)hdr[15];
    return 1;
}

static int build_plugin_synth_hd_mdx(const mock_mdx_t *src, const char *override_name,
    const float shift[3], const int perm[7], mock_mdx_t *out)
{
    int32_t hdr[23];
    uint32_t old_fsize, new_fsize, vcount, fcount, fofs, old_fend, tail_len, delta, new_bytes;
    unsigned char *buf;
    uint32_t f, i, k;

    memset(out, 0, sizeof *out);
    if (!src || !src->raw || src->bytes < sizeof hdr)
        return 0;
    memcpy(hdr, src->raw, sizeof hdr);
    vcount = (uint32_t)hdr[6];
    fcount = (uint32_t)hdr[9];
    old_fsize = (uint32_t)hdr[4];
    fofs = (uint32_t)hdr[15];
    if (old_fsize != 40u + 4u * vcount)
        return 0;
    new_fsize = 40u + 7u * vcount;
    old_fend = fofs + fcount * old_fsize;
    if (old_fend > src->bytes)
        return 0;
    tail_len = src->bytes - old_fend;
    delta = fcount * 3u * vcount;
    new_bytes = src->bytes + delta;

    buf = (unsigned char *)calloc(1, new_bytes);
    if (!buf)
        return 0;
    memcpy(buf, src->raw, fofs);
    for (f = 0u; f < fcount; ++f) {
        const unsigned char *sptr = src->raw + fofs + (size_t)f * old_fsize;
        unsigned char *dptr = buf + fofs + (size_t)f * new_fsize;
        float tr[3];
        signed char *fracs;
        memcpy(dptr, sptr, old_fsize);
        memcpy(tr, dptr + 12, 12);
        tr[0] += shift[0];
        tr[1] += shift[1];
        tr[2] += shift[2];
        memcpy(dptr + 12, tr, 12);
        fracs = (signed char *)(dptr + 40u + 4u * vcount);
        for (i = 0u; i < vcount; ++i) {
            signed char fv = (i & 1u) ? (signed char)24 : (signed char)-24;
            for (k = 0u; k < 3u; ++k) {
                unsigned char u8 = dptr[40u + i * 4u + k];
                fracs[i * 3u + k] = (u8 > 0u && u8 < 255u) ? fv : (signed char)0;
            }
        }
    }
    memcpy(buf + fofs + (size_t)fcount * new_fsize, src->raw + old_fend, tail_len);

    hdr[4] = (int32_t)new_fsize;
    for (k = 13u; k <= 22u; ++k) {
        if ((uint32_t)hdr[k] >= old_fend)
            hdr[k] += (int32_t)delta;
    }
    hdr[22] = (int32_t)new_bytes;
    memcpy(buf, hdr, sizeof hdr);

    if (perm) {
        uint32_t p = (uint32_t)hdr[16];
        uint32_t end = p + (uint32_t)hdr[8] * 4u;
        while (p + 4u <= end) {
            int32_t cnt = 0, obj = 0;
            uint32_t n;
            memcpy(&cnt, buf + p, 4);
            p += 4u;
            if (cnt == 0)
                break;
            if (p + 4u > end)
                break;
            memcpy(&obj, buf + p, 4);
            if (obj >= 1 && obj <= 6) {
                int32_t mapped = perm[obj];
                memcpy(buf + p, &mapped, 4);
            }
            p += 4u;
            n = (uint32_t)(cnt < 0 ? -cnt : cnt);
            p += n * 12u;
        }
    }

    if (!parse_mock_mdx_buf(override_name ? override_name : src->name, buf, new_bytes, out)) {
        free(buf);
        return 0;
    }
    return 1;
}

static void run_plugin_model_case(const kpx_ragdoll_plugin_t *api, uint32_t ent_slot, int skin_idx,
    const char *dir_slash, const char *head_rel, const char *legs_rel, const char *body_rel,
    const float origin[3], const float blast_offset[3], int test_blast,
    float out_birth_torso[3], uint32_t out_inv[3])
{
    const char *mnames[3];
    uint32_t inv0[3] = {0u, 0u, 0u};
    float angles[3] = {0.0f, 0.0f, 0.0f};
    int step;

    mnames[0] = head_rel;
    mnames[1] = legs_rel;
    mnames[2] = body_rel;

    api->set_clientinfo_models(skin_idx, dir_slash, head_rel);

    /* Alive tick */
    g_now += 0.1;
    g_sframe++;
    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->observe_entity(ent_slot, 1, 32, 255, skin_idx, 0, 0, origin, origin[2], angles, 0.0f, inv0, mnames);
    bind_player_parts(api, ent_slot, origin, angles, 0);
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    /* Death capture tick (frame 231) */
    g_now += 0.1;
    g_sframe++;
    g_mesh_override_count = 0;
    g_mesh_override_parts = 0;
    g_mesh_bad_verts = 0;
    g_mesh_bad_norms = 0;

    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->observe_entity(ent_slot, 1, 32, 255, skin_idx, 0, 231, origin, origin[2], angles, 0.0f, inv0, mnames);
    api->flush_impacts();
    bind_player_parts(api, ent_slot, origin, angles, 231);
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    /* Simulate 0.4s and verify Mesh() overrides all 3 parts cleanly */
    for (step = 1; step <= 24; ++step) {
        int df = 231 + (step / 6);
        g_now += (1.0 / 60.0);
        if ((step % 6) == 0)
            g_sframe++;
        if (step == 3 && test_blast && blast_offset) {
            float bpos[3], tpos[3];
            if (api->actor_position(ent_slot, tpos)) {
                bpos[0] = tpos[0] + blast_offset[0];
                bpos[1] = tpos[1] + blast_offset[1];
                bpos[2] = tpos[2] + blast_offset[2];
                api->explosion(2, bpos, 32);
            }
        }
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(ent_slot, 1, 32, 255, skin_idx, 0, df, origin, origin[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, ent_slot, origin, angles, df);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
        if (step == 1 && out_birth_torso) {
            out_birth_torso[0] = out_birth_torso[1] = out_birth_torso[2] = 0.0f;
            check(api->actor_position(ent_slot, out_birth_torso) == 1,
                "plugin actor_position succeeds on first rendered ragdoll frame");
        }
    }

    if (out_inv) {
        out_inv[0] = out_inv[1] = out_inv[2] = 0u;
        api->get_invisible(ent_slot, out_inv);
    }
    if (g_mesh_override_count == 0 || g_mesh_override_parts != 7 || g_mesh_bad_verts != 0 || g_mesh_bad_norms != 0) {
        fprintf(stderr, "DIAG [%s]: has_actor=%d ov_cnt=%d ov_parts=0x%x bad_v=%d bad_n=%d inv=[0x%x,0x%x,0x%x]\n",
            head_rel, api->has_actor(ent_slot), g_mesh_override_count, g_mesh_override_parts,
            g_mesh_bad_verts, g_mesh_bad_norms,
            out_inv ? out_inv[0] : 0u, out_inv ? out_inv[1] : 0u, out_inv ? out_inv[2] : 0u);
    }
}

static void run_fredz_and_hd_compat_tests(const kpx_ragdoll_plugin_t *api)
{
    static const int body_perm[7] = {0, 6, 5, 4, 1, 2, 3}; /* L=0x70, R=0x0e */
    static const int legs_perm[7] = {0, 5, 3, 2, 6, 4, 1}; /* L=0x2c, R=0x52 */
    static const float synth_shift[3] = {16.0f, 0.0f, 0.0f};
    mock_mdx_t stock_thug[3], synth_thug[3], synth_head1;
    float synth_torso[3] = {0.0f, 0.0f, 0.0f};
    float fredz_thug_torso[3] = {0.0f, 0.0f, 0.0f};
    float stock_torso[3] = {0.0f, 0.0f, 0.0f};
    int ran_fredz_pak = 0;
    uint32_t inv_out[3] = {0u, 0u, 0u};
    const char *pak_env = getenv("KPX_TEST_FREDZ_PAK");
    int i;

    if (!load_test_mdx_set()) {
        printf("ragdoll_plugin_test: skipping HD/FREDZ plugin tests (stock male_thug MDX not found)\n");
        return;
    }
    for (i = 0; i < 3; ++i)
        stock_thug[i] = g_mdx[i];
    memset(g_mdx, 0, sizeof g_mdx);
    g_mdx_loaded = 0;

    /* 1. Always-on synthetic HD + repositioned + subobject-permuted male_thug & HD alt head */
    check(build_plugin_synth_hd_mdx(&stock_thug[0], NULL, synth_shift, NULL, &synth_thug[0]) &&
          build_plugin_synth_hd_mdx(&stock_thug[1], NULL, synth_shift, legs_perm, &synth_thug[1]) &&
          build_plugin_synth_hd_mdx(&stock_thug[2], NULL, synth_shift, body_perm, &synth_thug[2]) &&
          build_plugin_synth_hd_mdx(&stock_thug[0], "players/male_thug/head1.mdx", synth_shift, NULL, &synth_head1),
          "built plugin synthetic HD/repositioned/permuted male_thug + alt head1");

    memset(g_mock_fs_mem, 0, sizeof g_mock_fs_mem);
    for (i = 0; i < 3; ++i) {
        snprintf(g_mock_fs_mem[i].name, sizeof g_mock_fs_mem[i].name, "%s", synth_thug[i].name);
        g_mock_fs_mem[i].raw = synth_thug[i].raw;
        g_mock_fs_mem[i].bytes = synth_thug[i].bytes;
    }
    snprintf(g_mock_fs_mem[3].name, sizeof g_mock_fs_mem[3].name, "%s", synth_head1.name);
    g_mock_fs_mem[3].raw = synth_head1.raw;
    g_mock_fs_mem[3].bytes = synth_head1.bytes;
    g_mock_fs_mem_count = 4;
    g_mock_fs_mode = MOCK_FS_SYNTH_HD;

    g_client_active = 1;
    g_now = 40.0;
    g_sframe = 400;
    mock_cvar_set("cl_ragdoll", "1");
    mock_cvar_set("cl_ragdoll_client_dismember", "1");
    api->attach_renderer(rd_dynlib_self());
    api->client_map("maps/synth_hd_test.bsp");

    for (i = 0; i < 3; ++i)
        g_mdx[i] = synth_thug[i];
    g_mdx_loaded = 1;
    {
        float org[3] = {100.0f, 100.0f, 24.0f};
        /* Blast directly below torso (at legs level) to trigger leg blast dismemberment */
        float blast_off[3] = {0.0f, 6.0f, -24.0f};
        run_plugin_model_case(api, 2u, 1, "players/male_thug/",
            "players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx",
            org, blast_off, 1, synth_torso, inv_out);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "ragdoll.dll skins all 3 synthetic HD parts with valid finite verts & unit normals");
        check((inv_out[1] & 0x2cu) == 0x2cu || (inv_out[1] & 0x52u) == 0x52u,
            "ragdoll.dll blast dismember emits permuted synthetic leg mask (0x2c/0x52)");
        check(inv_out[1] != 0x0eu && inv_out[1] != 0x70u,
            "ragdoll.dll blast dismember does NOT emit hardcoded stock mask (0x0e/0x70) on permuted model");
    }
    /* Synthetic HD alt head (head1.mdx) */
    g_mdx[0] = synth_head1;
    {
        float org[3] = {250.0f, 100.0f, 24.0f};
        run_plugin_model_case(api, 3u, 2, "players/male_thug/",
            "players/male_thug/head1.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx",
            org, NULL, 0, NULL, NULL);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "ragdoll.dll skins synthetic HD alt head1.mdx cleanly with valid verts & normals");
    }

    /* 2. Real FREDZ pak9.pak end-to-end through ragdoll.dll (when KPX_TEST_FREDZ_PAK is set) */
    if (pak_env && pak_env[0]) {
        static const struct {
            const char *dir;
            const char *dir_slash;
            uint32_t leg_l;
            uint32_t leg_r;
            const char *alt_heads[2];
        } fspecs[3] = {
            {"male_thug",    "players/male_thug/",    0x2cu, 0x52u, {"head1.mdx", "head3.mdx"}},
            {"male_runt",    "players/male_runt/",    0x54u, 0x2au, {NULL, NULL}},
            {"female_chick", "players/female_chick/", 0x34u, 0x4au, {"head1.mdx", "head2.mdx"}}
        };
        int mi, hi;

        ran_fredz_pak = 1;
        snprintf(g_mock_pak_path, sizeof g_mock_pak_path, "%s", pak_env);
        g_mock_fs_mode = MOCK_FS_PAK;
        g_now = 60.0;
        g_sframe = 600;
        api->client_map("maps/fredz_pak9_test.bsp");

        for (mi = 0; mi < 3; ++mi) {
            char hpath[128], lpath[128], bpath[128];
            unsigned char *r0 = NULL, *r1 = NULL, *r2 = NULL;
            uint32_t l0 = 0u, l1 = 0u, l2 = 0u;
            float org[3] = {100.0f, (float)mi * 200.0f, 24.0f};
            float blast_off[3] = {0.0f, 6.0f, -24.0f};
            float torso_out[3] = {0.0f, 0.0f, 0.0f};
            uint32_t finv[3] = {0u, 0u, 0u};

            snprintf(hpath, sizeof hpath, "players/%s/head.mdx", fspecs[mi].dir);
            snprintf(lpath, sizeof lpath, "players/%s/legs.mdx", fspecs[mi].dir);
            snprintf(bpath, sizeof bpath, "players/%s/body.mdx", fspecs[mi].dir);

            check(read_pak_entry_bytes(g_mock_pak_path, hpath, &r0, &l0) &&
                  read_pak_entry_bytes(g_mock_pak_path, lpath, &r1, &l1) &&
                  read_pak_entry_bytes(g_mock_pak_path, bpath, &r2, &l2),
                  "read real FREDZ pak9.pak parts for plugin test");
            memset(g_mdx, 0, sizeof g_mdx);
            check(parse_mock_mdx_buf(hpath, r0, l0, &g_mdx[0]) &&
                  parse_mock_mdx_buf(lpath, r1, l1, &g_mdx[1]) &&
                  parse_mock_mdx_buf(bpath, r2, l2, &g_mdx[2]),
                  "parsed real FREDZ HD MDX headers in plugin test");
            g_mdx_loaded = 1;

            run_plugin_model_case(api, (uint32_t)(10 + mi), mi, fspecs[mi].dir_slash,
                hpath, lpath, bpath, org, blast_off, 1, torso_out, finv);
            check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
                  g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
                "ragdoll.dll adapts and skins real FREDZ pak9.pak model cleanly");
            check(((finv[1] & fspecs[mi].leg_l) == fspecs[mi].leg_l) ||
                  ((finv[1] & fspecs[mi].leg_r) == fspecs[mi].leg_r),
                "ragdoll.dll emits exact FREDZ permuted leg dismember mask on pak9.pak blast");
            if (mi == 0)
                memcpy(fredz_thug_torso, torso_out, sizeof fredz_thug_torso);

            /* Test all real FREDZ alt heads for this rig */
            for (hi = 0; hi < 2; ++hi) {
                char ahpath[128];
                unsigned char *ra = NULL;
                uint32_t la = 0u;
                mock_mdx_t orig_head = g_mdx[0];
                float aorg[3] = {300.0f + (float)hi * 120.0f, (float)mi * 200.0f, 24.0f};
                if (!fspecs[mi].alt_heads[hi])
                    continue;
                snprintf(ahpath, sizeof ahpath, "players/%s/%s", fspecs[mi].dir, fspecs[mi].alt_heads[hi]);
                check(read_pak_entry_bytes(g_mock_pak_path, ahpath, &ra, &la) &&
                      parse_mock_mdx_buf(ahpath, ra, la, &g_mdx[0]),
                      "loaded real FREDZ alt head from pak9.pak for plugin test");
                run_plugin_model_case(api, (uint32_t)(20 + mi * 2 + hi), 4 + mi * 2 + hi,
                    fspecs[mi].dir_slash, ahpath, lpath, bpath, aorg, NULL, 0, NULL, NULL);
                check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
                      g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
                    "ragdoll.dll skins real FREDZ HD alt head cleanly with zero bad verts/normals");
                free(g_mdx[0].raw);
                g_mdx[0] = orig_head;
            }

            free(g_mdx[0].raw);
            free(g_mdx[1].raw);
            free(g_mdx[2].raw);
            memset(g_mdx, 0, sizeof g_mdx);
            g_mdx_loaded = 0;
        }
        printf("ragdoll_plugin_test: real FREDZ pak9.pak end-to-end checks passed (thug torso X=%.2f)\n",
            fredz_thug_torso[0]);
    }

    /* 3. Reload-to-Stock Transition Hygiene: switching back to stock via client_map keeps stock 100% identical */
    g_mock_fs_mode = MOCK_FS_STOCK;
    g_now = 90.0;
    g_sframe = 900;
    api->client_map("maps/stock_reload_test.bsp");

    for (i = 0; i < 3; ++i)
        g_mdx[i] = stock_thug[i];
    g_mdx_loaded = 1;
    {
        float org[3] = {100.0f, 100.0f, 24.0f};
        float blast_off[3] = {0.0f, 6.0f, -24.0f};
        inv_out[0] = inv_out[1] = inv_out[2] = 0u;
        run_plugin_model_case(api, 2u, 1, "players/male_thug/",
            "players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx",
            org, blast_off, 1, stock_torso, inv_out);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "stock reload after HD/FREDZ skins all 3 parts cleanly");
        check(fabsf((synth_torso[0] - stock_torso[0]) - synth_shift[0]) < 2.5f,
            "synthetic HD torso shift vs stock matches +16u reposition delta");
        if (ran_fredz_pak) {
            float dx = fredz_thug_torso[0] - stock_torso[0];
            check(dx > 12.0f && dx < 19.0f,
                "real FREDZ male_thug frame-231 torso shift vs stock matches repositioned +15.5u delta");
            printf("ragdoll_plugin_test: FREDZ vs stock thug torso X: fredz=%.2f stock=%.2f delta=%+.2fu\n",
                fredz_thug_torso[0], stock_torso[0], dx);
        }
        check((inv_out[1] & 0x0eu) == 0x0eu || (inv_out[1] & 0x70u) == 0x70u,
            "stock reload restores exact stock leg dismember mask (0x0e/0x70)");
    }

    printf("ragdoll_plugin_test: HD/FREDZ compatibility + stock reload checks passed\n");

    api->detach_renderer();
    g_client_active = 0;
    g_mock_fs_mode = MOCK_FS_NONE;
    g_mock_fs_mem_count = 0;
    memset(g_mdx, 0, sizeof g_mdx);
    g_mdx_loaded = 0;
    free(synth_head1.raw);
    for (i = 0; i < 3; ++i) {
        free(synth_thug[i].raw);
        free(stock_thug[i].raw);
    }
}

static const char *find_plugin_optional_pak(const char *env_name, const char *const candidates[], int count, const char *required_entry)
{
    const char *env = env_name ? getenv(env_name) : NULL;
    unsigned char *buf = NULL;
    uint32_t len = 0u;
    int i;
    if (env && env[0]) {
        if (!required_entry) {
            FILE *f = fopen(env, "rb");
            if (f) {
                fclose(f);
                return env;
            }
        } else if (read_pak_entry_bytes(env, required_entry, &buf, &len)) {
            free(buf);
            return env;
        }
    }
    for (i = 0; i < count; ++i) {
        if (!candidates[i])
            continue;
        if (!required_entry) {
            FILE *f = fopen(candidates[i], "rb");
            if (f) {
                fclose(f);
                return candidates[i];
            }
        } else if (read_pak_entry_bytes(candidates[i], required_entry, &buf, &len)) {
            free(buf);
            return candidates[i];
        }
    }
    return NULL;
}

static void run_crash_vip_plugin_tests(const kpx_ragdoll_plugin_t *api)
{
    static const char *const stock_cands[2] = {
        "C:\\Games\\kingpin2\\crash\\pak1.pak",
        "..\\..\\..\\Games\\kingpin2\\crash\\pak1.pak"
    };
    static const char *const gman_cands[6] = {
        "C:\\Games\\kingpin2\\kpx_crash_gman.pak",
        "C:\\Repos\\kpx\\dist\\KPX-test-win\\kpx_crash_gman.pak",
        "C:\\Repos\\kpx\\dist\\KPX\\kpx_crash_gman.pak",
        "C:\\Games\\kingpin2\\kpx_crash_hypov8.pak",
        "C:\\Repos\\kpx\\dist\\KPX-test-win\\kpx_crash_hypov8.pak",
        "C:\\Repos\\kpx\\dist\\KPX\\kpx_crash_hypov8.pak"
    };
    const char *stock_pak = find_plugin_optional_pak("KPX_TEST_VIP_STOCK_PAK", stock_cands, 2, "players/male_vip/body.mdx");
    const char *gman_pak = find_plugin_optional_pak("KPX_TEST_VIP_GMAN_PAK", gman_cands, 6, "players/male_vip/body.mdx");
    const char *paks[2];
    const char *labels[2] = {"stock Crash VIP", "Hypov8/G-Man HD VIP"};
    uint32_t expected_body_verts[2] = {128u, 241u};
    int vi;

    paks[0] = stock_pak;
    paks[1] = gman_pak;

    /* Verify all 10 VIP fade/impulse cvars registered cleanly without hitting cvar cap */
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_vip_death1") - 0.2f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_vip_death1 = 0.2");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_vip_crouch") - 0.1f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_vip_crouch = 0.1");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_vip_gman_death1") - 0.25f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_vip_gman_death1 = 0.25");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_vip_gman_death3") - 0.3f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_vip_gman_death3 = 0.3");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_vip_gman_crouch") - 0.35f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_vip_gman_crouch = 0.35");

    g_client_active = 1;
    mock_cvar_set("cl_ragdoll", "1");
    mock_cvar_set("cl_ragdoll_client_dismember", "1");
    api->attach_renderer(rd_dynlib_self());

    for (vi = 0; vi < 2; ++vi) {
        unsigned char *r0 = NULL, *r1 = NULL, *r2 = NULL;
        uint32_t l0 = 0u, l1 = 0u, l2 = 0u;
        float org[3] = {100.0f, 100.0f, 24.0f};
        float blast_off[3] = {0.0f, 0.0f, 0.0f};
        float torso_out[3] = {0.0f, 0.0f, 0.0f};
        uint32_t inv_out[3] = {0u, 0u, 0u};

        if (!paks[vi]) {
            printf("ragdoll_plugin_test: skipping %s (pak not present)\n", labels[vi]);
            continue;
        }
        snprintf(g_mock_pak_path, sizeof g_mock_pak_path, "%s", paks[vi]);
        g_mock_fs_mode = MOCK_FS_PAK;
        g_now = 120.0 + vi * 30.0;
        g_sframe = 1200 + vi * 300;
        api->client_map(vi == 0 ? "maps/crash_vip_stock_test.bsp" : "maps/crash_vip_gman_test.bsp");

        check(read_pak_entry_bytes(g_mock_pak_path, "players/male_vip/head.mdx", &r0, &l0) &&
              read_pak_entry_bytes(g_mock_pak_path, "players/male_vip/legs.mdx", &r1, &l1) &&
              read_pak_entry_bytes(g_mock_pak_path, "players/male_vip/body.mdx", &r2, &l2),
              "read Crash VIP parts from PAK in plugin test");
        memset(g_mdx, 0, sizeof g_mdx);
        check(parse_mock_mdx_buf("players/male_vip/head.mdx", r0, l0, &g_mdx[0]) &&
              parse_mock_mdx_buf("players/male_vip/legs.mdx", r1, l1, &g_mdx[1]) &&
              parse_mock_mdx_buf("players/male_vip/body.mdx", r2, l2, &g_mdx[2]),
              "parsed Crash VIP MDX headers in plugin test");
        check(g_mdx[2].vcount == expected_body_verts[vi], "Crash VIP body vertex count matches variant");
        g_mdx_loaded = 1;

        run_plugin_model_case(api, (uint32_t)(30 + vi), 12 + vi, "players/male_vip/",
            "players/male_vip/head.mdx", "players/male_vip/legs.mdx", "players/male_vip/body.mdx",
            org, blast_off, 1, torso_out, inv_out);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "ragdoll.dll auto-selects and skins all 3 Crash VIP parts cleanly");
        if (vi == 0) {
            check(inv_out[1] == 0u && inv_out[2] == 0u,
                "ragdoll.dll Stock VIP blast never hides legs.mdx or body.mdx");
        } else {
            check(inv_out[0] == 0u && inv_out[1] == 0u && inv_out[2] == 0u,
                "ragdoll.dll Hypov8/G-Man VIP blast hides zero parts (hands/suit/backpack safe)");
        }

        free(g_mdx[0].raw);
        free(g_mdx[1].raw);
        free(g_mdx[2].raw);
        memset(g_mdx, 0, sizeof g_mdx);
        g_mdx_loaded = 0;
        printf("ragdoll_plugin_test: %s end-to-end checks passed (torso=(%.1f,%.1f,%.1f))\n",
            labels[vi], torso_out[0], torso_out[1], torso_out[2]);
    }

    api->detach_renderer();
    g_client_active = 0;
    g_mock_fs_mode = MOCK_FS_NONE;
}

static void run_xmas_plugin_tests(const kpx_ragdoll_plugin_t *api)
{
    static const char *const xmas_cands[2] = {
        "C:\\Games\\kingpin2\\xmas\\pak1.pak",
        "..\\..\\..\\Games\\kingpin2\\xmas\\pak1.pak"
    };
    static const char *const crash_xmas_cands[2] = {
        "C:\\Games\\kingpin2\\crash_xmas\\pak1.pak",
        "..\\..\\..\\Games\\kingpin2\\crash_xmas\\pak1.pak"
    };
    static const char *const thugfloor_cands[2] = {
        "C:\\Games\\kingpin2\\thugfloorxmas\\pak1.pak",
        "..\\..\\..\\Games\\kingpin2\\thugfloorxmas\\pak1.pak"
    };
    const char *paks[3];
    struct {
        const char *label;
        const char *dir;
        const char *dir_slash;
        int pak_group;
        int expect_arm_dismember;
        int expect_leg_dismember;
    } specs[6] = {
        {"male_frosty",   "players/male_frosty",  "players/male_frosty/",  0, 0, 0},
        {"male_homer",    "players/male_homer",   "players/male_homer/",   0, 0, 0},
        {"female_elf",    "players/female_elf",   "players/female_elf/",   1, 1, 0},
        {"male_snowman",  "players/male_snowman", "players/male_snowman/", 1, 1, 1},
        {"male_santa",    "players/male_santa",   "players/male_santa/",   1, 1, 1},
        {"thugfloorxmas", "players/male_thug",    "players/male_thug/",    2, 1, 1}
    };
    int si;

    paks[0] = find_plugin_optional_pak("KPX_TEST_XMAS_PAK", xmas_cands, 2, "players/male_frosty/body.mdx");
    paks[1] = find_plugin_optional_pak("KPX_TEST_CRASH_XMAS_PAK", crash_xmas_cands, 2, "players/female_elf/body.mdx");
    paks[2] = find_plugin_optional_pak("KPX_TEST_THUGFLOOR_XMAS_PAK", thugfloor_cands, 2, "players/male_thug/body.mdx");

    /* Verify new Xmas fade cvars registered cleanly without hitting cvar cap */
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_frosty_death3") - 0.85f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_frosty_death3 = 0.85");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_frosty_crouch") - 0.45f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_frosty_crouch = 0.45");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_homer_death1") - 0.35f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_homer_death1 = 0.35");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_homer_death2") - 0.1f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_homer_death2 = 0.1");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_female_elf_death3") - 1.9f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_female_elf_death3 = 1.9");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_snowman_death3") - 1.9f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_snowman_death3 = 1.9");
    check(fabsf(mock_cvar_var_value("cl_ragdoll_fadestart_male_santa_death3") - 1.9f) < 1e-4f,
        "ragdoll.dll registered cl_ragdoll_fadestart_male_santa_death3 = 1.9");

    g_client_active = 1;
    mock_cvar_set("cl_ragdoll", "1");
    mock_cvar_set("cl_ragdoll_client_dismember", "1");
    api->attach_renderer(rd_dynlib_self());

    for (si = 0; si < 6; ++si) {
        char p0[128], p1[128], p2[128], mapname[64];
        unsigned char *r0 = NULL, *r1 = NULL, *r2 = NULL;
        uint32_t l0 = 0u, l1 = 0u, l2 = 0u;
        float org[3] = {100.0f, 100.0f, 24.0f};
        float blast_off[3] = {0.0f, 0.0f, 0.0f};
        float torso_out[3] = {0.0f, 0.0f, 0.0f};
        uint32_t inv_out[3] = {0u, 0u, 0u};

        if (!paks[specs[si].pak_group]) {
            printf("ragdoll_plugin_test: skipping %s (pak not present)\n", specs[si].label);
            continue;
        }
        snprintf(p0, sizeof p0, "%s/head.mdx", specs[si].dir);
        snprintf(p1, sizeof p1, "%s/legs.mdx", specs[si].dir);
        snprintf(p2, sizeof p2, "%s/body.mdx", specs[si].dir);
        snprintf(g_mock_pak_path, sizeof g_mock_pak_path, "%s", paks[specs[si].pak_group]);
        g_mock_fs_mode = MOCK_FS_PAK;
        g_now = 200.0 + si * 25.0;
        g_sframe = 2000 + si * 250;
        snprintf(mapname, sizeof mapname, "maps/xmas_%s_test.bsp", specs[si].label);
        api->client_map(mapname);

        check(read_pak_entry_bytes(g_mock_pak_path, p0, &r0, &l0) &&
              read_pak_entry_bytes(g_mock_pak_path, p1, &r1, &l1) &&
              read_pak_entry_bytes(g_mock_pak_path, p2, &r2, &l2),
              "read Xmas player model parts from PAK in plugin test");
        memset(g_mdx, 0, sizeof g_mdx);
        check(parse_mock_mdx_buf(p0, r0, l0, &g_mdx[0]) &&
              parse_mock_mdx_buf(p1, r1, l1, &g_mdx[1]) &&
              parse_mock_mdx_buf(p2, r2, l2, &g_mdx[2]),
              "parsed Xmas MDX headers in plugin test");
        g_mdx_loaded = 1;

        run_plugin_model_case(api, (uint32_t)(40 + si), 20 + si, specs[si].dir_slash,
            p0, p1, p2, org, blast_off, 1, torso_out, inv_out);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "ragdoll.dll skins all 3 Xmas model parts cleanly with zero bad verts/normals");
        check((inv_out[1] & 0x01u) == 0u && (inv_out[2] & 0x01u) == 0u,
            "ragdoll.dll Xmas blast never hides subobject 0 of legs or body");
        if (!specs[si].expect_leg_dismember)
            check(inv_out[1] == 0u, "ragdoll.dll Xmas 1-subobj legs stay visible");
        if (!specs[si].expect_arm_dismember)
            check(inv_out[2] == 0u, "ragdoll.dll Xmas 1-subobj body stays visible");

        free(g_mdx[0].raw);
        free(g_mdx[1].raw);
        free(g_mdx[2].raw);
        memset(g_mdx, 0, sizeof g_mdx);
        g_mdx_loaded = 0;
        printf("ragdoll_plugin_test: %s end-to-end checks passed (torso=(%.1f,%.1f,%.1f) inv=%x/%x/%x)\n",
            specs[si].label, torso_out[0], torso_out[1], torso_out[2], inv_out[0], inv_out[1], inv_out[2]);
    }

    /* Reload-to-stock hygiene after thugfloorxmas male_thug override */
    if (paks[2] && load_test_mdx_set()) {
        float org[3] = {100.0f, 100.0f, 24.0f};
        float torso_out[3] = {0.0f, 0.0f, 0.0f};
        uint32_t inv_out[3] = {0u, 0u, 0u};
        g_mock_fs_mode = MOCK_FS_STOCK;
        g_now = 400.0;
        g_sframe = 4000;
        api->client_map("maps/post_thugfloor_stock_test.bsp");
        run_plugin_model_case(api, 50u, 30, "players/male_thug/",
            "players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx",
            org, NULL, 0, torso_out, inv_out);
        check(g_mesh_override_count > 0 && g_mesh_override_parts == 7 &&
              g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
            "stock male_thug cleanly restored after thugfloorxmas override");
        free_test_mdx_set();
    }

    api->detach_renderer();
    g_client_active = 0;
    g_mock_fs_mode = MOCK_FS_NONE;
}

static void run_sv_fps_40_plugin_tests(const kpx_ragdoll_plugin_t *api)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    uint32_t inv0[3] = {0u, 0u, 0u};
    float angles[3] = {0.0f, 0.0f, 0.0f};
    float run_org[3] = {0.0f, 0.0f, 24.0f};
    float stand_org[3] = {120.0f, 200.0f, 24.0f};
    float gib_org[3] = {0.0f, -200.0f, 24.0f};
    float blast_pos[3] = {96.0f, -200.0f, 16.0f};
    float run_pos[3] = {0.0f, 0.0f, 0.0f}, stand_pos[3] = {0.0f, 0.0f, 0.0f};
    float synth_pos[3] = {0.0f, 0.0f, 0.0f};
    int synth_first_frame = -1, synth_frame_early = -1, synth_frame_mid = -1;
    int i, step;

    if (!load_test_mdx_set()) {
        printf("ragdoll_plugin_test: skipping sv_fps 40 test (male_thug MDX not found)\n");
        return;
    }
    g_mdx_loaded = 1;

    g_client_active = 1;
    g_mock_fs_mode = MOCK_FS_NONE;
    g_now = 100.0;
    g_sframe = 4000;
    g_mesh_bad_verts = 0;
    g_mesh_bad_norms = 0;
    g_mesh_override_count = 0;

    api->disconnect();
    api->attach_renderer(rd_dynlib_self());
    api->client_map("sv_fps_40_test");
    api->set_clientinfo_models(-1, "male_thug", NULL);
    for (i = 0; i < 8; ++i)
        api->set_clientinfo_models(i, "male_thug", NULL);

    /* Warm up 16 ticks at sv_fps 40 (0.025s per tick, starting at tick 4000 / t=100.0s):
     * Player 2 & Player 3 run at 300 u/s (+7.5u/tick); Player 5 stands still at x=120. */
    for (i = 0; i < 16; ++i) {
        g_now = 100.0 + (double)i * 0.025;
        g_sframe = 4000 + i;
        run_org[0] = (float)i * 7.5f;
        gib_org[0] = (float)i * 7.5f;
        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(2u, 1, 32, 255, 1, 0, 10, run_org, run_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(3u, 1, 32, 255, 2, 0, 10, gib_org, gib_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(5u, 1, 32, 255, 4, 0, 0, stand_org, stand_org[2], angles, 0.0f, inv0, mnames);
        api->end_snapshot();
    }

    /* Tick 4016 (t=100.400s): Player 2 & Player 5 die into death1 (231); Player 3 gibs via explosion into synth_corpse. */
    g_now = 100.400;
    g_sframe = 4016;
    run_org[0] = 120.0f;
    gib_org[0] = 120.0f;
    api->explosion(2, blast_pos, 32);
    api->queue_gib(gib_org, angles, 8, 0, 0, 1.0f);

    api->scene_clear();
    g_render_ent_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->observe_entity(2u, 1, 32, 255, 1, 0, 231, run_org, run_org[2], angles, 0.0f, inv0, mnames);
    api->observe_entity(5u, 1, 32, 255, 4, 0, 231, stand_org, stand_org[2], angles, 0.0f, inv0, mnames);
    api->flush_impacts();
    bind_player_parts(api, 2u, run_org, angles, 231);
    bind_player_parts(api, 5u, stand_org, angles, 231);
    api->emit_synthetic_corpses();
    if (g_render_ent_count >= 7)
        synth_first_frame = g_render_ents[6].frame;
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);

    check(synth_first_frame >= 231 && synth_first_frame <= 385,
        "sv_fps 40 gibbed player spawns synthetic corpse on valid death clip");

    /* Step 1.2s at 60 FPS on sv_fps 40 (48 server ticks, death frames held 4 ticks each = 10 Hz) */
    for (step = 1; step <= 72; ++step) {
        double dt_since_death = (double)step * (1.0 / 60.0);
        int df;
        g_now = 100.400 + dt_since_death;
        g_sframe = 4016 + (int)floor(dt_since_death / 0.025 + 1e-9);
        df = 231 + (g_sframe - 4016) / 4;
        if (df > 249)
            df = 249;

        api->scene_clear();
        g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(2u, 1, 32, 255, 1, 0, df, run_org, run_org[2], angles, 0.0f, inv0, mnames);
        api->observe_entity(5u, 1, 32, 255, 4, 0, df, stand_org, stand_org[2], angles, 0.0f, inv0, mnames);
        bind_player_parts(api, 2u, run_org, angles, df);
        bind_player_parts(api, 5u, stand_org, angles, df);
        api->emit_synthetic_corpses();
        if (g_render_ent_count >= 7) {
            if (step == 3) /* age = 0.050s (2 server ticks at 40 Hz): must still be first_frame */
                synth_frame_early = g_render_ents[6].frame;
            if (step == 33) /* age = 0.550s (22 server ticks at 40 Hz): must be first_frame + 5, not +22 */
                synth_frame_mid = g_render_ents[6].frame;
        }
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }

    check(synth_frame_early == synth_first_frame,
        "sv_fps 40 synthetic corpse holds first_frame at age=0.05s (+2 ticks)");
    check(synth_frame_mid == synth_first_frame + 5,
        "sv_fps 40 synthetic corpse advances at real 10 Hz (+5 frames at age=0.55s, not +22)");

    check(api->actor_position(2u, run_pos) == 1 && api->actor_position(5u, stand_pos) == 1,
        "sv_fps 40 running and standing ragdoll torso positions readable");
    check((run_pos[0] - run_org[0]) - (stand_pos[0] - stand_org[0]) > 20.0f,
        "sv_fps 40 running player ragdoll inherits full forward momentum over standing baseline");

    g_pmove_origin[0] = gib_org[0];
    g_pmove_origin[1] = gib_org[1];
    g_pmove_origin[2] = gib_org[2] + 12.0f;
    check(api->actor_position(3u, synth_pos) == 1,
        "sv_fps 40 synthetic corpse live torso readable via actor_position");
    check(isfinite(synth_pos[0]) && isfinite(synth_pos[1]) && isfinite(synth_pos[2]) &&
          synth_pos[0] > gib_org[0] + 20.0f,
        "sv_fps 40 synthetic corpse launches cleanly with real-time animation (not stuck at cur_tick*0.1)");
    check(g_mesh_override_count > 0 && g_mesh_bad_verts == 0 && g_mesh_bad_norms == 0,
        "sv_fps 40 plugin mesh overrides valid with zero NaN/bad normals");

    printf("ragdoll_plugin_test: sv_fps 40 end-to-end checks passed (run_dx=%.1f stand_dx=%.1f synth_f=%d->%d->%d)\n",
        run_pos[0] - run_org[0], stand_pos[0] - stand_org[0],
        synth_first_frame, synth_frame_early, synth_frame_mid);

    free_test_mdx_set();
    api->detach_renderer();
    g_client_active = 0;
}

static void run_phase2_lifecycle_and_camera_tests(const kpx_ragdoll_plugin_t *api)
{
    static const uint32_t inv0[3] = {0u, 0u, 0u};
    static const float ang0[3] = {0.0f, 0.0f, 0.0f};
    const char *mnames[3];
    float org[3] = {100.0f, 0.0f, 24.0f};
    float pos[3] = {0.0f, 0.0f, 0.0f};
    float pos_nudged[3] = {0.0f, 0.0f, 0.0f};
    int step, ov_before, ov_after;

    if (!load_test_mdx_set())
        return;
    mnames[0] = g_mdx[0].name;
    mnames[1] = g_mdx[1].name;
    mnames[2] = g_mdx[2].name;

    g_client_active = 1;
    g_now = 900.0;
    g_sframe = 9000;
    api->attach_renderer(rd_dynlib_self());
    api->client_map("maps/p2_lifecycle.bsp");
    api->set_clientinfo_models(0, "players/male_thug/", NULL);

    /* 1. vid_restart detach_renderer -> relocate MDX buffers -> reattach -> zero UAF & skins rebind */
    api->scene_clear(); g_render_ent_count = 0;
    api->begin_snapshot(9000u, g_now);
    api->observe_entity(1u, 1, 32, 255, 0, 0, 0, org, org[2], ang0, 0.0f, inv0, mnames);
    api->end_snapshot();
    for (step = 1; step <= 4; ++step) {
        g_now += 0.1; g_sframe++;
        api->scene_clear(); g_render_ent_count = 0;
        g_mesh_override_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(1u, 1, 32, 255, 0, 0, 231 + step - 1, org, org[2], ang0, 0.0f, inv0, mnames);
        bind_player_parts(api, 1u, org, ang0, 231 + step - 1);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
    }
    ov_before = g_mesh_override_count;
    check(ov_before == 3, "pre-vid_restart renders 3 ragdoll parts");

    api->detach_renderer();
    /* Free & relocate MDX memory to brand new heap buffers */
    {
        int pi;
        for (pi = 0; pi < 3; ++pi) {
            unsigned char *copy = (unsigned char *)malloc(g_mdx[pi].bytes);
            if (copy) {
                memcpy(copy, g_mdx[pi].raw, g_mdx[pi].bytes);
                memset(g_mdx[pi].raw, 0xFE, g_mdx[pi].bytes);
                free(g_mdx[pi].raw);
                g_mdx[pi].raw = copy;
            }
        }
    }
    api->attach_renderer(rd_dynlib_self());
    g_now += 0.05; g_sframe++;
    api->scene_clear(); g_render_ent_count = 0;
    g_mesh_override_count = 0;
    api->begin_snapshot((uint32_t)g_sframe, g_now);
    api->observe_entity(1u, 1, 32, 255, 0, 0, 235, org, org[2], ang0, 0.0f, inv0, mnames);
    bind_player_parts(api, 1u, org, ang0, 235);
    api->end_snapshot();
    api->before_render(g_now, g_render_ents, g_render_ent_count);
    ov_after = g_mesh_override_count;
    check(ov_after == 3, "post-vid_restart rebinds relocated MDX buffers cleanly with 3 overrides");

    /* 2. Plugin-side camera anchor wall-nudge when torso+(0,0,10) starts inside wall/window box */
    g_pmove_origin[0] = org[0]; g_pmove_origin[1] = org[1]; g_pmove_origin[2] = org[2];
    g_mock_cam_wall_enabled = 0;
    check(api->actor_position(1u, pos) == 1, "baseline actor_position readable before wall probe");
    g_mock_cam_wall_enabled = 1;
    g_mock_cam_wall_mask = 2; /* CONTENTS_WINDOW */
    g_mock_cam_wall_mins[0] = pos[0] + 6.0f; g_mock_cam_wall_maxs[0] = pos[0] + 64.0f;
    g_mock_cam_wall_mins[1] = pos[1] - 200.0f; g_mock_cam_wall_maxs[1] = pos[1] + 200.0f;
    g_mock_cam_wall_mins[2] = -64.0f; g_mock_cam_wall_maxs[2] = 256.0f;
    check(api->actor_position(1u, pos_nudged) == 1, "actor_position succeeds against 6u window wall");
    {
        float probe[3] = {pos_nudged[0], pos_nudged[1], pos_nudged[2] + 10.0f};
        float mn[3] = {-8.0f, -8.0f, -8.0f}, mx[3] = {8.0f, 8.0f, 8.0f}, ep[3], frac = 1.0f;
        int ss = mock_box_trace(probe, probe, mn, mx, 0, 0x10003, &frac, ep);
        check(ss == 0 && pos_nudged[0] < pos[0],
            "plugin-side camera anchor nudge clears [-8,+8]^3 startsolid against 6u window wall");
    }
    g_mock_cam_wall_enabled = 0;

    /* 2b. Phase 4 live ODE timing CSV telemetry (cl_ragdoll_perf_log auto-flush + path hardening) */
    {
        static const char *const bad_paths[5] = {
            "..\\evil.exe",
            "C:\\evil.csv",
            "/abs.csv",
            "build-opt\\..\\escape.csv",
            "build-opt\\notcsv.txt"
        };
        const char *csv_path = "build-opt\\perf_telemetry_selftest.csv";
        FILE *pf = NULL;
        char hdr[160] = {0}, line[160] = {0};
        int rows = 0, valid_rows = 0, bi;

        /* Verify svc_stufftext hostile/traversal/non-.csv paths are rejected and never create files */
        for (bi = 0; bi < 5; ++bi) {
            remove(bad_paths[bi]);
            mock_cvar_set("cl_ragdoll_perf_log", bad_paths[bi]);
            g_now += 0.025; g_sframe++;
            api->scene_clear(); g_render_ent_count = 0;
            api->begin_snapshot((uint32_t)g_sframe, g_now);
            api->observe_entity(1u, 1, 32, 255, 0, 0, 236, org, org[2], ang0, 0.0f, inv0, mnames);
            bind_player_parts(api, 1u, org, ang0, 236);
            api->end_snapshot();
            api->before_render(g_now, g_render_ents, g_render_ent_count);
            mock_cvar_set("cl_ragdoll_perf_log", "0");
            g_now += 0.025; g_sframe++;
            api->scene_clear(); g_render_ent_count = 0;
            api->begin_snapshot((uint32_t)g_sframe, g_now);
            api->observe_entity(1u, 1, 32, 255, 0, 0, 236, org, org[2], ang0, 0.0f, inv0, mnames);
            bind_player_parts(api, 1u, org, ang0, 236);
            api->end_snapshot();
            api->before_render(g_now, g_render_ents, g_render_ent_count);
            pf = fopen(bad_paths[bi], "rb");
            check(pf == NULL, "cl_ragdoll_perf_log rejects hostile/traversal/non-csv path");
            if (pf) { fclose(pf); remove(bad_paths[bi]); }
        }

        remove(csv_path);
        mock_cvar_set("cl_ragdoll_perf_log", csv_path);
        for (step = 0; step < 6; ++step) {
            g_now += 0.025; g_sframe++;
            api->scene_clear(); g_render_ent_count = 0;
            api->begin_snapshot((uint32_t)g_sframe, g_now);
            api->observe_entity(1u, 1, 32, 255, 0, 0, 236, org, org[2], ang0, 0.0f, inv0, mnames);
            bind_player_parts(api, 1u, org, ang0, 236);
            api->end_snapshot();
            api->before_render(g_now, g_render_ents, g_render_ent_count);
        }
        mock_cvar_set("cl_ragdoll_perf_log", "0");
        g_now += 0.025; g_sframe++;
        api->scene_clear(); g_render_ent_count = 0;
        api->begin_snapshot((uint32_t)g_sframe, g_now);
        api->observe_entity(1u, 1, 32, 255, 0, 0, 236, org, org[2], ang0, 0.0f, inv0, mnames);
        bind_player_parts(api, 1u, org, ang0, 236);
        api->end_snapshot();
        api->before_render(g_now, g_render_ents, g_render_ent_count);
        pf = fopen(csv_path, "rb");
        check(pf != NULL, "cl_ragdoll_perf_log auto-flushes CSV on 1->0 transition");
        if (pf) {
            if (fgets(hdr, (int)sizeof hdr, pf)) {
                check(strncmp(hdr, "tick,scene_time,sim_actors,frozen_actors,movers,step_us,substeps", 64) == 0,
                    "cl_ragdoll_perf_log CSV header matches Phase 4 capture_tools schema");
            }
            while (fgets(line, (int)sizeof line, pf)) {
                unsigned int tk = 0u, sim = 0u, frz = 0u, mov = 0u, sub = 0u;
                double st = 0.0, su = -1.0;
                ++rows;
                if (sscanf(line, "%u,%lf,%u,%u,%u,%lf,%u", &tk, &st, &sim, &frz, &mov, &su, &sub) == 7 &&
                    sim >= 1u && su >= 0.0 && su < 1e7)
                    ++valid_rows;
            }
            fclose(pf);
        }
        check(rows >= 5 && valid_rows == rows, "cl_ragdoll_perf_log emits valid per-tick ODE timing rows");
        remove(csv_path);
    }

    /* 3. Same-map C.R.A.S.H. round reset clears actors without full world rebuild */
    api->client_map("maps/p2_lifecycle.bsp");
    check(api->has_actor(1u) == 0, "same-map client_map() purges live corpses immediately");

    /* 4. Hostile .rgt clamping & malformed header protection */
    mock_cvar_set("cl_ragdoll_impactscale", "1.25");
    g_mock_fs_mode = MOCK_FS_SYNTH_HD;
    g_mock_fs_mem_count = 1;
    snprintf(g_mock_fs_mem[0].name, sizeof g_mock_fs_mem[0].name, "bad.rgt");
    g_mock_fs_mem[0].raw = (unsigned char *)"GARBAGE HEADER\n";
    g_mock_fs_mem[0].bytes = 15u;
    api->apply_server_rgt("bad.rgt");
    mock_cvar_set("cl_ragdoll_impactscale", "1.75");
    api->disconnect();
    check(fabsf(mock_cvar_var_value("cl_ragdoll_impactscale") - 1.75f) < 0.01f,
        "malformed .rgt does not clobber user cvar on disconnect");

    snprintf(g_mock_fs_mem[0].name, sizeof g_mock_fs_mem[0].name, "extreme.rgt");
    g_mock_fs_mem[0].raw = (unsigned char *)"Kingpin ragdoll tuning 3 1\ncl_ragdoll_impactscale\t31653330\n";
    g_mock_fs_mem[0].bytes = (uint32_t)strlen((const char *)g_mock_fs_mem[0].raw);
    api->apply_server_rgt("extreme.rgt");
    check(mock_cvar_var_value("cl_ragdoll_impactscale") <= 20.01f &&
          mock_cvar_var_value("cl_ragdoll_impactscale") >= 19.99f,
        "hostile .rgt impactscale=1e30 clamped to finite upper bound (20)");
    api->disconnect();
    check(fabsf(mock_cvar_var_value("cl_ragdoll_impactscale") - 1.75f) < 0.01f,
        "disconnect restores local cvar after valid clamped .rgt");
    g_mock_fs_mem[0].raw = NULL;
    g_mock_fs_mem[0].bytes = 0u;
    g_mock_fs_mem_count = 0;
    g_mock_fs_mode = MOCK_FS_NONE;

    printf("ragdoll_plugin_test: Phase 2 vid_restart, camera nudge, round-reset, and RGT clamp checks passed\n");

    free_test_mdx_set();
    api->detach_renderer();
    g_client_active = 0;
}

int main(int argc, char **argv)
{
#ifdef _WIN32
    const char *dll_path = (argc > 1 && argv[1][0]) ? argv[1] : "build-opt\\ragdoll.dll";
#else
    const char *dll_path = (argc > 1 && argv[1][0]) ? argv[1] : "build-opt/linux/ragdoll.so";
#endif
    rd_dynlib_t mod;
    kpx_ragdoll_get_api_fn get_api;
    kpx_ragdoll_host_t host;
    const kpx_ragdoll_plugin_t *api;

    mod = rd_dynlib_open(dll_path);
    check(mod != NULL, "loads ragdoll shared library");
    if (!mod)
        return 1;

    get_api = (kpx_ragdoll_get_api_fn)rd_dynlib_sym(mod, "KPX_GetRagdollPluginAPI");
    check(get_api != NULL, "KPX_GetRagdollPluginAPI export present");
    if (!get_api) {
        rd_dynlib_close(mod);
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
    host.client_sv_fps = mock_sv_fps;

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

        /* Pre-seed stale legacy kpx_config.cfg tuning values before init (mirrors Qcommon_Init). */
        mock_cvar_set("cl_ragdoll", "0");
        mock_cvar_set("cl_ragdoll_tension", "0.05");
        mock_cvar_set("cl_ragdoll_effort", "99");
        mock_cvar_set("cl_ragdoll_impactscale", "7");
        mock_cvar_set("cl_ragdoll_fadetime_male_thug_death1", "0");
        mock_cvar_set("cl_ragdoll_impulse_male_thug_death1", "0 99");

        api->init();
        check(g_saw_cl_ragdoll == 1, "init registered cl_ragdoll");
        check(g_saw_bullet_scale == 1, "init registered cl_ragdoll_bullet_impactscale");
        check(g_saw_blast_scale == 1, "init registered cl_ragdoll_blast_impactscale");
        check(g_cmd_count >= 7, "init registered tuning/status commands");
        {
            int ci, archived_tuning = 0, cl_ragdoll_archived = 0;
            for (ci = 0; ci < g_cvar_count; ++ci) {
                if (strcmp(g_cvars[ci].name, "cl_ragdoll") == 0) {
                    if (g_cvars[ci].flags & 1) cl_ragdoll_archived = 1;
                } else if (strncmp(g_cvars[ci].name, "cl_ragdoll_", 11) == 0) {
                    if (g_cvars[ci].flags & 1) archived_tuning++;
                }
            }
            check(cl_ragdoll_archived == 1, "cl_ragdoll master switch remains CVAR_ARCHIVE");
            check(archived_tuning == 0, "zero cl_ragdoll_* tuning cvars carry CVAR_ARCHIVE");
            check(fabsf(mock_cvar_var_value("cl_ragdoll") - 0.0f) < 1e-4f,
                "init preserves user cl_ragdoll on/off preference");
            check(fabsf(mock_cvar_var_value("cl_ragdoll_tension") - 0.5f) < 1e-4f,
                "init reverts stale cl_ragdoll_tension 0.05 back to 0.5");
            check(fabsf(mock_cvar_var_value("cl_ragdoll_effort") - 0.5f) < 1e-4f,
                "init reverts stale cl_ragdoll_effort back to 0.5");
            check(fabsf(mock_cvar_var_value("cl_ragdoll_impactscale") - 1.0f) < 1e-4f,
                "init reverts stale cl_ragdoll_impactscale back to 1");
            check(fabsf(mock_cvar_var_value("cl_ragdoll_fadetime_male_thug_death1") - 0.2f) < 1e-4f,
                "init reverts stale fadetime back to approved default 0.2");
            mock_cvar_set("cl_ragdoll", "1");
        }

        api->begin_snapshot(10u, 1.0);
        api->end_snapshot();
        check(api->has_actor(1u) == 0, "has_actor returns 0 before any entity");
        run_spectator_camera_tests(api);
        run_inline_brush_tests(api);
        run_fredz_and_hd_compat_tests(api);
        run_crash_vip_plugin_tests(api);
        run_xmas_plugin_tests(api);
        run_sv_fps_40_plugin_tests(api);
        run_phase2_lifecycle_and_camera_tests(api);
        api->disconnect();
        api->shutdown();
    }

    rd_dynlib_close(mod);
    if (g_fails == 0) {
        printf("ragdoll_plugin_test: ALL PASSED\n");
        return 0;
    }
    fprintf(stderr, "ragdoll_plugin_test: %d FAILURE(S)\n", g_fails);
    return 1;
}
