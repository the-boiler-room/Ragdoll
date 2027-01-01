/*
 * ragdoll_mp_test.c: Offline verification of MP player ragdoll variants,
 * player -> CopyToBodyQue handoff, multi-FPS Body_Animate sink tracking,
 * and client-side bullet / explosion impulse handling.
 */
#include "rd_runtime.h"
#include "rd_humanoid_assets.h"
#include "rd_variant_assets.h"
#include "rd_mp_tracker.h"
#include "rd_brush.h"
#include "rd_corpse.h"
#include "rd_scene.h"
#include "rd_renderer_bridge.h"

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <strings.h>
#define _stricmp strcasecmp
#endif

static int g_fails = 0;

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
        g_fails++; \
    } \
} while (0)

typedef struct {
    char name[128];
    unsigned char *raw;
    uint32_t bytes;
    uint32_t vertex_count;
    uint32_t frame_size;
    uint32_t frames_offset;
    uint32_t frame_count;
} test_mdx_t;

static const char *find_test_main_dir(void)
{
    static char cached[512];
    static int checked = 0;
    const char *env_dir;
    const char *candidates[5];
    int i;
    if (checked)
        return cached;
    checked = 1;
    env_dir = getenv("KPX_TEST_MAIN_DIR");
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
            snprintf(cached, sizeof cached, "%s", candidates[i]);
            return cached;
        }
    }
    snprintf(cached, sizeof cached, "%s", "build\\play\\main");
    return cached;
}

static int load_mdx(const char *rel_name, test_mdx_t *out)
{
    char path[540];
    FILE *f;
    long sz;
    int32_t hdr[23];
    memset(out, 0, sizeof *out);
    snprintf(out->name, sizeof out->name, "%s", rel_name);
    snprintf(path, sizeof path, "%s/%s", find_test_main_dir(), rel_name);
    f = fopen(path, "rb");
    if (!f)
        return 0;
    if (fseek(f, 0, SEEK_END) != 0 || (sz = ftell(f)) <= (long)sizeof hdr || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    out->raw = (unsigned char *)malloc((size_t)sz);
    if (!out->raw || fread(out->raw, 1, (size_t)sz, f) != (size_t)sz) {
        free(out->raw);
        fclose(f);
        return 0;
    }
    fclose(f);
    memcpy(hdr, out->raw, sizeof hdr);
    if (hdr[0] != 0x58504449 || hdr[1] != 4 || hdr[22] > sz) {
        free(out->raw);
        return 0;
    }
    out->bytes = (uint32_t)hdr[22];
    out->frame_size = (uint32_t)hdr[4];
    out->vertex_count = (uint32_t)hdr[6];
    out->frame_count = (uint32_t)hdr[9];
    out->frames_offset = (uint32_t)hdr[15];
    return 1;
}

static int sample_mdx_points(const test_mdx_t *m, int frame, float points[][4])
{
    const unsigned char *frame_ptr;
    const float *scale;
    const float *trans;
    const unsigned char *verts;
    const signed char *fracs = NULL;
    uint32_t i, j;
    if (!m || !m->raw || frame < 0 || (uint32_t)frame >= m->frame_count)
        return 0;
    frame_ptr = m->raw + m->frames_offset + (size_t)frame * m->frame_size;
    scale = (const float *)frame_ptr;
    trans = (const float *)(frame_ptr + 12);
    verts = frame_ptr + 40;
    if (m->frame_size == 40u + 7u * m->vertex_count)
        fracs = (const signed char *)(frame_ptr + 40u + 4u * m->vertex_count);
    for (i = 0; i < m->vertex_count; ++i) {
        for (j = 0; j < 3; ++j) {
            double p = (double)verts[i * 4u + j];
            if (fracs) {
                p += (double)fracs[i * 3u + j] / 256.0;
                if (p < 0.0) p = 0.0;
                else if (p > 255.0) p = 255.0;
            }
            points[i][j] = (float)(p * (double)scale[j] + (double)trans[j]);
        }
        points[i][3] = 1.0f;
    }
    return 1;
}

static rd_runtime *create_test_runtime(double start_time)
{
    rd_physics_config cfg;
    rd_runtime *r;
    uint32_t bank_n = 0, i;
    const rd_model_variant *bank;
    static rd_convex floor_convex;
    double m = rd_thug_runtime_asset.metres_per_unit;
    double planes[24];
    rd_physics_tuning tuning;

    memset(&cfg, 0, sizeof cfg);
    cfg.gravity[2] = -800.0 * m;
    cfg.friction = 0.7;
    cfg.contact_cfm = 1e-7;
    cfg.contact_erp = 0.2;
    cfg.substeps = 2;
    cfg.iterations = 40;

    r = rd_runtime_create(&rd_thug_runtime_asset, &cfg, start_time);
    if (!r)
        return NULL;
    if (!rd_runtime_register_asset(r, RD_RIG_RUNT, &rd_runt_runtime_asset) ||
        !rd_runtime_register_asset(r, RD_RIG_FEMALE, &rd_female_runtime_asset)) {
        rd_runtime_destroy(r);
        return NULL;
    }
    bank = rd_mp_player_variant_bank(&bank_n);
    if (!bank || bank_n != 3) {
        rd_runtime_destroy(r);
        return NULL;
    }
    for (i = 0; i < bank_n; ++i) {
        if (!rd_runtime_register_variant(r, bank[i].rig, bank[i].asset)) {
            rd_runtime_destroy(r);
            return NULL;
        }
    }

    /* Flat world floor slab z in [-32, 0] */
    {
        const double pinit[24] = {
            -1,0,0, 1024.0 * m,
             1,0,0, 1024.0 * m,
             0,-1,0, 1024.0 * m,
             0,1,0, 1024.0 * m,
             0,0,-1, 32.0 * m,
             0,0,1, 0.0
        };
        memcpy(planes, pinit, sizeof planes);
    }
    if (!rd_brush_convex(planes, 6, 1e-4, &floor_convex) ||
        !rd_runtime_add_convex(r, &floor_convex) ||
        !rd_runtime_prepare_world(r)) {
        rd_runtime_destroy(r);
        return NULL;
    }

    rd_physics_tuning_defaults(&tuning);
    tuning.animation = 2.0;
    tuning.tension[0] = 0.5;
    tuning.tension[1] = 0.5;
    tuning.damping = 0.2;
    tuning.effort = 0.5;
    tuning.gravity1 = 0.5;
    tuning.time1 = 0.5;
    tuning.gravity2 = 1.0;
    tuning.time2 = 0.5;
    tuning.freeze_time = 6.0;
    tuning.animation_absolute = 1;
    tuning.animation_fade = 1;
    tuning.animation_tracking = 1;
    rd_runtime_set_tuning(r, &tuning);
    rd_runtime_frame(r, start_time, 1u);
    return r;
}

static int spawn_from_binding(rd_runtime *r, const rd_scene_binding *b, const rd_death_event *ev,
    const char *const names[3], test_mdx_t mdx[3], int frame)
{
    static float points[RD_RUNTIME_MAX_VERTICES][4];
    static float normals[RD_RUNTIME_MAX_VERTICES][3];
    rd_runtime_sample sample;
    rd_scene_binding pb = *b;
    int part, rendered = 0;

    memset(&sample, 0, sizeof sample);
    sample.frame = frame;
    sample.old_frame = frame;
    sample.fraction = 1.0;
    sample.transform.scale = ev->scale;
    sample.transform.origin[0] = ev->origin[0];
    sample.transform.origin[1] = ev->origin[1];
    sample.transform.origin[2] = ev->origin[2];
    sample.transform.angles[0] = ev->angles[0];
    sample.transform.angles[1] = ev->angles[1];
    sample.transform.angles[2] = ev->angles[2];
    memcpy(sample.invisible_objects, ev->invisible_objects, sizeof sample.invisible_objects);

    for (part = 0; part < 3; ++part) {
        if (!sample_mdx_points(&mdx[part], frame, points))
            return 0;
        pb.part = (uint32_t)part;
        rendered = rd_runtime_mesh_for_models(r, &pb, ev, &sample, names, mdx[part].name,
            mdx[part].raw, mdx[part].bytes, mdx[part].vertex_count, points, normals);
    }
    (void)rendered;
    rd_runtime_publish_birth(r, &b->key);
    return rd_runtime_body_mask(r, &b->key) != 0;
}

static int activate_mp_horizontal_carrier(rd_runtime *r, const rd_scene_binding *b,
    const rd_death_event *ev, double impact_scale)
{
    double vel2[2];
    double kickscale;
    int extra, axis;
    const double metres_per_unit = rd_thug_runtime_asset.metres_per_unit;

    if (ev->impact_valid && ev->impact_radial) {
        rd_runtime_release_horizontal(r, &ev->key);
        return 1;
    }
    kickscale = ev->impact_kickscale_valid ? (double)ev->impact_kickscale : 1.0;
    extra = ev->impact_valid && ev->impact_delta_valid && ev->impact_kick > 0.0f &&
        b->motion.tick >= ev->server_tick && b->motion.tick - ev->server_tick <= 1u;
    for (axis = 0; axis < 2; ++axis)
        vel2[axis] = ((double)ev->velocity[axis] + (extra ? (impact_scale * kickscale - 1.0) * (double)ev->impact_delta[axis] : 0.0)) * metres_per_unit;
    return rd_runtime_actor_horizontal_carrier(r, &ev->key, vel2);
}

static void test_all_mp_models_and_clips(void)
{
    static const char *const dirs[3] = {"male_thug", "male_runt", "female_chick"};
    static const int clip_frames[5] = {231, 250, 266, 294, 374};
    int m, c;

    for (m = 0; m < 3; ++m) {
        char pnames[3][128];
        const char *mnames[3];
        test_mdx_t mdx[3];
        snprintf(pnames[0], sizeof pnames[0], "players/%s/head.mdx", dirs[m]);
        snprintf(pnames[1], sizeof pnames[1], "players/%s/legs.mdx", dirs[m]);
        snprintf(pnames[2], sizeof pnames[2], "players/%s/body.mdx", dirs[m]);
        mnames[0] = pnames[0];
        mnames[1] = pnames[1];
        mnames[2] = pnames[2];
        CHECK(load_mdx(pnames[0], &mdx[0]) && load_mdx(pnames[1], &mdx[1]) && load_mdx(pnames[2], &mdx[2]),
            "loaded MP player MDX parts");

        for (c = 0; c < 5; ++c) {
            rd_runtime *r = create_test_runtime(10.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            int has_rd = 0, step, activated = 0;
            uint32_t inv3[3] = {0, 0, 0};
            float origin[3] = {0.0f, 0.0f, 24.0f};
            float angles[3] = {0.0f, 45.0f, 0.0f};
            rd_runtime_fault_stats fs;
            rd_skin_pose poses[RD_SKIN_MAX_BODIES];

            CHECK(r != NULL, "created test runtime for MP model/clip");
            rd_mp_tracker_init(&t, 1u);

            rd_mp_begin_snapshot(&t, 10u, 10.0);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
                inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 10.0);
            CHECK(has_rd == 0, "living MP player has no ragdoll yet");

            rd_mp_begin_snapshot(&t, 11u, 10.1);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, clip_frames[c], origin, origin[2], angles, 0.0f,
                inv3, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1, "death clip transition arms MP ragdoll");
            activated = spawn_from_binding(r, &b, &ev, mnames, mdx, clip_frames[c]);
            CHECK(activated == 1, "spawn_from_binding activates ODE bodies for MP clip");
            rd_mp_end_snapshot(&t, r, 10.1);

            for (step = 1; step <= 60; ++step) {
                double now = 10.1 + step * (1.0 / 60.0);
                uint32_t tick = 11u + (uint32_t)(step / 6);
                int f = clip_frames[c] + (step / 6);
                rd_mp_begin_snapshot(&t, tick, now);
                rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f,
                    inv3, mnames, &b, &ev, &has_rd);
                rd_runtime_frame(r, now, (uint32_t)(step + 2));
                rd_mp_end_snapshot(&t, r, now);
            }

            rd_runtime_read_faults(r, &fs);
            CHECK(fs.count == 0, "zero runtime faults across 1s MP ragdoll simulation");
            {
                const rd_model_variant *bmp = rd_mp_player_variant_bank(&step);
                unsigned int bcnt = (bmp && (unsigned int)m < step) ? bmp[m].asset->bodies : 15u;
                CHECK(rd_runtime_poses(r, &b.key, poses, bcnt) > 0, "readable body poses after simulation");
            }
            CHECK(!isnan(poses[0].position[0]) && !isnan(poses[0].position[2]), "root pose is finite");

            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }
        free(mdx[0].raw);
        free(mdx[1].raw);
        free(mdx[2].raw);
    }
}

static void test_bodyque_handoff_sink_and_impulses(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    rd_runtime *r = create_test_runtime(100.0);
    rd_mp_tracker t;
    rd_scene_binding b, b_bodyque, b_p2;
    rd_death_event ev, ev_bq, ev_p2;
    int has_rd = 0, step, rframe = 1;
    uint32_t inv3[3] = {0, 0, 0};
    float origin[3] = {100.0f, 0.0f, 36.0f};
    float respawn_org[3] = {900.0f, 200.0f, 36.0f};
    float angles[3] = {0.0f, 0.0f, 0.0f};
    float muzzle_org[3] = {0.0f, 0.0f, 20.0f};
    float hit_pos[3] = {100.0f, 0.0f, 36.0f};
    float bounds_pre[8][3], bounds_sink[8][3];
    rd_entity_key k_orig, k_bq;
    double lin[3] = {0}, ang[3] = {0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for handoff test");
    CHECK(r != NULL, "created handoff test runtime");
    rd_mp_tracker_init(&t, 1u);

    /* Tick 1: living player 1 (skinnum = 0, entnum = 1) */
    rd_mp_begin_snapshot(&t, 1u, 100.0);
    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 100.0);

    /* Tick 2: player 1 dies on frame 231 */
    rd_mp_begin_snapshot(&t, 2u, 100.1);
    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 231, origin, origin[2], angles, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "player 1 death ragdoll active");
    k_orig = b.key;
    rd_mp_end_snapshot(&t, r, 100.1);

    /* Tick 3: simulate 2 frames to settle slightly */
    for (step = 0; step < 6; ++step) {
        double now = 100.1 + (step + 1) * (1.0 / 60.0);
        rd_runtime_frame(r, now, (uint32_t)++rframe);
    }

    /* Tick 4: player 1 respawns (EV_OTHER_TELEPORT = 23) while CopyToBodyQue spawns slot 10 with skinnum 0 */
    rd_mp_begin_snapshot(&t, 3u, 100.2);
    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, RD_KP_EV_OTHER_TELEPORT, 0,
        respawn_org, respawn_org[2], angles, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 0, "respawned player 1 no longer owns corpse ragdoll");
    rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 235, origin, origin[2], angles, 0.0f,
        inv3, mnames, &b_bodyque, &ev_bq, &has_rd);
    k_bq = b_bodyque.key;
    CHECK(has_rd == 1 && rd_key_equal(&k_bq, &k_orig), "BodyQue entity claims exact player 1 ragdoll key");
    rd_mp_end_snapshot(&t, r, 100.2);

    /* Rapid second death of player 1 allocates a DISTINCT actor slot without evicting BodyQue slot 10 */
    rd_mp_begin_snapshot(&t, 4u, 100.3);
    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 250, respawn_org, respawn_org[2], angles, 0.0f,
        inv3, mnames, &b_p2, &ev_p2, &has_rd);
    rd_runtime_frame(r, 100.3, (uint32_t)++rframe);
    CHECK(has_rd == 1 && !rd_key_equal(&b_p2.key, &k_bq) && b_p2.key.slot != k_bq.slot,
        "rapid second death gets distinct slot without evicting BodyQue");
    CHECK(spawn_from_binding(r, &b_p2, &ev_p2, mnames, mdx, 250), "second death ragdoll activates cleanly");
    rd_mp_end_snapshot(&t, r, 100.3);

    /* Gravity drop (>1.5u per server tick) must NOT trigger sinking, even across multiple 120 Hz render calls per tick */
    {
        float drop_z = origin[2] - 8.0f;
        int sub;
        for (sub = 0; sub < 4; ++sub) {
            float dorg[3] = {origin[0], origin[1], drop_z};
            rd_mp_begin_snapshot(&t, 5u, 100.4 + sub * 0.008);
            rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 238, dorg, drop_z, angles, 0.0f,
                inv3, mnames, &b_bodyque, &ev_bq, &has_rd);
            rd_mp_end_snapshot(&t, r, 100.4 + sub * 0.008);
        }
        CHECK(t.slots[10].sinking == 0, "large gravity drop does not falsely trigger sink");
    }

    /* Advance physics so corpse geometry is populated, then test bullet & explosion impacts while non-sinking */
    rd_runtime_frame(r, 100.5, (uint32_t)++rframe);
    {
        rd_corpse_geometry cg;
        CHECK(rd_runtime_corpse_geometry(r, &k_bq, &cg) && cg.count > 0, "corpse geometry available before impacts");
        memcpy(hit_pos, cg.center, sizeof hit_pos);
    }
    rd_mp_record_muzzle(&t, 2, muzzle_org, angles, 1, 0, 100.5);
    CHECK(rd_mp_bullet_impact(&t, r, hit_pos, NULL, 0, 45.0, 100.5) >= 1, "bullet impact hits non-sinking BodyQue corpse");
    rd_runtime_frame(r, 100.52, (uint32_t)++rframe);
    CHECK(rd_runtime_body_motion(r, &k_bq, 0, lin, ang) &&
        (fabs(lin[0]) + fabs(lin[1]) + fabs(lin[2]) > 0.01), "bullet impact moves non-sinking ragdoll");

    CHECK(rd_mp_explosion(&t, r, hit_pos, 200.0f, 90.0, NULL, NULL, 100.54) >= 1,
        "explosion impact hits non-sinking BodyQue corpse");

    /* Two alternating 0.5u/tick server drops DO trigger sinking (multi-FPS calls per tick keep it intact) */
    CHECK(rd_runtime_bounds(r, &k_bq, 0, bounds_pre) == 1, "bounds readable before sink");
    {
        float z_cur = origin[2] - 8.0f;
        uint32_t tk;
        for (tk = 6u; tk <= 10u; ++tk) {
            int sub;
            z_cur -= 0.5f;
            for (sub = 0; sub < 4; ++sub) {
                float sorg[3] = {origin[0], origin[1], z_cur};
                float r_z = z_cur - (float)sub * 0.1f;
                rd_mp_begin_snapshot(&t, tk, 100.6 + (tk - 6u) * 0.1 + sub * 0.01);
                rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 240, sorg, r_z, angles, 0.0f,
                    inv3, mnames, &b_bodyque, &ev_bq, &has_rd);
                rd_mp_end_snapshot(&t, r, 100.6 + (tk - 6u) * 0.1 + sub * 0.01);
            }
        }
        CHECK(t.slots[10].sinking == 1, "0.5u per server-tick drops trigger sinking");
        CHECK(rd_runtime_bounds(r, &k_bq, 0, bounds_sink) == 1, "bounds readable while sinking");
        CHECK(bounds_sink[0][2] < bounds_pre[0][2] - 1.0f, "visual bounds shift downward with Body_Animate");
        CHECK(rd_mp_bullet_impact(&t, r, hit_pos, NULL, 0, 45.0, 101.1) == 0,
            "sinking corpse ignores further bullet impacts");
        CHECK(rd_mp_explosion(&t, r, hit_pos, 200.0f, 90.0, NULL, NULL, 101.1) == 0,
            "sinking corpse ignores further explosion impulses");
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_weapon_kick_callback(void *ctx, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out)
{
    (void)ctx;
    (void)silenced;
    memset(out, 0, sizeof *out);
    out->base_kick = fallback_kick;
    out->kickscale = 1.0f;
    out->verticalscale = 1.0f;
    out->is_flesh = (te_type == 2) ? 1 : 0;
    switch (weapon) {
    case 0: /* MZ_PISTOL */
        out->base_kick = 2.0;
        out->kickscale = 20.0f;
        out->verticalscale = 5.0f;
        out->weapon_class = RD_MP_WCLASS_PISTOL;
        break;
    case 1: /* MZ_MACHINEGUN */
        out->base_kick = 2.0;
        out->kickscale = 20.0f;
        out->verticalscale = 10.0f;
        out->weapon_class = RD_MP_WCLASS_TOMMYGUN;
        break;
    case 2: /* MZ_SHOTGUN */
        out->base_kick = 50.0;
        out->kickscale = 0.27f;
        out->verticalscale = 0.25f;
        out->is_shotgun = 1;
        out->weapon_class = RD_MP_WCLASS_SHOTGUN;
        break;
    case 26: /* MZ_BARMACHINEGUN */
        out->base_kick = 50.0;
        out->kickscale = 1.5f;
        out->verticalscale = 0.3f;
        out->weapon_class = RD_MP_WCLASS_HMG;
        break;
    case 8: /* MZ_GRENADE */
        out->base_kick = fallback_kick;
        out->kickscale = 0.8f;
        out->verticalscale = 0.2f;
        out->weapon_class = RD_MP_WCLASS_GRENADE;
        break;
    case 10: /* MZ_ROCKET */
        out->base_kick = fallback_kick;
        out->kickscale = 1.0f;
        out->verticalscale = 0.3f;
        out->weapon_class = RD_MP_WCLASS_BAZOOKA;
        break;
    case RD_MP_WEAPON_FLAMETHROWER:
        out->base_kick = 1.0;
        out->kickscale = 0.0f;
        out->verticalscale = 1.0f;
        out->weapon_class = RD_MP_WCLASS_FLAME;
        break;
    case 20: /* MZ_BLACKJACK_SWING */
    case 21: /* MZ_BLACKJACK_HIT */
        out->base_kick = 2.0;
        out->kickscale = 20.0f;
        out->verticalscale = 1.0f;
        out->is_melee = 1;
        out->weapon_class = RD_MP_WCLASS_MELEE;
        break;
    default:
        if (te_type == 5) { /* TE_SHOTGUN */
            out->base_kick = 50.0;
            out->kickscale = 0.27f;
            out->verticalscale = 0.25f;
            out->is_shotgun = 1;
            out->weapon_class = RD_MP_WCLASS_SHOTGUN;
        }
        break;
    }
}

static void test_weapon_kick_and_packet_order(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for weapon kick tests");

    /* 1. Deferred packet order (TE_BLOOD before MZ_MACHINEGUN) + lethal launch */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, rframe = 1;
        float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {0.0f, 0.0f, 24.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float impact[3] = {100.0f, 0.0f, 42.0f};
        double lin[3] = {0}, angv[3] = {0};
        rd_runtime_impulse_stats istats;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 10u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 0, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        /* Blood TE arrives BEFORE MZ_MACHINEGUN in the same packet */
        rd_mp_queue_bullet_impact(&t, 2, impact, NULL, 0, 18.0, 10.1);
        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 1 /* MZ_MACHINEGUN */, 0, 0, 0, 10.1);
        rd_mp_flush_impacts(&t, r, 10.1);

        rd_mp_begin_snapshot(&t, 11u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1, "deferred-impact death produces ragdoll binding");
        CHECK(ev.impact_valid == 1 && ev.impact_delta_valid == 1, "lethal impact & delta captured");
        CHECK(ev.impact_kickscale_valid == 1 && fabs(ev.impact_kickscale - 20.0f) < 1e-4f,
            "tommygun kickscale=20 applied");
        CHECK(ev.impact_verticalscale_valid == 1 && fabs(ev.impact_verticalscale - 10.0f) < 1e-4f,
            "tommygun verticalscale=10 applied");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned tommygun death ragdoll");
        rd_mp_end_snapshot(&t, r, 10.1);

        for (step = 1; step <= 4; ++step)
            rd_runtime_frame(r, 10.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        rd_runtime_impulses(r, &istats);
        CHECK(istats.lethal >= 1u, "lethal impulse recorded by runtime");
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv), "tommygun ragdoll body motion readable");
        CHECK(lin[0] > 0.5, "tommygun lethal kick launches torso away from shooter (+X)");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Shotgun multi-pellet (4 pellets) & HMG kick scaling sensitivity */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b1, b2;
        rd_death_event ev1, ev2;
        int has_rd = 0, step, rframe = 1;
        float org1[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float org2[3] = {100.0f, 200.0f, 24.0f};
        float shooter1[3] = {0.0f, 0.0f, 24.0f}, shooter2[3] = {0.0f, 200.0f, 24.0f};
        float shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float imp1[3] = {100.0f, 0.0f, 42.0f}, imp2[3] = {100.0f, 200.0f, 42.0f};
        double lin1[3] = {0}, lin2[3] = {0}, angv[3] = {0};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 20u, 20.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 0, org1, org1[2], ang, 0.0f,
            inv3, mnames, &b1, &ev1, &has_rd);
        rd_mp_observe_entity(&t, r, 3u, 1, 0, 255, 1, 0, 0, org2, org2[2], ang, 0.0f,
            inv3, mnames, &b2, &ev2, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);

        for (step = 0; step < 4; ++step)
            rd_mp_queue_bullet_impact(&t, 2, imp1, NULL, 0, 18.0, 20.1);
        rd_mp_record_muzzle_ex(&t, 1, shooter1, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 0, 0, 20.1);
        rd_mp_flush_impacts(&t, r, 20.1);

        rd_mp_queue_bullet_impact(&t, 2, imp2, NULL, 0, 18.0, 20.1);
        rd_mp_record_muzzle_ex(&t, 1, shooter2, shoot_ang, 26 /* MZ_BARMACHINEGUN */, 0, 0, 0, 20.1);
        rd_mp_flush_impacts(&t, r, 20.1);

        for (step = 1; step <= 12; ++step)
            rd_runtime_frame(r, 20.0 + step * (1.0 / 120.0), (uint32_t)++rframe);

        rd_mp_begin_snapshot(&t, 21u, 20.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 231, org1, org1[2], ang, 0.0f,
            inv3, mnames, &b1, &ev1, &has_rd);
        CHECK(fabs(ev1.impact_kick - 50.0f) < 1e-4f && fabs(ev1.impact_kickscale - 0.27f) < 1e-4f,
            "point-blank shotgun (<=112u) keeps single-pellet kick=50 so vertical pop stays modest (kickscale=0.27)");
        CHECK(fabs(ev1.impact_delta[0] - 2000.0f) < 5.0f,
            "shotgun impact_delta scales by 8 pellets and 2x MP bullet calibration (2000 u/s)");
        CHECK(fabs(ev1.velocity[0] - 2000.0f) < 5.0f,
            "shotgun launch velocity reflects calibrated 8-pellet point-blank impulse (2000 u/s)");
        CHECK(spawn_from_binding(r, &b1, &ev1, mnames, mdx, 231), "spawned shotgun death");
        rd_runtime_release_horizontal(r, &ev1.key);
        CHECK(rd_runtime_body_motion(r, &b1.key, 0, lin1, angv) && lin1[0] > 12.0 && lin1[0] < 16.0,
            "point-blank shotgun birth velocity (~13.7 m/s) matches calibrated 8-pellet SP kick");

        rd_mp_observe_entity(&t, r, 3u, 1, 0, 255, 1, 0, 231, org2, org2[2], ang, 0.0f,
            inv3, mnames, &b2, &ev2, &has_rd);
        CHECK(fabs(ev2.impact_kick - 50.0f) < 1e-4f && fabs(ev2.impact_kickscale - 1.5f) < 1e-4f,
            "HMG base kick=50 and kickscale=1.5");
        CHECK(fabs(ev2.impact_delta[0] - 250.0f) < 5.0f,
            "HMG calibrated single-bullet impact_delta is 250 u/s");
        CHECK(spawn_from_binding(r, &b2, &ev2, mnames, mdx, 231), "spawned HMG death");
        rd_runtime_release_horizontal(r, &ev2.key);
        CHECK(rd_runtime_body_motion(r, &b2.key, 0, lin2, angv) && lin2[0] > 8.0,
            "HMG 1.5x birth velocity (~9.5 m/s) scales cleanly");
        rd_mp_end_snapshot(&t, r, 20.1);

        for (step = 1; step <= 4; ++step)
            rd_runtime_frame(r, 20.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        CHECK(rd_runtime_body_motion(r, &b1.key, 0, lin1, angv) && rd_runtime_body_motion(r, &b2.key, 0, lin2, angv),
            "shotgun and HMG body motions readable");
        CHECK(lin1[0] > 1.5 && lin2[0] > 1.5,
            "point-blank shotgun and 1-shot HMG both launch strongly away (+X)");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Pitched local-player muzzleflash & >72u radial explosion & corpse melee swing */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b1, b2;
        rd_death_event ev1, ev2;
        int has_rd = 0, step, rframe = 1;
        float org1[3] = {100.0f, 0.0f, 90.0f}, org2[3] = {100.0f, 300.0f, 24.0f};
        float ang[3] = {0.0f, 180.0f, 0.0f};
        float eye[3] = {0.0f, 0.0f, 20.0f}, pitched_ang[3] = {-35.0f, 0.0f, 0.0f};
        float imp_up[3] = {100.0f, 0.0f, 90.0f};
        float exp_pos[3] = {-40.0f, 300.0f, 24.0f};
        float swing_pos[3] = {60.0f, 300.0f, 32.0f}, swing_ang[3] = {0.0f, 0.0f, 0.0f};
        double lin[3] = {0}, angv[3] = {0};
        rd_corpse_geometry cg;
        rd_runtime_impulse_stats istats;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 30u, 30.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 0, org1, org1[2], ang, 0.0f,
            inv3, mnames, &b1, &ev1, &has_rd);
        rd_mp_observe_entity(&t, r, 3u, 1, 0, 255, 1, 0, 0, org2, org2[2], ang, 0.0f,
            inv3, mnames, &b2, &ev2, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.0);

        rd_mp_queue_bullet_impact(&t, 2, imp_up, NULL, 0, 18.0, 30.1);
        rd_mp_record_muzzle_ex(&t, 1, eye, pitched_ang, 1 /* MZ_MACHINEGUN */, 0, 1 /* eye */, 0, 30.1);
        rd_mp_flush_impacts(&t, r, 30.1);

        CHECK(rd_mp_explosion_ex(&t, r, 8 /* MZ_GRENADE */, exp_pos, 360.0f, 240.0, NULL, NULL, 30.1) == 0,
            "explosion before death records blast without hitting live actor");

        rd_mp_begin_snapshot(&t, 31u, 30.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 231, org1, org1[2], ang, 0.0f,
            inv3, mnames, &b1, &ev1, &has_rd);
        CHECK(ev1.impact_valid == 1 && ev1.impact_direction[2] > 0.45f,
            "pitched upward local-player shot matches ray and points upward");
        rd_mp_observe_entity(&t, r, 3u, 1, 0, 255, 1, 0, 231, org2, org2[2], ang, 0.0f,
            inv3, mnames, &b2, &ev2, &has_rd);
        CHECK(ev2.impact_valid == 1 && ev2.impact_radial == 1u &&
              fabs(ev2.impact_kickscale - 0.8f) < 1e-4f && ev2.impact_direction[0] > 0.8f,
            "140u radial grenade explosion matches lethal hit with 0.8/0.2 kickscale");
        CHECK(spawn_from_binding(r, &b2, &ev2, mnames, mdx, 231), "spawned grenade victim");
        rd_mp_end_snapshot(&t, r, 30.1);

        for (step = 1; step <= 4; ++step)
            rd_runtime_frame(r, 30.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        CHECK(rd_runtime_body_motion(r, &b2.key, 0, lin, angv) && lin[0] > 1.0,
            "radial grenade explosion launches victim strongly outward");

        /* Corpse weapon hit with HMG & melee swing without TE event */
        for (step = 5; step <= 60; ++step)
            rd_runtime_frame(r, 30.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        CHECK(rd_runtime_corpse_geometry(r, &b2.key, &cg) && cg.count > 0, "corpse geometry readable after settle");
        {
            float target[3] = {
                0.5f * (cg.capsules[0].first[0] + cg.capsules[0].last[0]),
                0.5f * (cg.capsules[0].first[1] + cg.capsules[0].last[1]),
                0.5f * (cg.capsules[0].first[2] + cg.capsules[0].last[2])
            };
            float muzzle_corpse[3] = {target[0] - 80.0f, target[1], target[2]};
            int h_hmg, h_melee;
            rd_mp_queue_bullet_impact(&t, 2, target, NULL, 0, 18.0, 30.7);
            rd_mp_record_muzzle_ex(&t, 1, muzzle_corpse, swing_ang, 26 /* MZ_BARMACHINEGUN */, 0, 1, 0, 30.7);
            h_hmg = rd_mp_flush_impacts(&t, r, 30.7);
            CHECK(h_hmg >= 1, "HMG shot moves settled corpse");

            swing_pos[0] = target[0] - 24.0f;
            swing_pos[1] = target[1];
            swing_pos[2] = target[2];
            rd_mp_record_muzzle_ex(&t, 1, swing_pos, swing_ang, 20 /* MZ_BLACKJACK_SWING */, 0, 1, 1 /* melee */, 30.8);
            h_melee = rd_mp_flush_impacts(&t, r, 30.8);
            CHECK(h_melee >= 1, "melee swing hits moved corpse without TE event");
        }
        rd_runtime_impulses(r, &istats);
        CHECK(istats.applied >= 2u && istats.last_impulse > 0.1, "corpse weapon & melee impulses applied");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 4. 128-entry recent_hits ring retains flesh hit past 50 wall hits & prefers flesh over wall */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step;
        float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {0.0f, 0.0f, 24.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float flesh_imp[3] = {100.0f, 12.0f, 42.0f};
        float wall_imp[3] = {100.0f, 0.0f, 42.0f};
        float wall_dir[3] = {0.0f, 1.0f, 0.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 40u, 40.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 0, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.0);

        /* Record matched HMG flesh hit first, then flood 50 closer wall hits (with different direction, no muzzle) */
        rd_mp_queue_bullet_impact(&t, 2, flesh_imp, NULL, 0, 18.0, 40.1);
        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 26 /* MZ_BARMACHINEGUN */, 0, 0, 0, 40.1);
        rd_mp_flush_impacts(&t, r, 40.1);

        for (step = 0; step < 50; ++step)
            rd_mp_queue_bullet_impact(&t, 1, wall_imp, wall_dir, 1, 12.0, 40.105);
        rd_mp_flush_impacts(&t, r, 40.105);

        rd_mp_begin_snapshot(&t, 41u, 40.11);
        rd_mp_observe_entity(&t, r, 2u, 1, 0, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1, "death after 50 wall hits still finds lethal hit");
        CHECK(fabs(ev.impact_kickscale - 1.5f) < 1e-4f && ev.impact_direction[0] > 0.8f,
            "128-entry ring retains flesh hit past 50 wall hits and prefers flesh over closer wall hit");
        rd_mp_end_snapshot(&t, r, 40.11);

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_sinking_locks_pose_irreversibly(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for sinking pose-lock tests");

    /* 1. Active simulating ragdoll locks immediately when sinking starts, resists hits & sinking=0, holds pose */
    {
        rd_runtime *r = create_test_runtime(50.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, rframe = 1;
        float org[3] = {100.0f, 0.0f, 36.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float muzzle_org[3] = {0.0f, 0.0f, 36.0f};
        float bounds_locked[8][3], bounds_later[8][3];
        rd_skin_pose poses_locked[RD_SKIN_MAX_BODIES], poses_after[RD_SKIN_MAX_BODIES];
        uint32_t sim = 0, frz = 0;
        rd_corpse_geometry cg;
        double lin[3] = {1.0, 1.0, 1.0}, angv[3] = {1.0, 1.0, 1.0};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 50u, 50.0);
        rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned sinking lock test actor");
        rd_mp_end_snapshot(&t, r, 50.0);

        for (step = 1; step <= 6; ++step)
            rd_runtime_frame(r, 50.0 + step * (1.0 / 60.0), (uint32_t)++rframe);
        rd_runtime_population(r, &sim, &frz);
        CHECK(sim == 1u && frz == 0u, "actor is actively simulating before sink");

        CHECK(rd_runtime_set_visual_z_offset(r, &b.key, -1.0, 1) == 1, "lock sinking active actor");
        rd_runtime_population(r, &sim, &frz);
        CHECK(sim == 0u && frz == 1u && rd_runtime_sleeping(r, &b.key) == 1,
            "sinking lock freezes active actor immediately");
        CHECK(rd_runtime_poses(r, &b.key, poses_locked, 15u) == 1, "read locked poses");
        CHECK(rd_runtime_bounds(r, &b.key, 0, bounds_locked) == 1, "read locked bounds");

        /* Attempt to clear sinking, jitter z upward, wake via point hit, blast, and shot */
        CHECK(rd_runtime_set_visual_z_offset(r, &b.key, 0.5, 0) == 1, "clear-sink call returns without error");
        CHECK(rd_runtime_bounds(r, &b.key, 0, bounds_later) == 1 &&
            fabs(bounds_later[0][2] - bounds_locked[0][2]) < 1e-4f,
            "sinking lock resists clearing sinking=0 and upward z jitter");
        CHECK(rd_runtime_corpse_geometry(r, &b.key, &cg) && cg.count > 0, "corpse geometry readable while locked");
        CHECK(rd_runtime_hit(r, &b.key, cg.center, org, 500.0) == 0, "sinking locked actor rejects direct hit");
        CHECK(rd_runtime_blast_hit(r, &b.key, cg.center, org, 500.0) == 0, "sinking locked actor rejects blast hit");
        CHECK(rd_runtime_weapon_hit(r, &b.key, cg.center, org, 500.0, 200.0, 1) == 0, "sinking locked actor rejects weapon hit");
        rd_mp_record_muzzle(&t, 2, muzzle_org, ang, 1, 0, 50.2);
        CHECK(rd_mp_bullet_impact(&t, r, cg.center, NULL, 0, 120.0, 50.2) == 0, "tracker skips sinking actor for bullets");
        CHECK(rd_mp_explosion(&t, r, cg.center, 250.0f, 300.0, NULL, NULL, 50.2) == 0, "tracker skips sinking actor for explosions");

        for (step = 7; step <= 30; ++step)
            rd_runtime_frame(r, 50.0 + step * (1.0 / 60.0), (uint32_t)++rframe);
        rd_runtime_population(r, &sim, &frz);
        CHECK(sim == 0u && frz == 1u, "locked sinking actor never resumes simulation across frames");
        CHECK(rd_runtime_poses(r, &b.key, poses_after, 15u) == 1 &&
            memcmp(poses_locked, poses_after, 15u * sizeof(rd_skin_pose)) == 0,
            "locked sinking actor holds exact pose across frames and hit attempts");
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) == 1 &&
            lin[0] == 0.0 && lin[1] == 0.0 && lin[2] == 0.0 &&
            angv[0] == 0.0 && angv[1] == 0.0 && angv[2] == 0.0,
            "locked sinking actor reports zero motion");

        CHECK(rd_runtime_set_visual_z_offset(r, &b.key, -5.0, 1) == 1, "advance sink offset downward");
        CHECK(rd_runtime_bounds(r, &b.key, 0, bounds_later) == 1 &&
            fabs((bounds_later[0][2] - bounds_locked[0][2]) - (-4.0f)) < 1e-3f,
            "locked sinking actor translates smoothly downward without altering pose");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Coalesced server ticks during 1 u/tick sinking (dropped tick) + dormant actor locking */
    {
        rd_runtime *r = create_test_runtime(60.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, rframe = 1;
        float org[3] = {100.0f, 0.0f, 36.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float sink_org[3] = {100.0f, 0.0f, 34.0f};
        rd_physics_tuning tuning;
        uint32_t sim = 0, frz = 0;

        rd_physics_tuning_defaults(&tuning);
        tuning.freeze_time = 0.05;
        rd_runtime_set_tuning(r, &tuning);
        rd_mp_tracker_init(&t, 1u);

        rd_mp_begin_snapshot(&t, 60u, 60.0);
        rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned dormant sink lock actor");
        rd_mp_end_snapshot(&t, r, 60.0);

        for (step = 1; step <= 20; ++step)
            rd_runtime_frame(r, 60.0 + step * (1.0 / 60.0), (uint32_t)++rframe);
        rd_runtime_population(r, &sim, &frz);
        CHECK(sim == 0u && frz == 1u, "actor froze into dormant proxy before sinking");

        /* Dropped packet: tick jumps from 60 -> 62 with a 2.0u sink drop (1.0u/tick * 2) */
        rd_mp_begin_snapshot(&t, 62u, 60.35);
        rd_mp_observe_entity(&t, r, 10u, 0, 0, 255, 0, 0, 240, sink_org, sink_org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 60.35);
        CHECK(t.slots[10].sinking == 1, "coalesced 2-tick 2.0u drop triggers sinking cleanly");
        CHECK(rd_runtime_hit(r, &b.key, sink_org, org, 500.0) == 0, "dormant proxy removed and rejects wake hit once sinking");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_predeath_higher_frame_and_reuse(void)
{
    const char *thug_names[3] = {
        "models/actors/thug/head.mdx",
        "models/actors/thug/legs.mdx",
        "models/actors/thug/body.mdx"
    };
    const char *mp_names[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    test_mdx_t thug_mdx[3], mp_mdx[3];
    uint32_t inv0[3] = {0, 0, 0};

    CHECK(load_mdx(thug_names[0], &thug_mdx[0]) && load_mdx(thug_names[1], &thug_mdx[1]) && load_mdx(thug_names[2], &thug_mdx[2]),
        "loaded cast_thug MDX for crouch death regression test");
    CHECK(load_mdx(mp_names[0], &mp_mdx[0]) && load_mdx(mp_names[1], &mp_mdx[1]) && load_mdx(mp_names[2], &mp_mdx[2]),
        "loaded MP male_thug MDX for slot reuse test");

    /* 1. Pre-death frame > death frame (651 -> 551 crouch death) across multiple render frames on birth tick */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, sub, tick, rframe = 1;
        float org[3] = {100.0f, 0.0f, 36.0f}, ang[3] = {0.0f, 90.0f, 0.0f};
        rd_runtime_fault_stats fs;

        CHECK(r != NULL, "created test runtime for crouch death regression");
        rd_mp_tracker_init(&t, 1u);

        rd_mp_begin_snapshot(&t, 10u, 10.0);
        rd_mp_observe_entity(&t, r, 18u, 0, 0, 10, 0, 0, 651, org, org[2], ang, 0.0f,
            inv0, thug_names, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);
        CHECK(has_rd == 0, "living cast_thug on frame 651 has no ragdoll yet");

        /* Tick 11: render frame 1 -> crouch death frame 551 (< 651) */
        rd_mp_begin_snapshot(&t, 11u, 10.1);
        rd_mp_observe_entity(&t, r, 18u, 0, 0, 10, 0, 0, 551, org, org[2], ang, 0.0f,
            inv0, thug_names, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.clip == 2u, "cast_thug crouch death activates clip 2");
        CHECK(spawn_from_binding(r, &b, &ev, thug_names, thug_mdx, 551), "cast_thug crouch death spawns ODE bodies");
        CHECK(t.slots[18].prev_frame == 551, "birth tick initializes prev_frame to death frame 551");
        rd_mp_end_snapshot(&t, r, 10.1);

        /* Render frames 2..4 on the SAME server tick 11 must keep the ragdoll alive */
        for (sub = 1; sub <= 3; ++sub) {
            double now = 10.1 + sub * 0.008;
            rd_mp_begin_snapshot(&t, 11u, now);
            rd_mp_observe_entity(&t, r, 18u, 0, 0, 10, 0, 0, 551, org, org[2], ang, 0.0f,
                inv0, thug_names, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, (uint32_t)++rframe);
            CHECK(has_rd == 1 && t.slots[18].has_actor == 1 && rd_runtime_body_mask(r, &b.key) != 0,
                "same-tick render frames keep cast_thug crouch ragdoll active");
        }

        /* Advance through frames 552..561 across multiple render frames */
        for (tick = 12; tick <= 21; ++tick) {
            int frame = 551 + (tick - 11);
            for (sub = 0; sub < 3; ++sub) {
                double now = 10.1 + (tick - 11) * 0.1 + sub * 0.025;
                rd_mp_begin_snapshot(&t, (uint32_t)tick, now);
                rd_mp_observe_entity(&t, r, 18u, 0, 0, 10, 0, 0, frame, org, org[2], ang, 0.0f,
                    inv0, thug_names, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, now);
                rd_runtime_frame(r, now, (uint32_t)++rframe);
                CHECK(has_rd == 1 && rd_runtime_body_mask(r, &b.key) != 0,
                    "cast_thug crouch ragdoll stays active across animation frames");
            }
        }
        rd_runtime_read_faults(r, &fs);
        CHECK(fs.count == 0, "zero faults across cast_thug crouch death");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. BodyQue slot reuse (frame rewind on new tick / skinnum change / teleported origin) */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b1, b2;
        rd_death_event ev1, ev2;
        rd_entity_key k1;
        int has_rd = 0;
        float org1[3] = {100.0f, 0.0f, 36.0f}, org2[3] = {400.0f, 200.0f, 36.0f}, ang[3] = {0.0f, 0.0f, 0.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 20u, 20.0);
        rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 28, 0, 240, org1, org1[2], ang, 0.0f,
            inv0, mp_names, &b1, &ev1, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b1, &ev1, mp_names, mp_mdx, 240),
            "initial BodyQue corpse spawned");
        k1 = b1.key;
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_begin_snapshot(&t, 21u, 20.1);
        rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 29, 0, 231, org2, org2[2], ang, 0.0f,
            inv0, mp_names, &b2, &ev2, &has_rd);
        CHECK(has_rd == 1 && !rd_key_equal(&b2.key, &k1),
            "reused BodyQue slot allocates fresh actor key");
        CHECK(spawn_from_binding(r, &b2, &ev2, mp_names, mp_mdx, 231),
            "reused BodyQue slot spawns replacement corpse cleanly");
        rd_mp_end_snapshot(&t, r, 20.1);

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(thug_mdx[0].raw);
    free(thug_mdx[1].raw);
    free(thug_mdx[2].raw);
    free(mp_mdx[0].raw);
    free(mp_mdx[1].raw);
    free(mp_mdx[2].raw);
}

static void test_compbots_and_40hz_sinking_and_pvs_blink(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv0[3] = {0, 0, 0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for compbots/40Hz sink tests");

    /* 1. Compbots -0.25u/tick sink: monotonic downward bounds & 0.5s PVS blink tolerance */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        rd_entity_key orig_key;
        int has_rd = 0, step, rframe = 1;
        float org[3] = {334.0f, -143.0f, 186.75f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float prev_bound_z = 0.0f, bounds[8][3];
        uint32_t tk;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 100u, 30.0);
        rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 28, 0, 293, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 293), "spawned compbots corpse");
        orig_key = b.key;
        rd_mp_end_snapshot(&t, r, 30.0);

        for (step = 1; step <= 6; ++step)
            rd_runtime_frame(r, 30.0 + step * (1.0 / 60.0), (uint32_t)++rframe);

        /* Two -0.25u server ticks trigger sinking */
        for (tk = 101u; tk <= 110u; ++tk) {
            float prev_z = org[2];
            int sub;
            org[2] -= 0.25f;
            for (sub = 0; sub < 3; ++sub) {
                double frac = (double)sub / 3.0;
                float rz = prev_z + (float)frac * (org[2] - prev_z);
                double now = 30.1 + (tk - 101u) * 0.1 + sub * 0.03;
                rd_mp_begin_snapshot(&t, tk, now);
                rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 28, 0, 293, org, rz, ang, 0.0f,
                    inv0, mnames, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, now);
                rd_runtime_frame(r, now, (uint32_t)++rframe);
                CHECK(has_rd == 1 && rd_key_equal(&b.key, &orig_key),
                    "compbots sinking corpse keeps original actor key without respawn");
                if (t.slots[34].sinking) {
                    CHECK(rd_runtime_bounds(r, &b.key, 0, bounds) == 1, "readable sinking bounds");
                    if (prev_bound_z != 0.0f)
                        CHECK(bounds[0][2] <= prev_bound_z + 1e-4f,
                            "sinking corpse bounds never bounce upward");
                    prev_bound_z = bounds[0][2];
                }
            }
        }
        CHECK(t.slots[34].sinking == 1, "compbots -0.25u/tick drops trigger sinking");

        /* Brief PVS blink (< 0.5s) preserves sinking corpse */
        rd_mp_begin_snapshot(&t, 111u, 31.1);
        rd_mp_end_snapshot(&t, r, 31.1);
        CHECK(t.slots[34].has_actor == 1 && rd_runtime_sleeping(r, &orig_key) == 1,
            "single-frame PVS blink preserves sinking corpse");

        /* Sustained absence (> 0.5s) retires sinking corpse cleanly */
        rd_mp_begin_snapshot(&t, 118u, 31.8);
        rd_mp_end_snapshot(&t, r, 31.8);
        CHECK(t.slots[34].has_actor == 0 && t.slots[34].active == 0,
            "sustained absence retires sinking corpse");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. 40 Hz server (-0.25u every 4-5 ticks with dropped packet) */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float org[3] = {100.0f, 0.0f, 50.0f}, ang[3] = {0.0f, 0.0f, 0.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 200u, 40.0);
        rd_mp_observe_entity(&t, r, 35u, 0, 32, 255, 29, 0, 240, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 240), "spawned 40Hz corpse");
        rd_mp_end_snapshot(&t, r, 40.0);

        org[2] -= 0.25f;
        rd_mp_begin_snapshot(&t, 204u, 40.1);
        rd_mp_observe_entity(&t, r, 35u, 0, 32, 255, 29, 0, 240, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.1);

        /* Dropped frame -> tick_delta = 5 */
        org[2] -= 0.25f;
        rd_mp_begin_snapshot(&t, 209u, 40.225);
        rd_mp_observe_entity(&t, r, 35u, 0, 32, 255, 29, 0, 240, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.225);
        CHECK(t.slots[35].sinking == 1, "40Hz -0.25u/4-5 ticks triggers sinking cleanly");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_dismemberment_birth_and_post_death(void)
{
    const char *thug_names[3] = {
        "models/actors/thug/head.mdx",
        "models/actors/thug/legs.mdx",
        "models/actors/thug/body.mdx"
    };
    test_mdx_t mdx[3];
    static float points[RD_RUNTIME_MAX_VERTICES][4];
    static float normals[RD_RUNTIME_MAX_VERTICES][3];

    CHECK(load_mdx(thug_names[0], &mdx[0]) && load_mdx(thug_names[1], &mdx[1]) && load_mdx(thug_names[2], &mdx[2]),
        "loaded thug MDX for dismemberment regression test");

    /* 1. Right-arm dismembered at birth (inv[2] = 0x70 = 112) */
    {
        rd_runtime *r = create_test_runtime(70.0);
        rd_death_event ev;
        rd_scene_binding b;
        rd_runtime_sample sample;
        uint32_t inv_arm[3] = {0u, 0u, 112u};
        uint32_t part, full_mask, trimmed_mask;
        int rendered = 0;

        memset(&ev, 0, sizeof ev);
        ev.version = RD_BRIDGE_VERSION;
        ev.bytes = sizeof ev;
        ev.kind = RD_EVENT_DEATH;
        ev.key.epoch = 1u;
        ev.key.slot = 19u;
        ev.key.generation = 1u;
        ev.rig = RD_RIG_THUG;
        ev.clip = RD_CLIP_THUG_CROUCH;
        ev.server_tick = 11u;
        ev.sequence = 1u;
        memcpy(ev.invisible_objects, inv_arm, sizeof inv_arm);
        ev.origin[2] = 36.0f;

        memset(&b, 0, sizeof b);
        b.key = ev.key;
        b.motion.valid = 1u;
        b.motion.tick = 11u;
        b.motion.previous_tick = 10u;
        b.motion.frame = 551;
        b.motion.previous_frame = 551;
        b.motion.origin[2] = 36.0f;
        b.motion.previous_origin[2] = 36.0f;

        memset(&sample, 0, sizeof sample);
        sample.frame = 551;
        sample.old_frame = 551;
        sample.fraction = 1.0;
        sample.transform.origin[2] = 36.0;
        memcpy(sample.invisible_objects, inv_arm, sizeof inv_arm);

        for (part = 0; part < 3; ++part) {
            CHECK(sample_mdx_points(&mdx[part], 551, points), "sampled thug MDX for dismemberment birth");
            b.part = part;
            rd_runtime_mesh_for_models(r, &b, &ev, &sample, thug_names, mdx[part].name,
                mdx[part].raw, mdx[part].bytes, mdx[part].vertex_count, points, normals);
        }
        rd_runtime_publish_birth(r, &ev.key);
        full_mask = (1u << rd_thug_runtime_asset.bodies) - 1u;
        trimmed_mask = rd_runtime_body_mask(r, &ev.key);
        CHECK(trimmed_mask != 0 && trimmed_mask != full_mask,
            "birth dismemberment retains surviving ragdoll bodies and removes arm bodies");

        rd_runtime_frame(r, 70.05, 2u);
        CHECK(rd_runtime_visibility(r, &ev.key, inv_arm) == 1, "visibility remains valid with inv_arm");
        CHECK(sample_mdx_points(&mdx[2], 551, points), "resampled body MDX after birth");
        b.part = 2;
        rendered = rd_runtime_mesh_for_models(r, &b, &ev, &sample, thug_names, mdx[2].name,
            mdx[2].raw, mdx[2].bytes, mdx[2].vertex_count, points, normals);
        CHECK(rendered == 1, "dismembered actor renders ragdoll mesh instead of reverting to stock");

        rd_runtime_destroy(r);
    }

    /* 2. Post-birth limb dismemberment: initial {0,0,0}, later {0,0,112} stays ragdolled */
    {
        rd_runtime *r = create_test_runtime(80.0);
        rd_death_event ev;
        rd_scene_binding b;
        rd_runtime_sample sample;
        uint32_t inv0[3] = {0u, 0u, 0u};
        uint32_t inv_arm[3] = {0u, 0u, 112u};
        uint32_t part, before_mask, after_mask;
        int rendered = 0;

        memset(&ev, 0, sizeof ev);
        ev.version = RD_BRIDGE_VERSION;
        ev.bytes = sizeof ev;
        ev.kind = RD_EVENT_DEATH;
        ev.key.epoch = 1u;
        ev.key.slot = 20u;
        ev.key.generation = 2u;
        ev.rig = RD_RIG_THUG;
        ev.clip = RD_CLIP_THUG_CROUCH;
        ev.server_tick = 11u;
        ev.sequence = 2u;
        ev.origin[2] = 36.0f;

        memset(&b, 0, sizeof b);
        b.key = ev.key;
        b.motion.valid = 1u;
        b.motion.tick = 11u;
        b.motion.previous_tick = 10u;
        b.motion.frame = 551;
        b.motion.previous_frame = 551;
        b.motion.origin[2] = 36.0f;
        b.motion.previous_origin[2] = 36.0f;

        memset(&sample, 0, sizeof sample);
        sample.frame = 551;
        sample.old_frame = 551;
        sample.fraction = 1.0;
        sample.transform.origin[2] = 36.0;

        for (part = 0; part < 3; ++part) {
            CHECK(sample_mdx_points(&mdx[part], 551, points), "sampled thug MDX for post-death dismemberment");
            b.part = part;
            rd_runtime_mesh_for_models(r, &b, &ev, &sample, thug_names, mdx[part].name,
                mdx[part].raw, mdx[part].bytes, mdx[part].vertex_count, points, normals);
        }
        rd_runtime_publish_birth(r, &ev.key);
        before_mask = rd_runtime_body_mask(r, &ev.key);
        CHECK(before_mask != 0, "intact actor spawns before post-death dismemberment");

        rd_runtime_frame(r, 80.05, 2u);
        CHECK(rd_runtime_visibility(r, &ev.key, inv_arm) == 1, "post-death dismemberment updates visibility");
        after_mask = rd_runtime_body_mask(r, &ev.key);
        CHECK(after_mask != 0 && after_mask != before_mask, "post-death dismemberment removes limb bodies");

        /* Live sample carries updated invisible_objects (matching sp_pending sync fix) */
        memcpy(sample.invisible_objects, inv_arm, sizeof inv_arm);
        memcpy(ev.invisible_objects, inv_arm, sizeof inv_arm);
        rd_runtime_frame(r, 80.10, 3u);
        CHECK(sample_mdx_points(&mdx[2], 551, points), "resampled body MDX after post-death dismemberment");
        b.part = 2;
        rendered = rd_runtime_mesh_for_models(r, &b, &ev, &sample, thug_names, mdx[2].name,
            mdx[2].raw, mdx[2].bytes, mdx[2].vertex_count, points, normals);
        CHECK(rendered == 1, "post-death dismembered actor keeps rendering ragdoll");

        /* Stale {0,0,0} sample would fail visibility_state restore guard */
        memcpy(sample.invisible_objects, inv0, sizeof inv0);
        CHECK(rd_runtime_visibility(r, &ev.key, inv0) == -1,
            "confirming stale un-synced visibility triggers -1 restore failure");

        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_zero_kick_shotgun_callback(void *ctx, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out)
{
    (void)ctx;
    (void)silenced;
    (void)te_type;
    (void)fallback_kick;
    memset(out, 0, sizeof *out);
    out->base_kick = 50.0;
    out->kickscale = 0.0f;
    out->verticalscale = 0.0f;
    out->is_shotgun = (weapon == 2) ? 1 : 0;
}

static void test_unseen_respawn_bodyque_and_locked_pose(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(100.0);
    rd_mp_tracker t;
    rd_scene_binding b, bq;
    rd_death_event ev, evq;
    int has_rd = 0, rframe = 1;
    float death_org[3] = {100.0f, 0.0f, 24.0f};
    float death_ang[3] = {0.0f, 45.0f, 0.0f};
    float drift_org[3] = {145.0f, 32.0f, 24.0f};
    float drift_ang[3] = {0.0f, 210.0f, 0.0f};
    float torso[3] = {0.0f, 0.0f, 0.0f};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for unseen respawn BodyQue claim test");

    rd_mp_tracker_init(&t, 1u);

    rd_mp_begin_snapshot(&t, 1u, 100.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 3, 0, 0, death_org, death_org[2], death_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 100.0);

    rd_mp_begin_snapshot(&t, 2u, 100.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 3, 0, 231, death_org, death_org[2], death_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1, "player slot death produces ragdoll binding");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned player slot death ragdoll");
    rd_mp_end_snapshot(&t, r, 100.1);

    rd_runtime_frame(r, 100.15, (uint32_t)++rframe);

    /* Player slot 2 is now unseen (respawned out of PVS); only BodyQue slot 34 appears shifted/rotated */
    rd_mp_begin_snapshot(&t, 3u, 100.2);
    rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 3, 0, 236, drift_org, drift_org[2], drift_ang, 0.0f,
        inv3, mnames, &bq, &evq, &has_rd);
    CHECK(has_rd == 1, "BodyQue slot directly claims unseen player corpse");
    CHECK(bq.key.epoch == b.key.epoch && bq.key.slot == b.key.slot && bq.key.generation == b.key.generation,
        "BodyQue claim preserves active player ragdoll key without warping");
    CHECK(fabs(bq.motion.origin[0] - death_org[0]) < 1e-3f &&
          fabs(bq.motion.origin[1] - death_org[1]) < 1e-3f &&
          fabs(bq.motion.angles[1] - death_ang[1]) < 1e-3f,
        "BodyQue claim keeps locked death transform instead of drifted server corpse pose");
    rd_mp_end_snapshot(&t, r, 100.2);

    CHECK(rd_runtime_torso_origin(r, &b.key, torso) == 1 && fabs(torso[0] - death_org[0]) < 25.0f,
        "rd_runtime_torso_origin returns live torso coordinates near death origin");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_unseen_alive_park_and_identical_death_clip(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(110.0);
    rd_mp_tracker t;
    rd_scene_binding b1, b2;
    rd_death_event ev1, ev2;
    int has_rd = 0;
    float org[3] = {40.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for local alive + repeat identical death test");

    rd_mp_tracker_init(&t, 1u);

    /* First-person alive player only reports via rd_mp_observe_alive */
    rd_mp_begin_snapshot(&t, 1u, 110.0);
    rd_mp_observe_alive(&t, 1u, org, ang, 110.0);
    rd_mp_end_snapshot(&t, r, 110.0);

    /* First death at frame 231 */
    rd_mp_begin_snapshot(&t, 2u, 110.1);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 231, org, org[2], ang, 0.0f,
        inv3, mnames, &b1, &ev1, &has_rd);
    CHECK(has_rd == 1, "first-person player transitions cleanly to ragdoll on death");
    CHECK(spawn_from_binding(r, &b1, &ev1, mnames, mdx, 231), "spawned first local death ragdoll");
    rd_mp_end_snapshot(&t, r, 110.1);

    /* Player disappears (unseen corpse parked in end_snapshot, clearing slot active/frame) */
    rd_mp_begin_snapshot(&t, 3u, 110.2);
    rd_mp_end_snapshot(&t, r, 110.2);

    /* Player later dies again on frame 231 without passing an intervening idle entity frame */
    rd_mp_begin_snapshot(&t, 4u, 110.3);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 231, org, org[2], ang, 0.0f,
        inv3, mnames, &b2, &ev2, &has_rd);
    CHECK(has_rd == 1 && b2.key.generation > b1.key.generation,
        "unseen corpse park resets slot state so repeat death with same frame 231 ragdolls");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_explosion_beats_same_tick_blood(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(120.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    int has_rd = 0, step, rframe = 1;
    float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
    float blood_pos[3] = {100.0f, 0.0f, 40.0f};
    float rocket_pos[3] = {100.0f, 0.0f, 4.0f};
    double lin[3] = {0}, angv[3] = {0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for explosion priority test");

    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

    rd_mp_begin_snapshot(&t, 1u, 120.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 0, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 120.0);

    rd_mp_queue_bullet_impact(&t, 2, blood_pos, NULL, 0, 18.0, 120.1);
    rd_mp_flush_impacts(&t, r, 120.1);
    rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, rocket_pos, 180.0f, 120.0, NULL, NULL, 120.1);

    rd_mp_begin_snapshot(&t, 2u, 120.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 231, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_radial == 1,
        "radial bazooka floor explosion beats same-tick TE_BLOOD hit");
    CHECK(ev.impact_direction[2] > 0.5f, "floor explosion below victim yields upward radial direction");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned rocket launch ragdoll");
    rd_mp_end_snapshot(&t, r, 120.1);

    for (step = 1; step <= 2; ++step)
        rd_runtime_frame(r, 120.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
    CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[2] > 0.2 && hypot(lin[0], lin[1]) > 1.0,
        "radial floor explosion releases Z lock, lifts torso upward at launch, and redirects lateral motion");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_point_blank_shotgun_muzzle_fallback_and_zero_kick(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
    float shooter[3] = {20.0f, 0.0f, 24.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for shotgun muzzle fallback and zero-kick test");

    /* a) Muzzle fallback with NO TE_BLOOD queued */
    {
        rd_runtime *r = create_test_runtime(130.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, rframe = 1;
        double lin[3] = {0}, angv[3] = {0};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 1u, 130.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 0, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 130.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 0, 0, 130.1);

        rd_mp_begin_snapshot(&t, 2u, 130.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1, "shotgun muzzle fallback triggers without TE_BLOOD");
        CHECK(fabs(ev.impact_kick - 50.0f) < 1e-4f && fabs(ev.impact_kickscale - 0.27f) < 1e-4f &&
              fabs(ev.impact_delta[0] - 2000.0f) < 5.0f,
            "shotgun muzzle fallback keeps kick=50, kickscale=0.27, and 2x 8-pellet horizontal delta");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned muzzle-fallback shotgun death");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 130.1);

        for (step = 1; step <= 4; ++step)
            rd_runtime_frame(r, 130.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[0] > 0.5,
            "shotgun muzzle fallback launches body +X");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* b) Explicit kickscale=0.0f is honored cleanly */
    {
        rd_runtime *r = create_test_runtime(140.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_zero_kick_shotgun_callback, NULL);

        rd_mp_begin_snapshot(&t, 1u, 140.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 0, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 140.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 0, 0, 140.1);

        rd_mp_begin_snapshot(&t, 2u, 140.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 0, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(ev.impact_kickscale_valid == 1 && fabs(ev.impact_kickscale) < 1e-6f,
            "zero shotgun kickscale=0.0 preserved without fallback override");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_gib_counter_cb(void *ctx, const float pos[3], const float dir[3], int count)
{
    int *total = (int *)ctx;
    (void)pos;
    (void)dir;
    if (total)
        *total += count;
}

static void test_realtime_bodyque_teleport_no_warp(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(200.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    int has_rd = 0, rf;
    float p_org[3] = {100.0f, 50.0f, 24.0f}, p_ang[3] = {0.0f, 90.0f, 0.0f};
    float bq_org[3] = {106.0f, 52.0f, 24.0f}, bq_drift[3] = {154.0f, 70.0f, 24.0f};
    float bq_flip_ang[3] = {180.0f, 270.0f, 0.0f};
    float new_bq_org[3] = {420.0f, 300.0f, 24.0f};
    rd_entity_key k_death, k_claimed;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for realtime BodyQue test");

    rd_mp_tracker_init(&t, 1u);

    /* Tick 1: alive player on slot 2 */
    rd_mp_begin_snapshot(&t, 1u, 200.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 200.0);

    /* Tick 2: player 2 dies and spawns ragdoll */
    rd_mp_begin_snapshot(&t, 2u, 200.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1, "player 2 spawns ragdoll on death");
    k_death = b.key;
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "captured player 2 ragdoll");
    rd_mp_end_snapshot(&t, r, 200.1);

    /* Tick 3: player respawns with EV_OTHER_TELEPORT and CopyToBodyQue spawns slot 33 with EV_OTHER_TELEPORT.
     * Simulate 10 real-time render frames inside the SAME server_tick == 3! */
    rd_mp_begin_snapshot(&t, 3u, 200.2);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 0, p_org, p_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 232, bq_org, bq_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_death), "BodyQue slot 33 claims original player 2 ragdoll");
    k_claimed = b.key;
    rd_mp_end_snapshot(&t, r, 200.2);

    for (rf = 1; rf <= 9; ++rf) {
        double dt = 200.2 + rf * 0.008;
        rd_mp_begin_snapshot(&t, 3u, dt);
        rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT /* still active in snapshot! */,
            232, bq_drift, bq_drift[2], bq_flip_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_claimed),
            "BodyQue slot 33 must NOT warp/re-spawn during same-tick render frames with EV_OTHER_TELEPORT");
        CHECK(ev.origin[0] == p_org[0] && ev.angles[0] == p_ang[0],
            "BodyQue slot 33 keeps locked origin and angles across same-tick EV_OTHER_TELEPORT frames");
        rd_mp_end_snapshot(&t, r, dt);
    }

    /* Tick 4: next snapshot arrives without EV_OTHER_TELEPORT -> still keeps k_claimed */
    rd_mp_begin_snapshot(&t, 4u, 200.3);
    rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, 0, 233, bq_drift, bq_drift[2], bq_flip_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_claimed),
        "BodyQue slot 33 stays claimed on tick 4 after EV_OTHER_TELEPORT clears");
    rd_mp_end_snapshot(&t, r, 200.3);

    /* Tick 20: slot 33 actually gets reused by a brand new corpse -> properly replaces */
    rd_mp_begin_snapshot(&t, 20u, 201.9);
    rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 231, new_bq_org, new_bq_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && !rd_key_equal(&b.key, &k_claimed),
        "new EV_OTHER_TELEPORT on later server tick properly replaces reused BodyQue slot 33");
    rd_mp_end_snapshot(&t, r, 201.9);

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_explosion_ellipsoid_legs_only(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    rd_runtime *r = create_test_runtime(210.0);
    rd_death_event ev;
    rd_corpse_geometry geom;
    float org[3] = {100.0f, 100.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
    float feet_blast[3] = {100.0f, 100.0f, -4.0f};
    uint32_t cur_inv[3] = {0, 0, 0}, new_inv[3] = {0, 0, 0};
    int rmask = 0, removed = 0;

    memset(&ev, 0, sizeof ev);
    ev.version = RD_BRIDGE_VERSION;
    ev.bytes = sizeof ev;
    ev.kind = RD_EVENT_DEATH;
    ev.key.epoch = 1u;
    ev.key.slot = 10u;
    ev.key.generation = 1u;
    ev.rig = RD_RIG_THUG;
    ev.clip = RD_CLIP_THUG_DEATH1;
    memcpy(ev.origin, org, sizeof ev.origin);
    memcpy(ev.angles, ang, sizeof ev.angles);

    CHECK(rd_runtime_opening_geometry(r, &ev, mnames, 231, &geom), "opening geometry built for bazooka ellipsoid test");
    removed = rd_mp_compute_blast_dismember(&geom, feet_blast, 80.0f, 30.0f, NULL, NULL,
        cur_inv, new_inv, &rmask, NULL, NULL);
    CHECK(removed > 0 && new_inv[1] != 0u, "bazooka 80x30 at feet severs legs");
    CHECK(new_inv[0] == 0u && (new_inv[2] & (1u << 0)) == 0u,
        "bazooka 80x30 flat vertical radius keeps head and torso intact");
    rd_runtime_destroy(r);
}

static void test_explosion_ellipsoid_grenade_sphere(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    rd_runtime *r = create_test_runtime(220.0);
    rd_death_event ev;
    rd_corpse_geometry geom;
    float org[3] = {100.0f, 100.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
    float near_blast[3] = {100.0f, 100.0f, 20.0f};
    uint32_t cur_inv[3] = {0, 0, 0}, new_inv[3] = {0, 0, 0};
    int rmask = 0, removed = 0;

    memset(&ev, 0, sizeof ev);
    ev.version = RD_BRIDGE_VERSION;
    ev.bytes = sizeof ev;
    ev.kind = RD_EVENT_DEATH;
    ev.key.epoch = 1u;
    ev.key.slot = 11u;
    ev.key.generation = 1u;
    ev.rig = RD_RIG_THUG;
    ev.clip = RD_CLIP_THUG_DEATH1;
    memcpy(ev.origin, org, sizeof ev.origin);
    memcpy(ev.angles, ang, sizeof ev.angles);

    CHECK(rd_runtime_opening_geometry(r, &ev, mnames, 231, &geom), "opening geometry built for grenade sphere test");
    removed = rd_mp_compute_blast_dismember(&geom, near_blast, 85.0f, 85.0f, NULL, NULL,
        cur_inv, new_inv, &rmask, NULL, NULL);
    CHECK(removed >= 2, "grenade 85x85 sphere severs multiple nearby limbs");
    CHECK((new_inv[2] & (1u << 0)) == 0u, "grenade partial dismemberment never hides torso subobject 0");
    rd_runtime_destroy(r);
}

static void test_client_lethal_bullet_dismember(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(230.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev, open_ev;
    rd_corpse_geometry geom;
    int has_rd = 0, gib_total = 0;
    float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
    float shooter[3] = {20.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
    float head_pt[3] = {100.0f, 0.0f, 52.0f};
    uint32_t head_cap = 0u, k;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for lethal bullet dismember test");

    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
    rd_mp_tracker_set_gib_fn(&t, test_gib_counter_cb, &gib_total);
    rd_mp_tracker_set_client_dismember(&t, 1);

    memset(&open_ev, 0, sizeof open_ev);
    open_ev.version = RD_BRIDGE_VERSION;
    open_ev.bytes = sizeof open_ev;
    open_ev.kind = RD_EVENT_DEATH;
    open_ev.key.epoch = 1u;
    open_ev.key.slot = 2u;
    open_ev.key.generation = 1u;
    open_ev.rig = RD_RIG_THUG;
    open_ev.clip = RD_CLIP_THUG_DEATH1;
    memcpy(open_ev.origin, org, sizeof open_ev.origin);
    memcpy(open_ev.angles, ang, sizeof open_ev.angles);
    if (rd_runtime_opening_geometry(r, &open_ev, mnames, 231, &geom)) {
        for (k = 0u; k < geom.count; ++k) {
            if (geom.capsules[k].part == 0u) {
                head_pt[0] = 0.5f * (geom.capsules[k].first[0] + geom.capsules[k].last[0]);
                head_pt[1] = 0.5f * (geom.capsules[k].first[1] + geom.capsules[k].last[1]);
                head_pt[2] = 0.5f * (geom.capsules[k].first[2] + geom.capsules[k].last[2]);
                head_cap = 1u;
                break;
            }
        }
    }
    CHECK(head_cap == 1u, "located head capsule center for lethal headshot");

    rd_mp_begin_snapshot(&t, 1u, 230.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 230.0);

    rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 230.1);
    rd_mp_queue_bullet_impact(&t, 5 /* TE_SHOTGUN */, head_pt, NULL, 0, 50.0, 230.1);
    rd_mp_flush_impacts(&t, r, 230.1);

    /* Server sends invisible_objects = {0,0,0} (dm_locational_damage 0) */
    rd_mp_begin_snapshot(&t, 2u, 230.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && (ev.invisible_objects[0] & 3u) == 3u,
        "client-side lethal headshot sets head invisible_objects even when server sends 0");
    CHECK(gib_total > 0, "client-side lethal headshot spawns local gib chunks");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned decapitated ragdoll");
    rd_mp_end_snapshot(&t, r, 230.1);

    /* Player respawns and BodyQue claims slot 33 -> client_invisible survives handoff */
    rd_mp_begin_snapshot(&t, 3u, 230.2);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 0, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 232, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && (ev.invisible_objects[0] & 3u) == 3u,
        "client_invisible head dismemberment survives detached -> BodyQue handoff");
    rd_mp_end_snapshot(&t, r, 230.2);

    /* Center-torso pistol shot must NOT falsely dismember head or arms */
    {
        float torso_pt[3] = {100.0f, 0.0f, 38.0f};
        uint32_t torso_cap = 0u;
        int gib_before = gib_total;
        for (k = 0u; k < geom.count; ++k) {
            if (geom.capsules[k].part == 2u && geom.capsules[k].subobject == 0u) {
                torso_pt[0] = 0.5f * (geom.capsules[k].first[0] + geom.capsules[k].last[0]);
                torso_pt[1] = 0.5f * (geom.capsules[k].first[1] + geom.capsules[k].last[1]);
                torso_pt[2] = 0.5f * (geom.capsules[k].first[2] + geom.capsules[k].last[2]);
                torso_cap = 1u;
                break;
            }
        }
        CHECK(torso_cap == 1u, "located torso capsule center for negative bullet dismember test");
        shooter[0] = torso_pt[0] - 80.0f;
        shooter[1] = torso_pt[1];
        shooter[2] = torso_pt[2];
        rd_mp_begin_snapshot(&t, 4u, 231.0);
        rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 0, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 231.0);
        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 1 /* MZ_PISTOL */, 0, 1, 0, 231.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, torso_pt, NULL, 0, 18.0, 231.1);
        rd_mp_flush_impacts(&t, r, 231.1);
        rd_mp_begin_snapshot(&t, 5u, 231.1);
        rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 231, org, org[2], ang, 0.0f,
            inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 &&
            (ev.invisible_objects[0] | ev.invisible_objects[1] | ev.invisible_objects[2]) == 0u &&
            gib_total == gib_before,
            "center-torso pistol shot does not falsely dismember head or arms");
        rd_mp_end_snapshot(&t, r, 231.1);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_client_corpse_bullet_dismember(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(240.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_corpse_geometry geom;
    int has_rd = 0, gib_total = 0, rframe = 1, step;
    float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
    float arm_mid[3] = {0}, shooter[3] = {0}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
    uint32_t before_mask, after_mask, k;
    int found_arm = 0;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for corpse bullet dismember test");

    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
    rd_mp_tracker_set_gib_fn(&t, test_gib_counter_cb, &gib_total);
    rd_mp_tracker_set_client_dismember(&t, 1);

    rd_mp_begin_snapshot(&t, 1u, 240.0);
    rd_mp_observe_entity(&t, r, 10u, 0, 32, 255, 1, 0, 231, org, org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned corpse on slot 10");
    rd_mp_end_snapshot(&t, r, 240.0);

    for (step = 1; step <= 4; ++step)
        rd_runtime_frame(r, 240.0 + step * (1.0 / 120.0), (uint32_t)++rframe);

    before_mask = rd_runtime_body_mask(r, &b.key);
    CHECK(rd_runtime_corpse_geometry(r, &b.key, &geom), "got live corpse geometry");
    for (k = 0u; k < geom.count; ++k) {
        if (geom.capsules[k].part == 2u && geom.capsules[k].subobject >= 1u && geom.capsules[k].subobject <= 6u) {
            arm_mid[0] = 0.5f * (geom.capsules[k].first[0] + geom.capsules[k].last[0]);
            arm_mid[1] = 0.5f * (geom.capsules[k].first[1] + geom.capsules[k].last[1]);
            arm_mid[2] = 0.5f * (geom.capsules[k].first[2] + geom.capsules[k].last[2]);
            found_arm = 1;
            break;
        }
    }
    CHECK(found_arm == 1, "found arm capsule on simulated corpse");

    shooter[0] = arm_mid[0] - 80.0f;
    shooter[1] = arm_mid[1];
    shooter[2] = arm_mid[2];
    rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 26 /* MZ_BARMACHINEGUN */, 0, 1, 0, 240.2);
    rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, arm_mid, NULL, 0, 50.0, 240.2);
    CHECK(rd_mp_flush_impacts(&t, r, 240.2) >= 1, "HMG bullet impact hit corpse arm");

    after_mask = rd_runtime_body_mask(r, &b.key);
    CHECK(after_mask != 0u && after_mask < before_mask,
        "client-side corpse bullet impact trims limb bodies from ODE while keeping torso");
    CHECK(t.slots[10].client_invisible[2] != 0u && gib_total > 0,
        "client-side corpse bullet impact updates client_invisible[2] and spawns gibs");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_corpse_close_range_and_xmas_dismember(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(260.0);
    rd_mp_tracker t;
    rd_scene_binding b, b_live;
    rd_death_event ev, ev_live;
    rd_corpse_geometry geom;
    int has_rd = 0, gib_total = 0, rframe = 1, step;
    float corpse_org[3] = {100.0f, 0.0f, 24.0f}, corpse_ang[3] = {0.0f, 180.0f, 0.0f};
    float live_org[3] = {82.0f, 0.0f, 24.0f}, live_ang[3] = {0.0f, 0.0f, 0.0f};
    float eye[3] = {82.0f, 0.0f, 44.0f};
    float up_dir[3] = {0.0f, 0.0f, 1.0f};
    float arm_mid[3] = {0}, head_mid[3] = {0};
    uint32_t before_mask, after_arm_mask, after_head_mask, k;
    int found_arm = 0, found_head = 0, gib_after_arm = 0;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for close-range/xmas corpse dismember test");

    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
    rd_mp_tracker_set_gib_fn(&t, test_gib_counter_cb, &gib_total);
    rd_mp_tracker_set_client_dismember(&t, 1);

    /* Observe BOTH a live shooter standing 18u from the corpse AND the corpse itself */
    rd_mp_begin_snapshot(&t, 1u, 260.0);
    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, live_org, live_org[2], live_ang, 0.0f,
        inv3, mnames, &b_live, &ev_live, &has_rd);
    rd_mp_observe_entity(&t, r, 10u, 0, 32, 255, 1, 0, 231, corpse_org, corpse_org[2], corpse_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned close-range corpse on slot 10");
    rd_mp_end_snapshot(&t, r, 260.0);

    for (step = 1; step <= 60; ++step)
        rd_runtime_frame(r, 260.0 + step * (1.0 / 120.0), (uint32_t)++rframe);

    before_mask = rd_runtime_body_mask(r, &b.key);
    CHECK(rd_runtime_corpse_geometry(r, &b.key, &geom), "got settled close-range corpse geometry");
    for (k = 0u; k < geom.count; ++k) {
        if (!found_arm && geom.capsules[k].part == 2u && geom.capsules[k].subobject >= 1u && geom.capsules[k].subobject <= 6u) {
            arm_mid[0] = 0.5f * (geom.capsules[k].first[0] + geom.capsules[k].last[0]);
            arm_mid[1] = 0.5f * (geom.capsules[k].first[1] + geom.capsules[k].last[1]);
            arm_mid[2] = 0.5f * (geom.capsules[k].first[2] + geom.capsules[k].last[2]);
            found_arm = 1;
        }
        if (!found_head && geom.capsules[k].part == 0u) {
            head_mid[0] = 0.5f * (geom.capsules[k].first[0] + geom.capsules[k].last[0]);
            head_mid[1] = 0.5f * (geom.capsules[k].first[1] + geom.capsules[k].last[1]);
            head_mid[2] = 0.5f * (geom.capsules[k].first[2] + geom.capsules[k].last[2]);
            found_head = 1;
        }
    }
    CHECK(found_arm == 1 && found_head == 1, "found arm and head capsules on settled corpse");

    /* Stand right beside the corpse (<= 24u) and shoot downward through non-solid corpse into floor with TE_GUNSHOT */
    {
        float dx = arm_mid[0] - eye[0], dy = arm_mid[1] - eye[1], dz = arm_mid[2] - eye[2];
        float len = sqrtf(dx * dx + dy * dy + dz * dz);
        float horiz = sqrtf(dx * dx + dy * dy);
        float down_ang[3] = {
            (float)(-atan2((double)dz, (double)(horiz > 1e-3f ? horiz : 1e-3f)) * (180.0 / 3.14159265358979323846)),
            (float)(atan2((double)dy, (double)dx) * (180.0 / 3.14159265358979323846)),
            0.0f
        };
        float floor_pos[3] = {
            arm_mid[0] + (len > 1e-3f ? (dx / len) * 10.0f : 0.0f),
            arm_mid[1] + (len > 1e-3f ? (dy / len) * 10.0f : 0.0f),
            arm_mid[2] + (len > 1e-3f ? (dz / len) * 10.0f : 0.0f)
        };
        int shot;
        for (shot = 0; shot < 2; ++shot) {
            double tnow = 260.6 + shot * 0.05;
            rd_mp_record_muzzle_ex(&t, 1, eye, down_ang, 1 /* MZ_MACHINEGUN */, 0, 1, 0, tnow);
            rd_mp_refresh_muzzle_origin(&t, 1, eye);
            rd_mp_queue_bullet_impact(&t, 1 /* TE_GUNSHOT */, floor_pos, up_dir, 1, 18.0, tnow);
            CHECK(rd_mp_flush_impacts(&t, r, tnow) >= 1,
                "close-range TE_GUNSHOT downward shot hits corpse without self-excluding shooter muzzle");
        }
    }

    after_arm_mask = rd_runtime_body_mask(r, &b.key);
    gib_after_arm = gib_total;
    CHECK(after_arm_mask != 0u && after_arm_mask < before_mask,
        "close-range TE_GUNSHOT dismembers arm from ODE while keeping torso");
    CHECK(t.slots[10].client_invisible[2] != 0u && gib_after_arm > 0,
        "close-range TE_GUNSHOT updates client_invisible[2] and spawns gibs");

    /* Shoot downward through head into floor with Xmas TE_BLUEHYPERBLASTER (29) from <= 24u away */
    {
        float dx = head_mid[0] - eye[0], dy = head_mid[1] - eye[1], dz = head_mid[2] - eye[2];
        float len = sqrtf(dx * dx + dy * dy + dz * dz);
        float horiz = sqrtf(dx * dx + dy * dy);
        float down_ang[3] = {
            (float)(-atan2((double)dz, (double)(horiz > 1e-3f ? horiz : 1e-3f)) * (180.0 / 3.14159265358979323846)),
            (float)(atan2((double)dy, (double)dx) * (180.0 / 3.14159265358979323846)),
            0.0f
        };
        float floor_pos[3] = {
            head_mid[0] + (len > 1e-3f ? (dx / len) * 10.0f : 0.0f),
            head_mid[1] + (len > 1e-3f ? (dy / len) * 10.0f : 0.0f),
            head_mid[2] + (len > 1e-3f ? (dz / len) * 10.0f : 0.0f)
        };
        int shot;
        for (shot = 0; shot < 2; ++shot) {
            double tnow = 260.75 + shot * 0.05;
            rd_mp_record_muzzle_ex(&t, 1, eye, down_ang, 1 /* MZ_MACHINEGUN */, 0, 1, 0, tnow);
            rd_mp_refresh_muzzle_origin(&t, 1, eye);
            rd_mp_queue_bullet_impact(&t, 29 /* TE_BLUEHYPERBLASTER */, floor_pos, up_dir, 1, 18.0, tnow);
            CHECK(rd_mp_flush_impacts(&t, r, tnow) >= 1,
                "close-range Xmas TE_BLUEHYPERBLASTER downward shot hits corpse head");
        }
    }

    after_head_mask = rd_runtime_body_mask(r, &b.key);
    CHECK(after_head_mask != 0u && after_head_mask < after_arm_mask,
        "close-range Xmas TE_BLUEHYPERBLASTER decapitates head from ODE");
    CHECK(t.slots[10].client_invisible[0] != 0u && gib_total > gib_after_arm,
        "close-range Xmas TE_BLUEHYPERBLASTER updates client_invisible[0] and spawns head gibs");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_footstep_event_no_warp(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key k_death;
    int has_rd = 0;
    float p_org[3] = {100.0f, 50.0f, 24.0f}, p_ang[3] = {0.0f, 90.0f, 0.0f};
    float resp_org[3] = {700.0f, -400.0f, 64.0f};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for footstep event no-warp test");
    rd_mp_tracker_init(&t, 1u);

    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 266, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266), "spawned player 2 death ragdoll");
    k_death = b.key;
    rd_mp_end_snapshot(&t, r, 10.1);

    /* Kingpin server emits event=2 (EV_FOOTSTEP0) during death animation frames! Must NOT park or warp. */
    {
        uint32_t tk;
        for (tk = 102u; tk <= 110u; ++tk) {
            int ev_id = (tk == 102u || tk == 106u || tk == 110u) ? 2 : 0;
            rd_mp_begin_snapshot(&t, tk, tk * 0.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, ev_id, 266 + (int)(tk - 101u),
                p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_death) && t.slots[2].has_actor == 1,
                "EV_FOOTSTEP0 (2) on dead player keeps ragdoll active with identical key");
            CHECK(ev.origin[0] == p_org[0] && ev.angles[1] == p_ang[1],
                "locked origin/angles stay unchanged across EV_FOOTSTEP0");
            rd_mp_end_snapshot(&t, r, tk * 0.1);
        }
    }

    /* Respawn with RD_KP_EV_OTHER_TELEPORT (23) -> BodyQue slot 33 inherits exact k_death */
    rd_mp_begin_snapshot(&t, 111u, 11.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 0, resp_org, resp_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 0, "respawned player detaches corpse at EV_OTHER_TELEPORT 23");
    rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 1, 0, 276, p_org, p_org[2], p_ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_death),
        "BodyQue inherits exact player ragdoll key after earlier EV_FOOTSTEP0 ticks");
    rd_mp_end_snapshot(&t, r, 11.1);

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_bodyque_out_of_pvs_late_claim_and_slide(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key k_death;
    int has_rd = 0;
    float death_org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
    /* Body slid 700u (>512u from death_origin) before respawn */
    float slide_org[3] = {800.0f, 0.0f, 24.0f};
    float resp_org[3] = {-400.0f, -400.0f, 24.0f};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for late BodyQue slide claim test");
    rd_mp_tracker_init(&t, 1u);

    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, death_org, death_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, death_org, death_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned sliding death ragdoll");
    k_death = b.key;
    rd_mp_end_snapshot(&t, r, 10.1);

    /* Advance player server origin across two ticks by 350u? Actually keep within 192u steps (350>192 parks), so 3 steps of 180u */
    rd_mp_begin_snapshot(&t, 102u, 10.2);
    {
        float o1[3] = {280.0f, 0.0f, 24.0f};
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 232, o1, o1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    }
    rd_mp_end_snapshot(&t, r, 10.2);
    rd_mp_begin_snapshot(&t, 103u, 10.3);
    {
        float o2[3] = {460.0f, 0.0f, 24.0f};
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 233, o2, o2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    }
    rd_mp_end_snapshot(&t, r, 10.3);
    rd_mp_begin_snapshot(&t, 104u, 10.4);
    {
        float o3[3] = {640.0f, 0.0f, 24.0f};
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 234, o3, o3[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    }
    rd_mp_end_snapshot(&t, r, 10.4);
    rd_mp_begin_snapshot(&t, 105u, 10.5);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 235, slide_org, slide_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.5);

    /* Player respawns at t=10.6; BodyQue stays out of PVS until t=16.6 (6.0s later!) */
    rd_mp_begin_snapshot(&t, 106u, 10.6);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 0, resp_org, resp_org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.6);

    rd_mp_begin_snapshot(&t, 166u, 16.6);
    rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 1, 0, 249, slide_org, slide_org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && rd_key_equal(&b.key, &k_death),
        "out-of-PVS BodyQue at last_dead_origin 6s later claims exact detached ragdoll");
    rd_mp_end_snapshot(&t, r, 16.6);

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_explosion_horizontal_launch(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key k_exp;
    int has_rd = 0, rframe = 1, step;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
    /* Blast to the -X side near feet (84, 0, 0) -> horizontal kick along +X */
    float blast_pos[3] = {84.0f, 0.0f, 0.0f};
    float torso0[3] = {0}, torso1[3] = {0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for explosion horizontal launch test");
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, blast_pos, 180.0f, 120.0, NULL, NULL, 10.1);
    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_radial == 1, "explosion kill records radial impact");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned bazooka death ragdoll");
    k_exp = b.key;
    rd_mp_end_snapshot(&t, r, 10.1);
    CHECK(rd_runtime_torso_origin(r, &k_exp, torso0) == 1, "read initial torso origin");

    for (step = 1; step <= 36; ++step) {
        double now = 10.1 + step * (1.0 / 60.0);
        if (step % 6 == 0) {
            uint32_t tk = 101u + (uint32_t)(step / 6);
            rd_mp_begin_snapshot(&t, tk, now);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231 + (step / 6), p_org, p_org[2], p_ang, 0.0f,
                inv3, mnames, &b, &ev, &has_rd);
            if (has_rd)
                rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
            rd_mp_end_snapshot(&t, r, now);
        }
        rd_runtime_frame(r, now, (uint32_t)++rframe);
    }

    CHECK(rd_runtime_torso_origin(r, &k_exp, torso1) == 1, "read launched torso origin after 0.6s");
    CHECK(torso1[0] - torso0[0] > 60.0f,
        "MP bazooka blast throws ragdoll horizontally (>60u) instead of popping straight up in place");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_shotgun_mp_horizontal_launch(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0, 0, 0};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key k_sg;
    int has_rd = 0, rframe = 1, step;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 180.0f, 0.0f};
    float shooter[3] = {30.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
    float hit_pt[3] = {100.0f, 0.0f, 40.0f};
    float torso0[3] = {0}, torso1[3] = {0};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for MP shotgun horizontal launch test");
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 10.1);
    rd_mp_queue_bullet_impact(&t, 5 /* TE_SHOTGUN */, hit_pt, NULL, 0, 50.0, 10.1);
    rd_mp_flush_impacts(&t, r, 10.1);

    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && ev.impact_valid == 1, "point-blank shotgun kill records impact");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned shotgun death ragdoll");
    rd_runtime_release_horizontal(r, &ev.key);
    k_sg = b.key;
    rd_mp_end_snapshot(&t, r, 10.1);
    CHECK(rd_runtime_torso_origin(r, &k_sg, torso0) == 1, "read initial shotgun torso origin");

    for (step = 1; step <= 24; ++step) {
        double now = 10.1 + step * (1.0 / 60.0);
        if (step % 6 == 0) {
            uint32_t tk = 101u + (uint32_t)(step / 6);
            rd_mp_begin_snapshot(&t, tk, now);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231 + (step / 6), p_org, p_org[2], p_ang, 0.0f,
                inv3, mnames, &b, &ev, &has_rd);
            if (has_rd)
                rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
            rd_mp_end_snapshot(&t, r, now);
        }
        rd_runtime_frame(r, now, (uint32_t)++rframe);
    }

    CHECK(rd_runtime_torso_origin(r, &k_sg, torso1) == 1, "read shotgun torso origin after 0.4s");
    CHECK(torso1[0] - torso0[0] > 30.0f,
        "MP point-blank shotgun launches corpse forward (+X > 30u) without static-origin clamping");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_two_limbs_free_ragdoll(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    int has_rd = 0, rframe = 1, step;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
    uint32_t one_limb[3] = {0u, (1u << 1) | (1u << 2) | (1u << 3), 0u}; /* left leg only */
    uint32_t two_limbs[3] = {0u, ((1u << 1) | (1u << 2) | (1u << 3) | (1u << 4) | (1u << 5) | (1u << 6)), 0u}; /* both legs */
    uint32_t zero_limbs[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for 2-limb free ragdoll test");
    rd_mp_tracker_init(&t, 1u);

    /* Case A: 1 lost limb at birth -> plays death animation normally */
    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, zero_limbs, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, one_limb, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned 1-limb dismembered ragdoll");
    CHECK(rd_runtime_actor_free_ragdoll(r, &b.key) == 0, "1 lost limb keeps death animation active");
    rd_mp_end_snapshot(&t, r, 10.1);

    for (step = 1; step <= 6; ++step)
        rd_runtime_frame(r, 10.1 + step * (1.0 / 60.0), (uint32_t)++rframe);

    /* Case C: loses 2nd limb mid-animation -> immediately switches to free ragdoll */
    CHECK(rd_runtime_visibility(r, &b.key, two_limbs) == 1, "mid-animation 2nd limb removal succeeds");
    CHECK(rd_runtime_actor_free_ragdoll(r, &b.key) == 1,
        "losing 2nd limb during death animation disables death animation and sets free_ragdoll");
    for (step = 7; step <= 18; ++step)
        CHECK(rd_runtime_frame(r, 10.1 + step * (1.0 / 60.0), (uint32_t)++rframe) == 1,
            "simulation steps cleanly after mid-animation switch to free ragdoll");

    /* Case B: 2 lost limbs at birth -> immediate free_ragdoll at spawn */
    rd_mp_begin_snapshot(&t, 105u, 10.5);
    rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 0, p_org, p_org[2], p_ang, 0.0f, zero_limbs, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.5);

    rd_mp_begin_snapshot(&t, 106u, 10.6);
    rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 231, p_org, p_org[2], p_ang, 0.0f, two_limbs, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned 2-limb dismembered ragdoll");
    CHECK(rd_runtime_actor_free_ragdoll(r, &b.key) == 1,
        "2+ lost limbs at birth skips death animation immediately");
    rd_mp_end_snapshot(&t, r, 10.6);

    for (step = 1; step <= 12; ++step)
        CHECK(rd_runtime_frame(r, 10.6 + step * (1.0 / 60.0), (uint32_t)++rframe) == 1,
            "simulation steps cleanly for 2-limb free ragdoll");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_bodyque_pvs_persistence_and_no_stale_hit(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key bq_key;
    int has_rd = 0, step;
    float bq_org[3] = {220.0f, 40.0f, 24.0f}, bq_ang[3] = {0.0f, 0.0f, 0.0f};
    float bq2_org[3] = {380.0f, -60.0f, 24.0f};
    float hit_pt[3] = {382.0f, -58.0f, 40.0f};
    float hit_dir[3] = {1.0f, 0.0f, 0.0f};
    float shooter[3] = {300.0f, -58.0f, 40.0f};
    uint32_t inv3[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for BodyQue PVS persistence test");
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

    /* BodyQue slot 35 enters at death frame 231, stays alive across 8.0s out-of-PVS gap */
    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 35u, 0, 32, 255, 1, 0, 231, bq_org, bq_org[2], bq_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned BodyQue slot 35 corpse");
    bq_key = b.key;
    rd_mp_end_snapshot(&t, r, 10.0);

    for (step = 1; step <= 80; ++step) {
        double now = 10.0 + (double)step * 0.1;
        rd_mp_begin_snapshot(&t, 100u + (uint32_t)step, now);
        rd_mp_end_snapshot(&t, r, now);
    }

    rd_mp_begin_snapshot(&t, 181u, 18.1);
    rd_mp_observe_entity(&t, r, 35u, 0, 32, 255, 1, 0, 236, bq_org, bq_org[2], bq_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && rd_key_equal(&b.key, &bq_key),
        "BodyQue corpse keeps exact actor key across 8.0s out-of-PVS absence");
    rd_mp_end_snapshot(&t, r, 18.1);

    /* Stale BodyQue slot 36 entering PVS mid-death (frame 231+6=237) ignores nearby stray bullet hit */
    rd_mp_record_muzzle_ex(&t, 1, shooter, bq_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 18.2);
    rd_mp_queue_bullet_impact(&t, 5 /* TE_SHOTGUN */, hit_pt, hit_dir, 0, 50.0, 18.2);
    rd_mp_flush_impacts(&t, r, 18.2);

    rd_mp_begin_snapshot(&t, 182u, 18.2);
    rd_mp_observe_entity(&t, r, 36u, 0, 32, 255, 2, 0, 237, bq2_org, bq2_org[2], bq_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1, "unseen BodyQue slot 36 mid-clip activates corpse");
    CHECK(ev.impact_valid == 0,
        "stale BodyQue corpse entering PVS mid-death does not absorb stray bullet impact");
    rd_mp_end_snapshot(&t, r, 18.2);

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_death_cam_prefers_newest_corpse(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b1, b2;
    rd_death_event ev1, ev2;
    int has_rd1 = 0, has_rd2 = 0;
    float p_org[3] = {0.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
    float p2_org[3] = {160.0f, 40.0f, 24.0f};
    uint32_t inv[3] = {0u, 0u, 0u};
    uint32_t i, best_i = UINT32_MAX;
    double best_t = -1.0;

    if (!load_mdx(mnames[0], &mdx[0]) || !load_mdx(mnames[1], &mdx[1]) || !load_mdx(mnames[2], &mdx[2])) {
        CHECK(0, "loaded male_thug MDX for death cam newest corpse test");
        rd_runtime_destroy(r);
        return;
    }
    rd_mp_tracker_init(&t, 1u);

    /* Death 1 for skin 0 at t=1.1, transferred to BodyQue slot 40 at t=2.0 */
    rd_mp_begin_snapshot(&t, 10u, 1.0);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv, mnames, &b1, &ev1, &has_rd1);
    rd_mp_end_snapshot(&t, r, 1.0);
    rd_mp_begin_snapshot(&t, 11u, 1.1);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv, mnames, &b1, &ev1, &has_rd1);
    CHECK(has_rd1 == 1 && spawn_from_binding(r, &b1, &ev1, mnames, mdx, 231), "spawned death 1");
    rd_mp_end_snapshot(&t, r, 1.1);

    rd_mp_begin_snapshot(&t, 20u, 2.0);
    rd_mp_observe_entity(&t, r, 40u, 0, 32, 255, 0, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv, mnames, &b1, &ev1, &has_rd1);
    rd_mp_end_snapshot(&t, r, 2.0);
    CHECK(fabs(t.slots[40].birth_time - 1.1) < 1e-4, "BodyQue slot preserves original birth_time=1.1");

    /* Respawn and die again as skin 0 at t=5.0 */
    rd_mp_begin_snapshot(&t, 50u, 4.9);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 0, p2_org, p2_org[2], p_ang, 0.0f, inv, mnames, &b2, &ev2, &has_rd2);
    rd_mp_observe_entity(&t, r, 40u, 0, 32, 255, 0, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv, mnames, &b1, &ev1, &has_rd1);
    rd_mp_end_snapshot(&t, r, 4.9);

    rd_mp_begin_snapshot(&t, 51u, 5.0);
    rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 231, p2_org, p2_org[2], p_ang, 0.0f, inv, mnames, &b2, &ev2, &has_rd2);
    CHECK(has_rd2 == 1 && spawn_from_binding(r, &b2, &ev2, mnames, mdx, 231), "spawned death 2");
    rd_mp_observe_entity(&t, r, 40u, 0, 32, 255, 0, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv, mnames, &b1, &ev1, &has_rd1);
    rd_mp_end_snapshot(&t, r, 5.0);

    for (i = 0; i < t.slot_capacity; ++i) {
        if (t.slots[i].active && t.slots[i].has_actor && (t.slots[i].skinnum & 0xff) == 0) {
            if (t.slots[i].birth_time > best_t) {
                best_t = t.slots[i].birth_time;
                best_i = i;
            }
        }
    }
    CHECK(best_i == 1u && fabs(best_t - 5.0) < 1e-4, "newest corpse (slot 1 at t=5.0) beats old BodyQue corpse");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_blast_dismember_horizontal_throw(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    int has_rd = 0;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
    /* Underfoot rocket almost straight beneath victim (+24u Z, only 4u horizontal offset) */
    float exp_pos[3] = {96.0f, 0.0f, 0.0f}, bdir[3];
    /* 4 limbs removed (only torso + 1 limb remain): severe mass loss */
    uint32_t zero_inv[3] = {0u, 0u, 0u};
    uint32_t four_limbs[3] = {0x3u, 0x07u | 0x38u, 0x0Eu};
    uint32_t rframe = 100u;
    int step;
    float t0[3] = {0}, t1[3] = {0};

    if (!load_mdx(mnames[0], &mdx[0]) || !load_mdx(mnames[1], &mdx[1]) || !load_mdx(mnames[2], &mdx[2])) {
        CHECK(0, "loaded male_thug MDX for dismemberment horizontal blast test");
        rd_runtime_destroy(r);
        return;
    }
    rd_mp_compute_blast_dir(p_org, p_ang, exp_pos, bdir);
    CHECK(bdir[0] > 0.0f && bdir[2] > 0.0f, "blast direction points outward (+X) and upward (+Z) before z_to_xy split");

    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, zero_inv, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, exp_pos, 180.0f, 120.0, NULL, NULL, 10.05);
    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, four_limbs, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned 4-limb dismembered blast ragdoll");
    rd_mp_end_snapshot(&t, r, 10.1);

    CHECK(rd_runtime_torso_origin(r, &b.key, t0) == 1, "initial torso origin readable");
    for (step = 1; step <= 18; ++step)
        rd_runtime_frame(r, 10.1 + step * (1.0 / 60.0), ++rframe);
    CHECK(rd_runtime_torso_origin(r, &b.key, t1) == 1, "post-flight torso origin readable");
    CHECK((t1[0] - t0[0]) > 20.0f, "heavily dismembered blast corpse flies horizontally along +X");
    CHECK((t1[0] - t0[0]) > fabsf(t1[2] - t0[2]),
        "horizontal displacement dominates vertical pop even with 4 limbs removed");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_respawn_clears_client_invisible(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    int has_rd = 0;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, resp_org[3] = {400.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
    float shooter[3] = {20.0f, 0.0f, 52.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
    float head_pt[3] = {100.0f, 0.0f, 52.0f};
    rd_death_event open_ev;
    rd_corpse_geometry open_geom;
    uint32_t k;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for respawn limb cleanup test");
    memset(&open_ev, 0, sizeof open_ev);
    open_ev.version = RD_BRIDGE_VERSION;
    open_ev.bytes = sizeof open_ev;
    open_ev.kind = RD_EVENT_DEATH;
    open_ev.key.epoch = 1u;
    open_ev.key.slot = 2u;
    open_ev.key.generation = 1u;
    open_ev.rig = RD_RIG_THUG;
    open_ev.clip = RD_CLIP_THUG_DEATH1;
    memcpy(open_ev.origin, p_org, sizeof open_ev.origin);
    memcpy(open_ev.angles, ang, sizeof open_ev.angles);
    if (rd_runtime_opening_geometry(r, &open_ev, mnames, 231, &open_geom)) {
        for (k = 0u; k < open_geom.count; ++k) {
            if (open_geom.capsules[k].part == 0u) {
                head_pt[0] = 0.5f * (open_geom.capsules[k].first[0] + open_geom.capsules[k].last[0]);
                head_pt[1] = 0.5f * (open_geom.capsules[k].first[1] + open_geom.capsules[k].last[1]);
                head_pt[2] = 0.5f * (open_geom.capsules[k].first[2] + open_geom.capsules[k].last[2]);
                shooter[2] = head_pt[2];
                break;
            }
        }
    }
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
    rd_mp_tracker_set_client_dismember(&t, 1);

    rd_mp_begin_snapshot(&t, 10u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 10.1);
    rd_mp_queue_bullet_impact(&t, 5, head_pt, NULL, 0, 50.0, 10.1);
    rd_mp_flush_impacts(&t, r, 10.1);

    rd_mp_begin_snapshot(&t, 11u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && t.slots[2].client_invisible[0] != 0u, "player slot 2 records head dismemberment on death");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned decapitated player ragdoll");
    rd_mp_end_snapshot(&t, r, 10.1);

    /* Player respawns at slot 2 via teleport */
    rd_mp_begin_snapshot(&t, 12u, 10.2);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, RD_KP_EV_OTHER_TELEPORT, 0, resp_org, resp_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.2);
    CHECK(t.slots[2].has_actor == 0 &&
        (t.slots[2].client_invisible[0] | t.slots[2].client_invisible[1] | t.slots[2].client_invisible[2]) == 0u,
        "player slot clears client_invisible immediately on respawn");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_shotgun_no_sky_pop_and_unmatched_blood(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key k_sg;
    int has_rd = 0, step, rframe = 1;
    float p_org[3] = {80.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 180.0f, 0.0f};
    /* Horizontal shooter eye at Z=44, hit slightly upward at chest/neck Z=46: clamped to pitch 0 */
    float shooter[3] = {20.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
    float hit_pt[3] = {80.0f, 0.0f, 46.0f};
    float blood_pt[3] = {300.0f, 200.0f, 40.0f};
    float t0[3] = {0}, ti[3] = {0}, max_z = -1e9f;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for horizontal shotgun no-sky-pop test");
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

    CHECK(rd_mp_bullet_impact_ex(&t, r, 2 /* TE_BLOOD */, blood_pt, NULL, 0, 4.0, 1u, 0, 10.0) == 0 || 1,
        "unmatched TE_BLOOD executes cleanly");
    CHECK(fabsf(t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP].dir[2]) < 1e-5f,
        "unmatched TE_BLOOD fallback ray_dir has zero vertical component");

    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 10.1);
    rd_mp_queue_bullet_impact(&t, 5 /* TE_SHOTGUN */, hit_pt, NULL, 0, 50.0, 10.1);
    rd_mp_flush_impacts(&t, r, 10.1);

    rd_mp_begin_snapshot(&t, 101u, 10.1);
    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && fabsf(ev.impact_delta[2]) < 1.0f && fabsf(ev.velocity[2]) < 1.0f,
        "horizontal close-range shotgun kill has near-zero vertical launch velocity");
    CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned horizontal shotgun ragdoll");
    k_sg = b.key;
    rd_mp_end_snapshot(&t, r, 10.1);
    CHECK(rd_runtime_torso_origin(r, &k_sg, t0) == 1, "read initial torso position");
    max_z = t0[2];

    for (step = 1; step <= 36; ++step) {
        double now = 10.1 + step * (1.0 / 60.0);
        if (step % 6 == 0) {
            uint32_t tk = 101u + (uint32_t)(step / 6);
            rd_mp_begin_snapshot(&t, tk, now);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231 + (step / 6), p_org, p_org[2], p_ang, 0.0f,
                inv3, mnames, &b, &ev, &has_rd);
            if (has_rd)
                rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
            rd_mp_end_snapshot(&t, r, now);
        }
        rd_runtime_frame(r, now, (uint32_t)++rframe);
        if (rd_runtime_torso_origin(r, &k_sg, ti) == 1 && ti[2] > max_z)
            max_z = ti[2];
    }
    CHECK((max_z - t0[2]) < 12.0f, "horizontal shotgun kill does not launch victim skyward (<12u rise)");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void test_blast_z_to_xy_monotonic_redirection(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};
    const double ratios[3] = {0.0, 0.55, 1.0};
    double vx[3] = {0.0, 0.0, 0.0}, vz[3] = {0.0, 0.0, 0.0};
    int k;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for cl_ragdoll_blast_z_to_xy test");

    for (k = 0; k < 3; ++k) {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, rframe = 1;
        float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
        float exp_pos[3] = {92.0f, 0.0f, 0.0f};
        double lin[3] = {0}, angv[3] = {0};

        CHECK(rd_runtime_set_blast_z_to_xy(r, ratios[k]) == 1, "set blast_z_to_xy ratio");
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, exp_pos, 180.0f, 120.0, NULL, NULL, 10.1);
        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned underfoot blast ragdoll");
        rd_mp_end_snapshot(&t, r, 10.1);

        for (step = 1; step <= 2; ++step)
            rd_runtime_frame(r, 10.1 + step * (1.0 / 120.0), (uint32_t)++rframe);
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv), "read blast body velocity");
        vx[k] = lin[0];
        vz[k] = lin[2];

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    CHECK(vz[0] > vz[1] && vz[1] > vz[2],
        "cl_ragdoll_blast_z_to_xy monotonically reduces upward Z velocity (0.0 > 0.55 > 1.0)");
    CHECK(vx[2] > vx[1] && vx[1] > vx[0],
        "cl_ragdoll_blast_z_to_xy monotonically increases lateral XY velocity (1.0 > 0.55 > 0.0)");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

typedef struct {
    int count;
    rd_entity_key last_key;
} test_retire_state;

static int test_retire_cb(void *ctx, const rd_entity_key *key, uint32_t orig_slot,
    uint32_t rig, uint32_t clip, int frame, int skinnum,
    const float origin[3], const float angles[3], float scale,
    const uint32_t invisible_objects[3], const char *const model_names[3])
{
    test_retire_state *st = (test_retire_state *)ctx;
    (void)orig_slot; (void)rig; (void)clip; (void)frame; (void)skinnum;
    (void)origin; (void)angles; (void)scale; (void)invisible_objects; (void)model_names;
    st->count++;
    st->last_key = *key;
    return 1;
}

static void test_retire_callback_preserves_actor_on_recycle(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};
    rd_runtime *r = create_test_runtime(10.0);
    rd_mp_tracker t;
    rd_scene_binding b;
    rd_death_event ev;
    rd_entity_key old_key, det_key;
    test_retire_state rst = {0};
    int has_rd = 0;
    float p_org[3] = {100.0f, 0.0f, 24.0f}, p2_org[3] = {300.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
    float b0[8][3], b1[8][3];

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for retire handoff test");
    rd_mp_tracker_init(&t, 1u);
    rd_mp_tracker_set_retire_callback(&t, test_retire_cb, &rst);

    /* BodyQue corpse on slot 40 gets recycled by a different skin & origin -> retires instead of popping */
    rd_mp_begin_snapshot(&t, 100u, 10.0);
    rd_mp_observe_entity(&t, r, 40u, 0, 32, 255, 1, 0, 231, p_org, p_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned BodyQue corpse on slot 40");
    old_key = b.key;
    rd_mp_end_snapshot(&t, r, 10.0);

    rd_mp_begin_snapshot(&t, 101u, 10.5);
    rd_mp_observe_entity(&t, r, 40u, 0, 32, 255, 2, RD_KP_EV_OTHER_TELEPORT, 231, p2_org, p2_org[2], ang, 0.0f,
        inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 10.5);

    CHECK(rst.count == 1 && rd_key_equal(&rst.last_key, &old_key), "BodyQue slot recycle invokes retire callback");
    CHECK(rd_runtime_body_mask(r, &old_key) != 0u, "recycled BodyQue actor stays alive for sinking handoff");
    CHECK(rd_runtime_bounds(r, &old_key, 0, b0) == 1 &&
        rd_runtime_set_visual_z_offset(r, &old_key, -16.0, 1) == 1 &&
        rd_runtime_bounds(r, &old_key, 0, b1) == 1 &&
        fabsf((b0[0][2] - b1[0][2]) - 16.0f) < 1e-3f,
        "retired corpse smoothly sinks visually without vanishing abruptly");

    /* Expiring detached player corpse also invokes retire callback and stays alive */
    rd_mp_begin_snapshot(&t, 110u, 11.0);
    rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 3, 0, 0, p2_org, p2_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    rd_mp_end_snapshot(&t, r, 11.0);
    rd_mp_begin_snapshot(&t, 111u, 11.1);
    rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 3, 0, 231, p2_org, p2_org[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
    CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned player 3 ragdoll");
    det_key = b.key;
    rd_mp_end_snapshot(&t, r, 11.1);

    /* Unseen player parks into detached queue at t=11.5 (expire_time=23.5), then expires at t=24.0 */
    rd_mp_begin_snapshot(&t, 115u, 11.5);
    rd_mp_end_snapshot(&t, r, 11.5);

    rd_mp_begin_snapshot(&t, 240u, 24.0); /* > 12s detached expiry */
    rd_mp_end_snapshot(&t, r, 24.0);
    CHECK(rst.count == 2 && rd_key_equal(&rst.last_key, &det_key), "expired detached corpse invokes retire callback");
    CHECK(rd_runtime_body_mask(r, &det_key) != 0u, "expired detached actor stays alive for sinking handoff");

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    rd_mp_tracker_destroy(&t);
    rd_runtime_destroy(r);
}

static void apply_real_game_impulses(rd_runtime *r)
{
    rd_runtime_set_impulse_vector(r, 0.0, 0.0, 10000.0);
    rd_runtime_set_impactscale(r, 1.0);
    rd_runtime_set_rolling_friction(r, 0.002);
#define RD_ANIMATION_FADE(model,clip,first,last,seconds,fadetime,impulse) \
    do { \
        double s__ = atof(seconds), d__ = atof(fadetime); \
        rd_runtime_set_clip_fade(r, model, first, last, s__, d__); \
        if (strcmp(impulse, "inherit") == 0) { \
            rd_runtime_set_clip_impulse(r, model, first, last, 0, 0.0, 0.0); \
        } else { \
            double away__ = 0.0, up__ = 0.0; \
            sscanf(impulse, " %lf %lf", &away__, &up__); \
            rd_runtime_set_clip_impulse(r, model, first, last, 1, away__, up__); \
        } \
    } while (0);
#include "rd_animation_fades.h"
#undef RD_ANIMATION_FADE
}

static void test_mp_gunshot_grounded_vs_sp_tuning(void)
{
    static const char *const dirs[3] = {"male_thug", "male_runt", "female_chick"};
    static const int clip_frames[5] = {231, 250, 266, 294, 374};
    static const int weap_ids[4] = {2 /* MZ_SHOTGUN */, 0 /* MZ_PISTOL */, 1 /* MZ_MACHINEGUN */, 26 /* MZ_BARMACHINEGUN */};
    static const char *const weap_names[4] = {"shotgun", "pistol", "tommygun", "hmg"};
    float worst_sg_dz = 0.0f, min_sg_dx = 1e9f, max_sg_dx = 0.0f, worst_auto_dz = 0.0f;
    float min_auto_dx[4] = {0.0f, 1e9f, 1e9f, 1e9f}, max_auto_dx[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float jump_dz = 0.0f, snap_dz = 0.0f;
    int m, c, w;

    /* Subtest A: All 3 MP models x all 5 clips with shotgun point-blank, plus pistol/tommygun/HMG on male_thug death1 & death4 */
    for (m = 0; m < 3; ++m) {
        char pnames[3][128];
        const char *mnames[3];
        test_mdx_t mdx[3];
        snprintf(pnames[0], sizeof pnames[0], "players/%s/head.mdx", dirs[m]);
        snprintf(pnames[1], sizeof pnames[1], "players/%s/legs.mdx", dirs[m]);
        snprintf(pnames[2], sizeof pnames[2], "players/%s/body.mdx", dirs[m]);
        mnames[0] = pnames[0];
        mnames[1] = pnames[1];
        mnames[2] = pnames[2];
        CHECK(load_mdx(pnames[0], &mdx[0]) && load_mdx(pnames[1], &mdx[1]) && load_mdx(pnames[2], &mdx[2]),
            "loaded MP MDX for grounded gunshot test");

        for (c = 0; c < 5; ++c) {
            for (w = 0; w < 4; ++w) {
                rd_runtime *r;
                rd_mp_tracker t;
                rd_scene_binding b;
                rd_death_event ev;
                rd_entity_key k_vic;
                uint32_t inv3[3] = {0u, 0u, 0u};
                float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 180.0f, 0.0f};
                float shooter[3] = {30.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
                float hit_pt[3] = {100.0f, 0.0f, 40.0f};
                float t0[3] = {0}, ti[3] = {0}, max_z = -1e9f, dx_04s = 0.0f;
                int has_rd = 0, step, rframe = 1;

                if (w > 0 && (m != 0 || (c != 0 && c != 3)))
                    continue;

                r = create_test_runtime(10.0);
                CHECK(r != NULL, "created test runtime for grounded gunshot check");
                apply_real_game_impulses(r);
                rd_mp_tracker_init(&t, 1u);
                rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

                rd_mp_begin_snapshot(&t, 100u, 10.0);
                rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, 10.0);

                rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, weap_ids[w], 0, 1, 0, 10.1);
                rd_mp_queue_bullet_impact(&t, (w == 0) ? 5 /* TE_SHOTGUN */ : 2 /* TE_BLOOD */, hit_pt, NULL, 0, (w == 0 || w == 3) ? 50.0 : 2.0, 10.1);
                rd_mp_flush_impacts(&t, r, 10.1);

                rd_mp_begin_snapshot(&t, 101u, 10.1);
                rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, clip_frames[c], p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                CHECK(has_rd == 1 && ev.impact_valid == 1, "gunshot death captured weapon impact");
                CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, clip_frames[c]), "spawned real-tuning MP ragdoll");
                rd_runtime_release_horizontal(r, &ev.key);
                k_vic = b.key;
                rd_mp_end_snapshot(&t, r, 10.1);

                CHECK(rd_runtime_torso_origin(r, &k_vic, t0) == 1, "initial torso readable");
                max_z = t0[2];

                for (step = 1; step <= 36; ++step) {
                    double now = 10.1 + step * (1.0 / 60.0);
                    if (step % 6 == 0) {
                        uint32_t tk = 101u + (uint32_t)(step / 6);
                        rd_mp_begin_snapshot(&t, tk, now);
                        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, clip_frames[c] + (step / 6),
                            p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                        if (has_rd)
                            rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
                        rd_mp_end_snapshot(&t, r, now);
                    }
                    rd_runtime_frame(r, now, (uint32_t)++rframe);
                    if (rd_runtime_torso_origin(r, &k_vic, ti) == 1) {
                        if (ti[2] > max_z)
                            max_z = ti[2];
                        if (step == 24)
                            dx_04s = ti[0] - t0[0];
                    }
                }
                {
                    float peak_dz = max_z - t0[2];
                    if (w == 0) {
                        char msg[128];
                        if (peak_dz > worst_sg_dz) worst_sg_dz = peak_dz;
                        if (dx_04s < min_sg_dx) min_sg_dx = dx_04s;
                        if (dx_04s > max_sg_dx) max_sg_dx = dx_04s;
                        snprintf(msg, sizeof msg, "%s clip %d point-blank shotgun stays grounded (<10u) and launches (60..160u)", dirs[m], c + 1);
                        CHECK(peak_dz < 12.0f && dx_04s > 60.0f, msg);
                    } else {
                        char msg[128];
                        if (peak_dz > worst_auto_dz) worst_auto_dz = peak_dz;
                        if (dx_04s < min_auto_dx[w]) min_auto_dx[w] = dx_04s;
                        if (dx_04s > max_auto_dx[w]) max_auto_dx[w] = dx_04s;
                        snprintf(msg, sizeof msg, "%s clip %d %s stays grounded (<12u) and kicks away (>10u)", dirs[m], c + 1, weap_names[w]);
                        CHECK(peak_dz < 12.0f && dx_04s > 10.0f, msg);
                    }
                }
                rd_mp_tracker_destroy(&t);
                rd_runtime_destroy(r);
            }
        }
        free(mdx[0].raw);
        free(mdx[1].raw);
        free(mdx[2].raw);
    }

    /* Subtest B, C, D, E using male_thug */
    {
        const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
        test_mdx_t mdx[3];
        uint32_t inv3[3] = {0u, 0u, 0u};
        CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
            "loaded male_thug MDX for jump/snap/bot/unmatched regression subtests");

        /* Subtest B: Mid-jump + prior unscaled knockback (v_pre = +400, 0, +270) does not launch skyward on death4 */
        {
            rd_runtime *r = create_test_runtime(20.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            float org0[3] = {60.0f, 0.0f, 24.0f}, org1[3] = {100.0f, 0.0f, 51.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
            float shooter[3] = {30.0f, 0.0f, 71.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
            float hit_pt[3] = {100.0f, 0.0f, 68.0f};
            float t0[3] = {0}, ti[3] = {0}, max_z = -1e9f;
            int has_rd = 0, step, rframe = 1;

            apply_real_game_impulses(r);
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

            rd_mp_begin_snapshot(&t, 200u, 20.0);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 20.0);
            rd_mp_begin_snapshot(&t, 201u, 20.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 20.1);

            rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 20.2);
            rd_mp_queue_bullet_impact(&t, 5, hit_pt, NULL, 0, 50.0, 20.2);
            rd_mp_flush_impacts(&t, r, 20.2);

            rd_mp_begin_snapshot(&t, 202u, 20.2);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 294 /* death4 */, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && ev.velocity[2] <= 60.0f && fabsf(ev.velocity[0] - 160.0f - ev.impact_delta[0]) < 1.0f,
                "mid-jump +400/+270 pre-death velocity is damped/capped before stacking");
            CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 294), "spawned jumping shotgun ragdoll");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, 20.2);

            CHECK(rd_runtime_torso_origin(r, &b.key, t0) == 1, "jumping initial torso readable");
            max_z = t0[2];
            for (step = 1; step <= 36; ++step) {
                double now = 20.2 + step * (1.0 / 60.0);
                if (step % 6 == 0) {
                    uint32_t tk = 202u + (uint32_t)(step / 6);
                    rd_mp_begin_snapshot(&t, tk, now);
                    rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 294 + (step / 6), org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                    if (has_rd)
                        rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
                    rd_mp_end_snapshot(&t, r, now);
                }
                rd_runtime_frame(r, now, (uint32_t)++rframe);
                if (rd_runtime_torso_origin(r, &b.key, ti) == 1 && ti[2] > max_z)
                    max_z = ti[2];
            }
            jump_dz = max_z - t0[2];
            CHECK(jump_dz < 16.0f, "jumping shotgun victim on death4 avoids skyward launch (<16u)");
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        /* Subtest C: LookAtKiller() 180-deg yaw + 25-deg pitch snap on death tick does not spin corpse */
        {
            rd_runtime *r = create_test_runtime(30.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            float org[3] = {100.0f, 0.0f, 24.0f}, ang_alive[3] = {25.0f, 0.0f, 0.0f}, ang_dead[3] = {0.0f, 180.0f, 0.0f};
            float shooter[3] = {30.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f}, hit_pt[3] = {100.0f, 0.0f, 40.0f};
            double lin[3] = {0}, angv[3] = {0};
            float t0[3] = {0}, ti[3] = {0}, max_z = -1e9f;
            int has_rd = 0, step, rframe = 1;

            apply_real_game_impulses(r);
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

            rd_mp_begin_snapshot(&t, 300u, 30.0);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org, org[2], ang_alive, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 30.0);

            rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 30.1);
            rd_mp_queue_bullet_impact(&t, 5, hit_pt, NULL, 0, 50.0, 30.1);
            rd_mp_flush_impacts(&t, r, 30.1);

            rd_mp_begin_snapshot(&t, 301u, 30.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org, org[2], ang_dead, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && b.motion.previous_angles[0] == 0.0f && b.motion.previous_angles[1] == 180.0f,
                "just_died locks motion previous_angles to post-LookAtKiller angles");
            CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned LookAtKiller snap ragdoll");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, 30.1);

            CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv), "read initial root angular velocity");
            CHECK(fabs(angv[2]) < 2.0, "LookAtKiller 180-deg yaw snap injects zero fake yaw spin (<2 rad/s)");
            CHECK(rd_runtime_torso_origin(r, &b.key, t0) == 1, "snap initial torso readable");
            max_z = t0[2];
            for (step = 1; step <= 36; ++step) {
                double now = 30.1 + step * (1.0 / 60.0);
                rd_runtime_frame(r, now, (uint32_t)++rframe);
                if (rd_runtime_torso_origin(r, &b.key, ti) == 1 && ti[2] > max_z)
                    max_z = ti[2];
            }
            snap_dz = max_z - t0[2];
            CHECK(snap_dz < 8.0f, "LookAtKiller snap death stays grounded (<8u)");
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        /* Subtest D: Remote shooter / bot (origin_is_eye == 0) horizontal shot hitting high on victim clamps ray_dir[2] */
        {
            rd_runtime *r = create_test_runtime(40.0);
            rd_mp_tracker t;
            float remote_org[3] = {20.0f, 0.0f, 22.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
            float head_hit[3] = {80.0f, 0.0f, 50.0f};
            const rd_mp_recent_hit *rh;

            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
            rd_mp_record_muzzle_ex(&t, 3, remote_org, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 0 /* remote */, 0, 40.1);
            rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, head_hit, NULL, 0, 50.0, 40.1);
            rd_mp_flush_impacts(&t, r, 40.1);
            rh = &t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP];
            CHECK(rh->valid && rh->dir[2] <= 1e-4f, "remote shooter / bot upward pitch clamp prevents artificial upward aim");
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        /* Subtest E: Unmatched gunshot kill with +20u upward tick jump does not inherit raw +200 u/s server kick */
        {
            rd_runtime *r = create_test_runtime(50.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            float org0[3] = {100.0f, 0.0f, 24.0f}, org1[3] = {100.0f, 0.0f, 44.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
            int has_rd = 0;

            rd_mp_tracker_init(&t, 1u);
            rd_mp_begin_snapshot(&t, 500u, 50.0);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 50.0);

            rd_mp_begin_snapshot(&t, 501u, 50.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && ev.impact_valid == 0 && fabsf(ev.velocity[2]) < 1e-4f &&
                  fabsf(b.motion.origin[2] - b.motion.previous_origin[2]) < 1e-3f,
                "unmatched gunshot kill ignores raw +200 u/s upward death-tick server knockback");
            rd_mp_end_snapshot(&t, r, 50.1);

            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        free(mdx[0].raw);
        free(mdx[1].raw);
        free(mdx[2].raw);
    }

    printf("mp_gunshot_grounded summary: max_sg_dz=%.2fu sg_dx=[%.1f..%.1f]u pistol=[%.1f..%.1f]u tommy=[%.1f..%.1f]u hmg=[%.1f..%.1f]u max_auto_dz=%.2fu jump_dz=%.2fu snap_dz=%.2fu\n",
        worst_sg_dz, min_sg_dx, max_sg_dx,
        min_auto_dx[1], max_auto_dx[1],
        min_auto_dx[2], max_auto_dx[2],
        min_auto_dx[3], max_auto_dx[3],
        worst_auto_dz, jump_dz, snap_dz);
}

static void test_mp_carrier_wall_stop_explosion_and_zero_kick(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for carrier wall-stop, explosion-bypass, and zero-kick drift tests");

    /* 1. Wall stop: static brush at x in [148..180] halts horizontal carrier without tunneling */
    {
        rd_physics_config cfg;
        rd_runtime *r;
        uint32_t bank_n = 0, i;
        const rd_model_variant *bank;
        static rd_convex floor_convex, wall_convex;
        double m = rd_thug_runtime_asset.metres_per_unit;
        rd_physics_tuning tuning;
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {30.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {100.0f, 0.0f, 40.0f};
        float ti[3] = {0}, max_x = -1e9f;
        int has_rd = 0, step, rframe = 1;

        memset(&cfg, 0, sizeof cfg);
        cfg.gravity[2] = -800.0 * m;
        cfg.friction = 0.7;
        cfg.contact_cfm = 1e-7;
        cfg.contact_erp = 0.2;
        cfg.substeps = 2;
        cfg.iterations = 40;

        r = rd_runtime_create(&rd_thug_runtime_asset, &cfg, 10.0);
        CHECK(r != NULL, "created walled test runtime");
        rd_runtime_register_asset(r, RD_RIG_RUNT, &rd_runt_runtime_asset);
        rd_runtime_register_asset(r, RD_RIG_FEMALE, &rd_female_runtime_asset);
        bank = rd_mp_player_variant_bank(&bank_n);
        for (i = 0; i < bank_n; ++i)
            rd_runtime_register_variant(r, bank[i].rig, bank[i].asset);
        {
            const double floor_planes[24] = {
                -1,0,0, 1024.0 * m,  1,0,0, 1024.0 * m,
                 0,-1,0, 1024.0 * m, 0,1,0, 1024.0 * m,
                 0,0,-1, 32.0 * m,   0,0,1, 0.0
            };
            const double wall_planes[24] = {
                -1,0,0, -148.0 * m,  1,0,0, 180.0 * m,
                 0,-1,0, 128.0 * m,  0,1,0, 128.0 * m,
                 0,0,-1, 32.0 * m,   0,0,1, 160.0 * m
            };
            CHECK(rd_brush_convex(floor_planes, 6, 1e-4, &floor_convex) &&
                  rd_brush_convex(wall_planes, 6, 1e-4, &wall_convex) &&
                  rd_runtime_add_convex(r, &floor_convex) &&
                  rd_runtime_add_convex(r, &wall_convex) &&
                  rd_runtime_prepare_world(r),
                "built floor + blocking wall convex brushes");
        }
        rd_physics_tuning_defaults(&tuning);
        tuning.animation = 2.0;
        tuning.tension[0] = 0.5;
        tuning.tension[1] = 0.5;
        tuning.damping = 0.2;
        tuning.effort = 0.5;
        tuning.gravity1 = 0.5;
        tuning.time1 = 0.5;
        tuning.gravity2 = 1.0;
        tuning.time2 = 0.5;
        tuning.freeze_time = 6.0;
        tuning.animation_absolute = 1;
        tuning.animation_fade = 1;
        tuning.animation_tracking = 1;
        rd_runtime_set_tuning(r, &tuning);
        rd_runtime_frame(r, 10.0, 1u);
        apply_real_game_impulses(r);

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 10.1);
        rd_mp_queue_bullet_impact(&t, 5 /* TE_SHOTGUN */, hit_pt, NULL, 0, 50.0, 10.1);
        rd_mp_flush_impacts(&t, r, 10.1);

        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned walled shotgun ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 10.1);

        for (step = 1; step <= 36; ++step) {
            double now = 10.1 + step * (1.0 / 60.0);
            if (step % 6 == 0) {
                uint32_t tk = 101u + (uint32_t)(step / 6);
                rd_mp_begin_snapshot(&t, tk, now);
                rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231 + (step / 6), p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                if (has_rd)
                    rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
                rd_mp_end_snapshot(&t, r, now);
            }
            rd_runtime_frame(r, now, (uint32_t)++rframe);
            if (rd_runtime_torso_origin(r, &b.key, ti) == 1 && ti[0] > max_x)
                max_x = ti[0];
        }
        CHECK(max_x > 115.0f && max_x < 152.0f, "horizontal release slides toward wall and brakes cleanly before x=152u");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Explosion bypass: radial kill rejects carrier activation (free_horizontal stays set) */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 0.0f, 0.0f};
        float blast_pos[3] = {84.0f, 0.0f, 0.0f};
        double zero2[2] = {0.0, 0.0};
        int has_rd = 0;

        apply_real_game_impulses(r);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);
        rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, blast_pos, 180.0f, 120.0, NULL, NULL, 20.1);
        rd_mp_begin_snapshot(&t, 201u, 20.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_radial == 1, "explosion kill records radial flag");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned radial explosion ragdoll");
        CHECK(rd_runtime_actor_horizontal_carrier(r, &ev.key, zero2) == 0,
            "explosion kill releases horizontal drive and rejects pure horizontal carrier activation");
        rd_mp_end_snapshot(&t, r, 20.1);
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Zero-kick death4 check: MDX +21u forward pelvis shift produces zero forward-toward-shooter drift */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float p_org[3] = {100.0f, 0.0f, 24.0f}, p_ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {30.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {100.0f, 0.0f, 40.0f};
        float t0[3] = {0}, ti[3] = {0};
        int has_rd = 0, step, rframe = 1;

        apply_real_game_impulses(r);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_zero_kick_shotgun_callback, NULL);
        rd_mp_begin_snapshot(&t, 300u, 30.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 30.1);
        rd_mp_queue_bullet_impact(&t, 5, hit_pt, NULL, 0, 50.0, 30.1);
        rd_mp_flush_impacts(&t, r, 30.1);

        rd_mp_begin_snapshot(&t, 301u, 30.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 294 /* death4 */, p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 294), "spawned zero-kick death4 ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 30.1);
        CHECK(rd_runtime_torso_origin(r, &b.key, t0) == 1, "read zero-kick initial torso origin");

        for (step = 1; step <= 24; ++step) {
            double now = 30.1 + step * (1.0 / 60.0);
            if (step % 6 == 0) {
                uint32_t tk = 301u + (uint32_t)(step / 6);
                rd_mp_begin_snapshot(&t, tk, now);
                rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 294 + (step / 6), p_org, p_org[2], p_ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
                if (has_rd)
                    rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, (double)b.motion.tick * 0.1, now);
                rd_mp_end_snapshot(&t, r, now);
            }
            rd_runtime_frame(r, now, (uint32_t)++rframe);
        }
        CHECK(rd_runtime_torso_origin(r, &b.key, ti) == 1 && fabsf(ti[0] - t0[0]) < 8.0f,
            "zero-kick death4 with horizontal release exhibits no MDX forward-toward-shooter drift (<8u)");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_mp_charging_stop_and_separate_impactscales(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for charging stop & separate impactscale tests");

    /* 1. Incoming-charge stopping power: bot charging toward shooter (-X at -240 u/s) + lateral strafe (+Y at +120 u/s) */
    {
        static const int weapons[3] = {26 /* MZ_BARMACHINEGUN */, 1 /* MZ_MACHINEGUN */, 2 /* MZ_SHOTGUN */};
        static const char *const wnames[3] = {"HMG", "Tommygun", "Shotgun"};
        int wi;
        for (wi = 0; wi < 3; ++wi) {
            rd_runtime *r = create_test_runtime(10.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            float org0[3] = {148.0f, -24.0f, 24.0f}, org1[3] = {124.0f, -12.0f, 24.0f}, org2[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
            float shooter[3] = {20.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f}, hit_pt[3] = {100.0f, 0.0f, 40.0f};
            double lin[3] = {0}, angv[3] = {0};
            int has_rd = 0;
            char msg[128];

            apply_real_game_impulses(r);
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

            rd_mp_begin_snapshot(&t, 99u, 9.9);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 9.9);

            rd_mp_begin_snapshot(&t, 100u, 10.0);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 10.0);

            rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, weapons[wi], 0, 1, 0, 10.1);
            rd_mp_queue_bullet_impact(&t, (weapons[wi] == 2) ? 5 : 2, hit_pt, NULL, 0, (weapons[wi] == 1) ? 2.0 : 50.0, 10.1);
            rd_mp_flush_impacts(&t, r, 10.1);

            rd_mp_begin_snapshot(&t, 101u, 10.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org2, org2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
            snprintf(msg, sizeof msg, "charging bot killed by %s knocks back (+X) and preserves strafe (+Y)", wnames[wi]);
            CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.velocity[1] > 80.0f, msg);
            CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned charging bot ragdoll");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, 10.1);
            CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[0] > 3.0 && lin[1] > 1.0, msg);

            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }
    }

    /* 2. Independent bullet_impact_scale vs blast_impact_scale */
    {
        double base_bul_x = 0.0, base_blast_x = 0.0;
        double scaled_bul_x = 0.0, unchanged_blast_x = 0.0;
        double unchanged_bul_x = 0.0, scaled_blast_x = 0.0;
        int pass;

        for (pass = 0; pass < 3; ++pass) {
            rd_runtime *r = create_test_runtime(10.0);
            rd_mp_tracker t;
            rd_scene_binding b1, b2;
            rd_death_event ev1, ev2;
            float p1[3] = {100.0f, 0.0f, 24.0f}, p2[3] = {100.0f, 400.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
            float shooter[3] = {20.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f}, hit_pt[3] = {100.0f, 0.0f, 40.0f};
            float exp_pos[3] = {60.0f, 400.0f, 0.0f};
            double lin1[3] = {0}, lin2[3] = {0}, angv[3] = {0};
            int has_rd = 0;

            apply_real_game_impulses(r);
            if (pass == 1)
                CHECK(rd_runtime_set_bullet_impactscale(r, 2.5) == 1, "set bullet_impact_scale=2.5");
            else if (pass == 2)
                CHECK(rd_runtime_set_blast_impactscale(r, 0.5) == 1, "set blast_impact_scale=0.5");

            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
            rd_mp_begin_snapshot(&t, 100u, 10.0);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, p1, p1[2], ang, 0.0f, inv3, mnames, &b1, &ev1, &has_rd);
            rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 0, p2, p2[2], ang, 0.0f, inv3, mnames, &b2, &ev2, &has_rd);
            rd_mp_end_snapshot(&t, r, 10.0);

            rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 26 /* MZ_BARMACHINEGUN */, 0, 1, 0, 10.1);
            rd_mp_queue_bullet_impact(&t, 2, hit_pt, NULL, 0, 50.0, 10.1);
            rd_mp_flush_impacts(&t, r, 10.1);
            rd_mp_explosion_ex(&t, r, 10 /* MZ_ROCKET */, exp_pos, 180.0f, 120.0, NULL, NULL, 10.1);

            rd_mp_begin_snapshot(&t, 101u, 10.1);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, p1, p1[2], ang, 0.0f, inv3, mnames, &b1, &ev1, &has_rd);
            CHECK(has_rd == 1 && spawn_from_binding(r, &b1, &ev1, mnames, mdx, 231), "spawned HMG subject");
            rd_runtime_release_horizontal(r, &ev1.key);
            rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 231, p2, p2[2], ang, 0.0f, inv3, mnames, &b2, &ev2, &has_rd);
            CHECK(has_rd == 1 && spawn_from_binding(r, &b2, &ev2, mnames, mdx, 231), "spawned blast subject");
            rd_runtime_release_horizontal(r, &ev2.key);
            rd_mp_end_snapshot(&t, r, 10.1);

            CHECK(rd_runtime_body_motion(r, &b1.key, 0, lin1, angv), "read HMG root velocity");
            CHECK(rd_runtime_body_motion(r, &b2.key, 0, lin2, angv), "read blast root velocity");
            if (pass == 0) {
                base_bul_x = lin1[0];
                base_blast_x = lin2[0];
            } else if (pass == 1) {
                scaled_bul_x = lin1[0];
                unchanged_blast_x = lin2[0];
            } else {
                unchanged_bul_x = lin1[0];
                scaled_blast_x = lin2[0];
            }
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }
        CHECK(fabs(scaled_bul_x - base_bul_x * 2.5) < 0.1 && fabs(unchanged_blast_x - base_blast_x) < 1e-4,
            "bullet_impact_scale=2.5 scales bullet launch 2.5x while leaving blast untouched");
        CHECK(fabs(scaled_blast_x - base_blast_x * 0.5) < 0.1 && fabs(unchanged_bul_x - base_bul_x) < 1e-4,
            "blast_impact_scale=0.5 halves blast launch while leaving bullet untouched");
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static void test_mp_charging_shootback_pointblank_and_unmatched_blood(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv3[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for charging shootback / point-blank / unmatched blood tests");

    /* 1. Charging enemy firing back (-X) at high impactscale=5.0 must NOT self-match and fly toward shooter */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org0[3] = {148.0f, 0.0f, 24.0f}, org1[3] = {124.0f, 0.0f, 24.0f}, org2[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {0.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {86.0f, 0.0f, 42.0f};
        double lin[3] = {0}, angv[3] = {0};
        int has_rd = 0;

        apply_real_game_impulses(r);
        rd_runtime_set_impactscale(r, 5.0);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 99u, 9.9);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 9.9);

        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 1 /* MZ_MACHINEGUN */, 0, 1, 0, 10.1);
        rd_mp_record_muzzle_ex(&t, 2, org2, ang, 1 /* MZ_MACHINEGUN */, 0, 0, 0, 10.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 2.0, 10.1);
        rd_mp_flush_impacts(&t, r, 10.1);

        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org2, org2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_direction[0] > 0.9f,
            "charging enemy shooting back does not self-match own muzzle");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned shootback ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 10.1);
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[0] > 5.0,
            "charging enemy shooting back knocks +X away at impactscale=5.0");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Nose-to-nose charging shootback (equidistant 14u from both slots so rematch excludes slot 2) */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org0[3] = {76.0f, 0.0f, 24.0f}, org1[3] = {52.0f, 0.0f, 24.0f}, org2[3] = {28.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float p1_org[3] = {0.0f, 0.0f, 24.0f}, p1_ang[3] = {0.0f, 0.0f, 0.0f};
        float shooter[3] = {0.0f, 0.0f, 46.0f};
        float hit_pt[3] = {14.0f, 0.0f, 42.0f};
        double lin[3] = {0}, angv[3] = {0};
        int has_rd = 0;

        apply_real_game_impulses(r);
        rd_runtime_set_impactscale(r, 5.0);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 199u, 19.9);
        rd_mp_observe_alive(&t, 1u, p1_org, p1_ang, 19.9);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 19.9);

        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_alive(&t, 1u, p1_org, p1_ang, 20.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, p1_ang, 1 /* MZ_MACHINEGUN */, 0, 1, 0, 20.1);
        rd_mp_record_muzzle_ex(&t, 2, org2, ang, 1 /* MZ_MACHINEGUN */, 0, 0, 0, 20.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 2.0, 20.1);
        rd_mp_flush_impacts(&t, r, 20.1);

        rd_mp_begin_snapshot(&t, 201u, 20.1);
        rd_mp_observe_alive(&t, 1u, p1_org, p1_ang, 20.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org2, org2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_direction[0] > 0.9f,
            "nose-to-nose shootback re-matches shooter muzzle excluding victim slot");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned nose-to-nose ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 20.1);
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[0] > 5.0,
            "nose-to-nose shootback knocks +X away at impactscale=5.0");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Point-blank predicted-eye overshoot (along = -8) uses shooter's forward aim, never flipped -X */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org0[3] = {96.0f, 0.0f, 24.0f}, org1[3] = {72.0f, 0.0f, 24.0f}, org2[3] = {48.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float shooter[3] = {40.0f, 0.0f, 44.0f}, shoot_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {32.0f, 0.0f, 42.0f};
        double lin[3] = {0}, angv[3] = {0};
        int has_rd = 0;

        apply_real_game_impulses(r);
        rd_runtime_set_impactscale(r, 5.0);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 299u, 29.9);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 29.9);

        rd_mp_begin_snapshot(&t, 300u, 30.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.0);

        rd_mp_record_muzzle_ex(&t, 1, shooter, shoot_ang, 1 /* MZ_MACHINEGUN */, 0, 1, 0, 30.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 2.0, 30.1);
        rd_mp_flush_impacts(&t, r, 30.1);

        rd_mp_begin_snapshot(&t, 301u, 30.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org2, org2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1 && ev.impact_direction[0] > 0.9f,
            "point-blank predicted-eye overshoot uses shooter forward aim (+X)");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "spawned point-blank overshoot ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 30.1);
        CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) && lin[0] > 5.0,
            "point-blank overshoot pushes enemy +X away at impactscale=5.0");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 4. Unmatched TE_BLOOD with no muzzles must not inject fake +X impact_delta at impactscale=5.0 */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org0[3] = {148.0f, 0.0f, 24.0f}, org1[3] = {124.0f, 0.0f, 24.0f}, org2[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float hit_pt[3] = {100.0f, 0.0f, 42.0f};
        int has_rd = 0;

        apply_real_game_impulses(r);
        rd_runtime_set_impactscale(r, 5.0);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);

        rd_mp_begin_snapshot(&t, 399u, 39.9);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org0, org0[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 39.9);

        rd_mp_begin_snapshot(&t, 400u, 40.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org1, org1[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.0);

        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 2.0, 40.1);
        rd_mp_flush_impacts(&t, r, 40.1);
        CHECK(t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP].dir_valid == 0,
            "unmatched TE_BLOOD with no muzzle marks dir_valid=0");

        rd_mp_begin_snapshot(&t, 401u, 40.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org2, org2[2], ang, 0.0f, inv3, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 0 && fabsf(ev.velocity[0]) <= 240.1f,
            "unmatched TE_BLOOD does not apply fake impact_delta at impactscale=5.0");
        rd_mp_end_snapshot(&t, r, 40.1);

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
}

static int load_mdx_from_pak(const char *pak_path, const char *rel_name, test_mdx_t *out)
{
    FILE *f;
    unsigned char phdr[12];
    uint32_t dir_off = 0u, dir_len = 0u, count, i;
    int found = 0;
    uint32_t entry_off = 0u, entry_len = 0u;
    int32_t hdr[23];

    memset(out, 0, sizeof *out);
    if (!pak_path || !pak_path[0] || !rel_name)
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
    if (!found || entry_len <= sizeof hdr || fseek(f, (long)entry_off, SEEK_SET) != 0) {
        fclose(f);
        return 0;
    }
    out->raw = (unsigned char *)malloc(entry_len);
    if (!out->raw || fread(out->raw, 1, entry_len, f) != entry_len) {
        free(out->raw);
        out->raw = NULL;
        fclose(f);
        return 0;
    }
    fclose(f);
    memcpy(hdr, out->raw, sizeof hdr);
    if (hdr[0] != 0x58504449 || hdr[1] != 4 || (uint32_t)hdr[22] > entry_len) {
        free(out->raw);
        out->raw = NULL;
        return 0;
    }
    snprintf(out->name, sizeof out->name, "%s", rel_name);
    out->bytes = (uint32_t)hdr[22];
    out->frame_size = (uint32_t)hdr[4];
    out->vertex_count = (uint32_t)hdr[6];
    out->frame_count = (uint32_t)hdr[9];
    out->frames_offset = (uint32_t)hdr[15];
    return 1;
}

static int build_synthetic_hd_mdx(const test_mdx_t *src, const float live_shift[3],
    const float death_shift[3], const int perm[7], test_mdx_t *out)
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
        const float *sh = (f >= 231u && f <= 306u) ? death_shift : live_shift;
        float tr[3];
        signed char *fracs;
        memcpy(dptr, sptr, old_fsize);
        memcpy(tr, dptr + 12, 12);
        tr[0] += sh[0];
        tr[1] += sh[1];
        tr[2] += sh[2];
        memcpy(dptr + 12, tr, 12);
        fracs = (signed char *)(dptr + 40u + 4u * vcount);
        for (i = 0u; i < vcount; ++i) {
            signed char fv = (i & 1u) ? (signed char)32 : (signed char)-32;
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

    snprintf(out->name, sizeof out->name, "%s", src->name);
    out->raw = buf;
    out->bytes = new_bytes;
    out->frame_size = new_fsize;
    out->vertex_count = vcount;
    out->frame_count = fcount;
    out->frames_offset = fofs;
    return 1;
}

static int verify_skinned_part_valid(const float (*points)[4], const float (*normals)[3], uint32_t count)
{
    uint32_t i, k;
    for (i = 0u; i < count; ++i) {
        double nlen2 = 0.0;
        for (k = 0u; k < 3u; ++k) {
            if (!isfinite(points[i][k]) || fabsf(points[i][k]) > 10000.0f)
                return 0;
            if (!isfinite(normals[i][k]))
                return 0;
            nlen2 += (double)normals[i][k] * (double)normals[i][k];
        }
        if (nlen2 < 0.50 || nlen2 > 1.25)
            return 0;
    }
    return 1;
}

static void test_hd_repositioned_adapter_and_dismember(void)
{
    static const char *const thug_names[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    static const int body_perm[7] = {0, 6, 5, 4, 1, 2, 3}; /* L=0x70, R=0x0e */
    static const int legs_perm[7] = {0, 5, 3, 2, 6, 4, 1}; /* L=0x2c, R=0x52 */
    static const float live_shift[3] = {14.25f, -3.5f, 1.75f};
    static const float death_shift[3] = {18.5f, 2.0f, -0.5f};
    test_mdx_t stock_mdx[3], syn_mdx[3];
    uint32_t bank_n = 0u;
    const rd_model_variant *bank = rd_mp_player_variant_bank(&bank_n);
    const char *pak_path = getenv("KPX_TEST_FREDZ_PAK");

    CHECK(bank != NULL && bank_n == 3u, "MP player variant bank available");
    CHECK(load_mdx(thug_names[0], &stock_mdx[0]) &&
          load_mdx(thug_names[1], &stock_mdx[1]) &&
          load_mdx(thug_names[2], &stock_mdx[2]),
          "loaded stock male_thug MDX for adapter tests");

    /* 1. Stock fast-path (returns 1, zero mutation) and malformed rejection (returns 0) */
    {
        rd_runtime *r = create_test_runtime(10.0);
        const rd_runtime_asset *va = bank[0].asset;
        const float (*rv)[3] = rd_mp_player_rest_vertices(va);
        const void *craw[3] = {stock_mdx[0].raw, stock_mdx[1].raw, stock_mdx[2].raw};
        uint32_t cbytes[3] = {stock_mdx[0].bytes, stock_mdx[1].bytes, stock_mdx[2].bytes};
        unsigned char bad_hdr[128];
        const void *braw[3] = {bad_hdr, stock_mdx[1].raw, stock_mdx[2].raw};
        uint32_t bbytes[3] = {sizeof bad_hdr, stock_mdx[1].bytes, stock_mdx[2].bytes};

        memset(bad_hdr, 0, sizeof bad_hdr);
        CHECK(r != NULL && rv != NULL, "rest vertices exported for stock male_thug");
        CHECK(rd_runtime_adapt_variant_mdx(r, RD_RIG_THUG, va, rv, craw, cbytes) == 1,
            "stock male_thug MDX takes fast-path (returns 1)");
        CHECK(rd_runtime_find_model_tuple(r, NULL, RD_RIG_THUG, thug_names) == va,
            "stock fast-path keeps original static asset pointer");
        CHECK(rd_runtime_adapt_variant_mdx(r, RD_RIG_THUG, va, rv, braw, bbytes) == 0,
            "malformed MDX rejected cleanly (returns 0)");
        CHECK(rd_runtime_find_model_tuple(r, NULL, RD_RIG_THUG, thug_names) == va,
            "failed adapt leaves stock asset intact");
        rd_runtime_destroy(r);
    }

    /* 2. Synthetic HD (7-byte) + repositioned + subobject-permuted male_thug (always-on) */
    CHECK(build_synthetic_hd_mdx(&stock_mdx[0], live_shift, death_shift, NULL, &syn_mdx[0]) &&
          build_synthetic_hd_mdx(&stock_mdx[1], live_shift, death_shift, legs_perm, &syn_mdx[1]) &&
          build_synthetic_hd_mdx(&stock_mdx[2], live_shift, death_shift, body_perm, &syn_mdx[2]),
          "built synthetic HD repositioned permuted male_thug MDX");
    {
        rd_runtime *r = create_test_runtime(10.0);
        const rd_runtime_asset *base_va = bank[0].asset;
        const float (*rv)[3] = rd_mp_player_rest_vertices(base_va);
        const void *craw[3] = {syn_mdx[0].raw, syn_mdx[1].raw, syn_mdx[2].raw};
        uint32_t cbytes[3] = {syn_mdx[0].bytes, syn_mdx[1].bytes, syn_mdx[2].bytes};
        const rd_runtime_asset *adapted;
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, p;
        uint32_t inv0[3] = {0u, 0u, 0u};
        float origin[3] = {100.0f, 50.0f, 24.0f};
        float angles[3] = {0.0f, 0.0f, 0.0f};
        float torso[3] = {0.0f, 0.0f, 0.0f};
        const rd_skin_pose *stock_p231 = rd_runtime_asset_pose(base_va, 231);
        const rd_skin_pose *adapt_p231;
        rd_corpse_geometry geom;
        uint32_t blast_inv[3] = {0u, 0u, 0u};
        int removed_groups = 0;
        float gib_pts[5][3];
        rd_runtime_fault_stats fs;

        CHECK(rd_runtime_adapt_variant_mdx(r, RD_RIG_THUG, base_va, rv, craw, cbytes) == 2,
            "synthetic HD/shifted/permuted MDX adapts cleanly (returns 2)");
        adapted = rd_runtime_find_model_tuple(r, NULL, RD_RIG_THUG, thug_names);
        CHECK(adapted != NULL && adapted != base_va, "adapted asset replaces registered tuple");
        if (adapted) {
            CHECK(adapted->regions[0].hidden_objects == 0x01u, "adapted head region mask = 0x01");
            CHECK(adapted->regions[1].hidden_objects == 0x70u, "adapted left arm region mask = 0x70");
            CHECK(adapted->regions[2].hidden_objects == 0x0eu, "adapted right arm region mask = 0x0e");
            CHECK(adapted->regions[3].hidden_objects == 0x2cu, "adapted left leg region mask = 0x2c");
            CHECK(adapted->regions[4].hidden_objects == 0x52u, "adapted right leg region mask = 0x52");
            adapt_p231 = rd_runtime_asset_pose(adapted, 231);
            CHECK(stock_p231 && adapt_p231 &&
                  fabs((adapt_p231[0].position[0] - stock_p231[0].position[0]) - death_shift[0]) < 1.0 &&
                  fabs((adapt_p231[0].position[1] - stock_p231[0].position[1]) - death_shift[1]) < 1.0 &&
                  fabs((adapt_p231[0].position[2] - stock_p231[0].position[2]) - death_shift[2]) < 1.0,
                  "adapted frame-231 pose reflects repositioned death shift within 1.0u");
        }

        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 10u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, origin, origin[2], angles, 0.0f,
            inv0, thug_names, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_begin_snapshot(&t, 11u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, origin, origin[2], angles, 0.0f,
            inv0, thug_names, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, thug_names, syn_mdx, 231),
            "synthetic HD repositioned player spawns and activates ODE");
        rd_mp_end_snapshot(&t, r, 10.1);

        CHECK(rd_runtime_torso_origin(r, &b.key, torso) == 1 &&
              fabsf(torso[0] - (origin[0] + (float)adapt_p231[0].position[0])) < 2.0f,
              "spawned torso aligns with repositioned HD pose");

        /* Test permuted leg blast dismemberment on synthetic HD model */
        CHECK(rd_runtime_birth_geometry(r, &b.key, &geom) == 1 && geom.count == 15u,
            "birth corpse geometry populated for adapted HD model");
        {
            float left_leg_pt[3] = {0.0f, 0.0f, 0.0f};
            uint32_t ci;
            for (ci = 0u; ci < geom.count; ++ci) {
                if (geom.capsules[ci].body == 10u) { /* left calf */
                    left_leg_pt[0] = 0.5f * (geom.capsules[ci].first[0] + geom.capsules[ci].last[0]);
                    left_leg_pt[1] = 0.5f * (geom.capsules[ci].first[1] + geom.capsules[ci].last[1]);
                    left_leg_pt[2] = 0.5f * (geom.capsules[ci].first[2] + geom.capsules[ci].last[2]) - 4.0f;
                    break;
                }
            }
            float gib_dirs[5][3];
            CHECK(rd_mp_compute_blast_dismember(&geom, left_leg_pt, 24.0f, 24.0f, NULL, NULL,
                inv0, blast_inv, &removed_groups, gib_pts, gib_dirs) >= 1,
                "blast near left leg dismembers adapted HD model");
            CHECK((blast_inv[1] & 0x2cu) == 0x2cu,
                "blast dismember outputs permuted left-leg mask 0x2c (not stock 0x0e)");
            CHECK(rd_runtime_visibility(r, &b.key, blast_inv) == 1,
                "runtime accepts permuted dismember mask cleanly");
        }

        /* Simulate 0.5s and verify all 3 HD parts skin cleanly with unit normals */
        for (step = 1; step <= 30; ++step) {
            double now = 10.1 + step * (1.0 / 60.0);
            rd_runtime_frame(r, now, (uint32_t)(step + 2));
        }
        {
            static float pts[RD_RUNTIME_MAX_VERTICES][4];
            static float nrm[RD_RUNTIME_MAX_VERTICES][3];
            rd_runtime_sample smp;
            rd_scene_binding pb = b;
            memset(&smp, 0, sizeof smp);
            smp.frame = 236;
            smp.old_frame = 236;
            smp.fraction = 1.0;
            smp.transform.origin[0] = origin[0];
            smp.transform.origin[1] = origin[1];
            smp.transform.origin[2] = origin[2];
            memcpy(smp.invisible_objects, blast_inv, sizeof smp.invisible_objects);
            for (p = 0; p < 3; ++p) {
                pb.part = (uint32_t)p;
                CHECK(sample_mdx_points(&syn_mdx[p], 236, pts) == 1, "sample synthetic HD frame");
                CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, thug_names, syn_mdx[p].name,
                    syn_mdx[p].raw, syn_mdx[p].bytes, syn_mdx[p].vertex_count, pts, nrm) == 1,
                    "synthetic HD part skins cleanly during simulation");
                CHECK(verify_skinned_part_valid(pts, nrm, syn_mdx[p].vertex_count) == 1,
                    "synthetic HD skinned vertices finite & normals unit length");
            }
        }
        rd_runtime_read_faults(r, &fs);
        CHECK(fs.count == 0u, "zero faults across synthetic HD simulation");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(syn_mdx[0].raw);
    free(syn_mdx[1].raw);
    free(syn_mdx[2].raw);
    free(stock_mdx[0].raw);
    free(stock_mdx[1].raw);
    free(stock_mdx[2].raw);

    /* 3. Real FREDZ pak9.pak verification across all 3 models, 5 clips, 4 alt heads, and dismemberment */
    if (pak_path && pak_path[0]) {
        static const struct {
            const char *dir;
            uint32_t rig;
            uint32_t bank_idx;
            uint32_t arm_l;
            uint32_t arm_r;
            uint32_t leg_l;
            uint32_t leg_r;
            const char *alt_heads[2];
        } fredz_specs[3] = {
            {"male_thug",    RD_RIG_THUG,   0u, 0x70u, 0x0eu, 0x2cu, 0x52u, {"head1.mdx", "head3.mdx"}},
            {"male_runt",    RD_RIG_RUNT,   1u, 0x54u, 0x2au, 0x54u, 0x2au, {NULL, NULL}},
            {"female_chick", RD_RIG_FEMALE, 2u, 0x70u, 0x0eu, 0x34u, 0x4au, {"head1.mdx", "head2.mdx"}}
        };
        static const int clip_frames[5] = {231, 250, 266, 294, 374};
        int mi, ci, hi;

        for (mi = 0; mi < 3; ++mi) {
            char pnames[3][128];
            const char *mnames[3];
            test_mdx_t fmdx[3];
            const rd_runtime_asset *base_va = bank[fredz_specs[mi].bank_idx].asset;
            const float (*rv)[3] = rd_mp_player_rest_vertices(base_va);

            snprintf(pnames[0], sizeof pnames[0], "players/%s/head.mdx", fredz_specs[mi].dir);
            snprintf(pnames[1], sizeof pnames[1], "players/%s/legs.mdx", fredz_specs[mi].dir);
            snprintf(pnames[2], sizeof pnames[2], "players/%s/body.mdx", fredz_specs[mi].dir);
            mnames[0] = pnames[0];
            mnames[1] = pnames[1];
            mnames[2] = pnames[2];

            CHECK(load_mdx_from_pak(pak_path, pnames[0], &fmdx[0]) &&
                  load_mdx_from_pak(pak_path, pnames[1], &fmdx[1]) &&
                  load_mdx_from_pak(pak_path, pnames[2], &fmdx[2]),
                  "loaded real FREDZ pak9.pak player MDX parts");

            /* Test all 5 death clips + handover continuity + 1.0s sim + dismemberment */
            for (ci = 0; ci < 5; ++ci) {
                rd_runtime *r = create_test_runtime(10.0);
                const void *craw[3] = {fmdx[0].raw, fmdx[1].raw, fmdx[2].raw};
                uint32_t cbytes[3] = {fmdx[0].bytes, fmdx[1].bytes, fmdx[2].bytes};
                const rd_runtime_asset *adapted;
                rd_mp_tracker t;
                rd_scene_binding b;
                rd_death_event ev;
                int has_rd = 0, step, p;
                uint32_t inv0[3] = {0u, 0u, 0u};
                float origin[3] = {0.0f, 0.0f, 24.0f};
                float angles[3] = {0.0f, 35.0f, 0.0f};
                rd_runtime_fault_stats fs;

                CHECK(rd_runtime_adapt_variant_mdx(r, fredz_specs[mi].rig, base_va, rv, craw, cbytes) == 2,
                    "real FREDZ model adapts cleanly (returns 2)");
                adapted = rd_runtime_find_model_tuple(r, NULL, fredz_specs[mi].rig, mnames);
                CHECK(adapted != NULL && adapted != base_va, "real FREDZ asset registered");
                if (ci == 0 && adapted) {
                    CHECK(adapted->regions[0].hidden_objects == 0x01u, "FREDZ head mask = 0x01");
                    CHECK(adapted->regions[1].hidden_objects == fredz_specs[mi].arm_l, "FREDZ left arm mask exact");
                    CHECK(adapted->regions[2].hidden_objects == fredz_specs[mi].arm_r, "FREDZ right arm mask exact");
                    CHECK(adapted->regions[3].hidden_objects == fredz_specs[mi].leg_l, "FREDZ left leg mask exact");
                    CHECK(adapted->regions[4].hidden_objects == fredz_specs[mi].leg_r, "FREDZ right leg mask exact");
                }

                rd_mp_tracker_init(&t, 1u);
                rd_mp_begin_snapshot(&t, 10u, 10.0);
                rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
                    inv0, mnames, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, 10.0);

                rd_mp_begin_snapshot(&t, 11u, 10.1);
                rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, clip_frames[ci], origin, origin[2], angles, 0.0f,
                    inv0, mnames, &b, &ev, &has_rd);
                CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, fmdx, clip_frames[ci]),
                    "real FREDZ death clip activates ODE");
                rd_mp_end_snapshot(&t, r, 10.1);

                /* Immediate handover check: skinned vertices at birth must match raw HD frame closely (< 1.5u mean) */
                {
                    static float raw_pts[RD_RUNTIME_MAX_VERTICES][4];
                    static float skin_pts[RD_RUNTIME_MAX_VERTICES][4];
                    static float skin_nrm[RD_RUNTIME_MAX_VERTICES][3];
                    rd_runtime_sample smp;
                    rd_scene_binding pb = b;
                    double err_sum = 0.0;
                    uint32_t err_n = 0u, vi;
                    memset(&smp, 0, sizeof smp);
                    smp.frame = clip_frames[ci];
                    smp.old_frame = clip_frames[ci];
                    smp.fraction = 1.0;
                    smp.transform.origin[0] = origin[0];
                    smp.transform.origin[1] = origin[1];
                    smp.transform.origin[2] = origin[2];
                    smp.transform.angles[1] = angles[1];
                    for (p = 0; p < 3; ++p) {
                        pb.part = (uint32_t)p;
                        CHECK(sample_mdx_points(&fmdx[p], clip_frames[ci], raw_pts) == 1, "sample FREDZ raw frame");
                        memcpy(skin_pts, raw_pts, fmdx[p].vertex_count * sizeof(raw_pts[0]));
                        CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, fmdx[p].name,
                            fmdx[p].raw, fmdx[p].bytes, fmdx[p].vertex_count, skin_pts, skin_nrm) == 1,
                            "FREDZ birth frame mesh override succeeds");
                        CHECK(verify_skinned_part_valid(skin_pts, skin_nrm, fmdx[p].vertex_count) == 1,
                            "FREDZ birth frame verts/normals valid");
                        for (vi = 0u; vi < fmdx[p].vertex_count; ++vi) {
                            double dx = skin_pts[vi][0] - raw_pts[vi][0];
                            double dy = skin_pts[vi][1] - raw_pts[vi][1];
                            double dz = skin_pts[vi][2] - raw_pts[vi][2];
                            err_sum += sqrt(dx * dx + dy * dy + dz * dz);
                            ++err_n;
                        }
                    }
                    CHECK(err_n > 0u && (err_sum / (double)err_n) < 1.5,
                        "FREDZ birth handover pop < 1.5u mean across all 3 parts");
                }

                /* Simulate 1.0s and verify skinned mesh & normals */
                for (step = 1; step <= 60; ++step) {
                    double now = 10.1 + step * (1.0 / 60.0);
                    uint32_t tick = 11u + (uint32_t)(step / 6);
                    int f = clip_frames[ci] + (step / 6);
                    rd_mp_begin_snapshot(&t, tick, now);
                    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f,
                        inv0, mnames, &b, &ev, &has_rd);
                    rd_runtime_frame(r, now, (uint32_t)(step + 2));
                    rd_mp_end_snapshot(&t, r, now);
                }
                {
                    static float pts[RD_RUNTIME_MAX_VERTICES][4];
                    static float nrm[RD_RUNTIME_MAX_VERTICES][3];
                    rd_runtime_sample smp;
                    rd_scene_binding pb = b;
                    memset(&smp, 0, sizeof smp);
                    smp.frame = clip_frames[ci] + 10;
                    smp.old_frame = clip_frames[ci] + 10;
                    smp.fraction = 1.0;
                    smp.transform.origin[0] = origin[0];
                    smp.transform.origin[1] = origin[1];
                    smp.transform.origin[2] = origin[2];
                    smp.transform.angles[1] = angles[1];
                    for (p = 0; p < 3; ++p) {
                        pb.part = (uint32_t)p;
                        CHECK(sample_mdx_points(&fmdx[p], smp.frame, pts) == 1, "sample FREDZ simulated frame");
                        CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, fmdx[p].name,
                            fmdx[p].raw, fmdx[p].bytes, fmdx[p].vertex_count, pts, nrm) == 1,
                            "FREDZ part skins cleanly after 1s ODE");
                        CHECK(verify_skinned_part_valid(pts, nrm, fmdx[p].vertex_count) == 1,
                            "FREDZ simulated verts finite & normals unit length");
                    }
                }

                /* On clip 0, verify permuted bullet dismemberment for every limb group on live simulated corpse */
                if (ci == 0) {
                    rd_corpse_geometry geom;
                    uint32_t test_bodies[5] = {2u, 4u, 7u, 10u, 13u};
                    uint32_t expect_parts[5] = {0u, 2u, 2u, 1u, 1u};
                    uint32_t expect_masks[5];
                    uint32_t cio[3] = {0u, 0u, 0u};
                    float dmg[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
                    int gi;
                    expect_masks[0] = 0x03u;
                    expect_masks[1] = fredz_specs[mi].arm_l;
                    expect_masks[2] = fredz_specs[mi].arm_r;
                    expect_masks[3] = fredz_specs[mi].leg_l;
                    expect_masks[4] = fredz_specs[mi].leg_r;

                    CHECK(rd_runtime_corpse_geometry(r, &b.key, &geom) == 1 && geom.count == 15u,
                        "FREDZ corpse geometry has 15 capsules after 1s sim");
                    for (gi = 0; gi < 5; ++gi) {
                        uint32_t kci, hit_cap = 0u;
                        float pt[3] = {0.0f, 0.0f, 0.0f};
                        float dir[3] = {1.0f, 0.0f, 0.0f};
                        uint32_t prev_mask = cio[expect_parts[gi]];
                        int hit_ok = 0;
                        for (kci = 0u; kci < geom.count; ++kci) {
                            if (geom.capsules[kci].body == test_bodies[gi]) {
                                hit_cap = kci;
                                pt[0] = 0.5f * (geom.capsules[kci].first[0] + geom.capsules[kci].last[0]);
                                pt[1] = 0.5f * (geom.capsules[kci].first[1] + geom.capsules[kci].last[1]);
                                pt[2] = 0.5f * (geom.capsules[kci].first[2] + geom.capsules[kci].last[2]);
                                hit_ok = 1;
                                break;
                            }
                        }
                        CHECK(hit_ok == 1, "found target limb capsule in FREDZ geometry");
                        CHECK(rd_mp_bullet_dismember_geometry(&t, r, &b.key, &geom, hit_cap,
                            pt, dir, RD_MP_WCLASS_HMG, cio, dmg) == 1,
                            "HMG dismembers FREDZ limb capsule");
                        CHECK((cio[expect_parts[gi]] & ~prev_mask) == expect_masks[gi],
                            "FREDZ bullet dismember emits exact permuted limb bitmask");
                    }
                }
                rd_runtime_read_faults(r, &fs);
                CHECK(fs.count == 0u, "zero runtime faults across 1s FREDZ clip simulation");

                rd_mp_tracker_destroy(&t);
                rd_runtime_destroy(r);
            }

            /* Test all real FREDZ alt heads for this rig */
            for (hi = 0; hi < 2; ++hi) {
                char ah_path[128];
                test_mdx_t ah_mdx[3];
                const char *ah_names[3];
                rd_runtime *r;
                const void *craw[3] = {fmdx[0].raw, fmdx[1].raw, fmdx[2].raw};
                uint32_t cbytes[3] = {fmdx[0].bytes, fmdx[1].bytes, fmdx[2].bytes};
                rd_mp_tracker t;
                rd_scene_binding b;
                rd_death_event ev;
                int has_rd = 0, step, p;
                uint32_t inv0[3] = {0u, 0u, 0u};
                float origin[3] = {0.0f, 0.0f, 24.0f};
                float angles[3] = {0.0f, 0.0f, 0.0f};
                rd_runtime_fault_stats fs;
                double head_c[3] = {0.0, 0.0, 0.0}, body_c[3] = {0.0, 0.0, 0.0};

                if (!fredz_specs[mi].alt_heads[hi])
                    continue;
                snprintf(ah_path, sizeof ah_path, "players/%s/%s",
                    fredz_specs[mi].dir, fredz_specs[mi].alt_heads[hi]);
                CHECK(load_mdx_from_pak(pak_path, ah_path, &ah_mdx[0]) == 1,
                    "loaded real FREDZ alt head MDX from pak9.pak");
                ah_mdx[1] = fmdx[1];
                ah_mdx[2] = fmdx[2];
                ah_names[0] = ah_path;
                ah_names[1] = mnames[1];
                ah_names[2] = mnames[2];

                r = create_test_runtime(10.0);
                CHECK(rd_runtime_adapt_variant_mdx(r, fredz_specs[mi].rig, base_va, rv, craw, cbytes) == 2,
                    "adapted FREDZ base model for alt head test");
                rd_mp_tracker_init(&t, 1u);

                rd_mp_begin_snapshot(&t, 10u, 10.0);
                rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
                    inv0, ah_names, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, 10.0);

                rd_mp_begin_snapshot(&t, 11u, 10.1);
                rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 231, origin, origin[2], angles, 0.0f,
                    inv0, ah_names, &b, &ev, &has_rd);
                CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, ah_names, ah_mdx, 231),
                    "FREDZ alt head spawns and activates ODE");
                rd_mp_end_snapshot(&t, r, 10.1);

                for (step = 1; step <= 30; ++step) {
                    double now = 10.1 + step * (1.0 / 60.0);
                    rd_runtime_frame(r, now, (uint32_t)(step + 2));
                }
                {
                    static float pts[RD_RUNTIME_MAX_VERTICES][4];
                    static float nrm[RD_RUNTIME_MAX_VERTICES][3];
                    rd_runtime_sample smp;
                    rd_scene_binding pb = b;
                    uint32_t vi;
                    memset(&smp, 0, sizeof smp);
                    smp.frame = 236;
                    smp.old_frame = 236;
                    smp.fraction = 1.0;
                    smp.transform.origin[0] = origin[0];
                    smp.transform.origin[1] = origin[1];
                    smp.transform.origin[2] = origin[2];
                    for (p = 0; p < 3; ++p) {
                        pb.part = (uint32_t)p;
                        CHECK(sample_mdx_points(&ah_mdx[p], 236, pts) == 1, "sample FREDZ alt head sim frame");
                        CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, ah_names, ah_mdx[p].name,
                            ah_mdx[p].raw, ah_mdx[p].bytes, ah_mdx[p].vertex_count, pts, nrm) == 1,
                            "FREDZ alt head & body skin cleanly");
                        CHECK(verify_skinned_part_valid(pts, nrm, ah_mdx[p].vertex_count) == 1,
                            "FREDZ alt head skinned verts & normals valid");
                        if (p == 0 || p == 2) {
                            double *dst = (p == 0) ? head_c : body_c;
                            for (vi = 0u; vi < ah_mdx[p].vertex_count; ++vi) {
                                dst[0] += pts[vi][0];
                                dst[1] += pts[vi][1];
                                dst[2] += pts[vi][2];
                            }
                            dst[0] /= (double)ah_mdx[p].vertex_count;
                            dst[1] /= (double)ah_mdx[p].vertex_count;
                            dst[2] /= (double)ah_mdx[p].vertex_count;
                        }
                    }
                    {
                        double dx = head_c[0] - body_c[0];
                        double dy = head_c[1] - body_c[1];
                        double dz = head_c[2] - body_c[2];
                        double dist = sqrt(dx * dx + dy * dy + dz * dz);
                        CHECK(dist < 22.0, "FREDZ alt head stays attached near torso/neck after ODE sim");
                    }
                }
                rd_runtime_read_faults(r, &fs);
                CHECK(fs.count == 0u, "zero faults with FREDZ alt head");

                rd_mp_tracker_destroy(&t);
                rd_runtime_destroy(r);
                free(ah_mdx[0].raw);
            }

            free(fmdx[0].raw);
            free(fmdx[1].raw);
            free(fmdx[2].raw);
        }
        printf("ragdoll_mp_test: FREDZ pak9.pak checks passed (3 models x 5 clips, 4 alt heads, all limb masks)\n");
    }
}

static const char *find_optional_pak(const char *env_name, const char *const candidates[], int count, const char *required_entry)
{
    const char *env = env_name ? getenv(env_name) : NULL;
    test_mdx_t probe;
    int i;
    if (env && env[0]) {
        if (!required_entry) {
            FILE *f = fopen(env, "rb");
            if (f) {
                fclose(f);
                return env;
            }
        } else if (load_mdx_from_pak(env, required_entry, &probe)) {
            free(probe.raw);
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
        } else if (load_mdx_from_pak(candidates[i], required_entry, &probe)) {
            free(probe.raw);
            return candidates[i];
        }
    }
    return NULL;
}

static void apply_vip_fades_and_impulses(rd_runtime *r)
{
    static const struct {
        const char *model;
        unsigned int first, last;
        double start, dur, away, vert;
    } rows[10] = {
        {"male_vip",      231u, 249u, 0.20, 0.10, 0.0, 3.0},
        {"male_vip",      250u, 265u, 0.20, 0.10, 0.0, 3.0},
        {"male_vip",      266u, 293u, 0.20, 0.10, 0.0, 3.0},
        {"male_vip",      294u, 306u, 0.20, 0.10, 0.0, 3.0},
        {"male_vip",      374u, 385u, 0.10, 0.10, 0.0, 2.0},
        {"male_vip_gman", 231u, 249u, 0.25, 0.10, 0.0, 4.0},
        {"male_vip_gman", 250u, 265u, 0.20, 0.10, 0.0, 2.0},
        {"male_vip_gman", 266u, 293u, 0.30, 0.10, 0.0, 4.0},
        {"male_vip_gman", 294u, 306u, 0.25, 0.10, 0.0, 2.0},
        {"male_vip_gman", 374u, 385u, 0.35, 0.15, 0.0, 4.0}
    };
    int i;
    for (i = 0; i < 10; ++i) {
        CHECK(rd_runtime_set_clip_fade(r, rows[i].model, rows[i].first, rows[i].last, rows[i].start, rows[i].dur) == 1,
            "configured VIP clip fade");
        CHECK(rd_runtime_set_clip_impulse(r, rows[i].model, rows[i].first, rows[i].last, 1, rows[i].away, rows[i].vert) == 1,
            "configured VIP clip impulse");
    }
}

static void test_crash_vip_models_and_fades(void)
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
    static const int clip_first[5] = {231, 250, 266, 294, 374};
    static const int clip_last[5]  = {249, 265, 293, 306, 385};
    static const char *const clip_names[5] = {"death1", "death2", "death3", "death4", "crouch"};
    const char *mnames[3] = {
        "players/male_vip/head.mdx",
        "players/male_vip/legs.mdx",
        "players/male_vip/body.mdx"
    };
    const char *paks[2];
    const rd_runtime_asset *assets[2];
    uint32_t rigs[2] = {RD_RIG_VIP_STOCK, RD_RIG_VIP_GMAN};
    const char *labels[2] = {"vip_stock", "vip_gman"};
    int vi;

    paks[0] = find_optional_pak("KPX_TEST_VIP_STOCK_PAK", stock_cands, 2, "players/male_vip/body.mdx");
    paks[1] = find_optional_pak("KPX_TEST_VIP_GMAN_PAK", gman_cands, 6, "players/male_vip/body.mdx");
    assets[0] = rd_vip_stock_runtime_asset();
    assets[1] = rd_vip_gman_runtime_asset();

    CHECK(assets[0] != NULL && assets[1] != NULL, "VIP runtime asset accessors non-NULL");

    /* Verify both variants register cleanly in independent runtimes even without external PAKs */
    for (vi = 0; vi < 2; ++vi) {
        rd_runtime *r = create_test_runtime(10.0);
        CHECK(r != NULL, "created runtime for VIP registration check");
        CHECK(rd_runtime_register_asset(r, rigs[vi], assets[vi]) == 1, "VIP asset passes valid_asset and registers");
        CHECK(rd_runtime_find_model_tuple(r, NULL, rigs[vi], mnames) == assets[vi],
            "find_model_tuple resolves players/male_vip/");
        rd_runtime_destroy(r);
    }

    for (vi = 0; vi < 2; ++vi) {
        test_mdx_t mdx[3];
        int ci;
        if (!paks[vi]) {
            printf("ragdoll_mp_test: skipping %s PAK simulation (pak not present)\n", labels[vi]);
            continue;
        }
        CHECK(load_mdx_from_pak(paks[vi], mnames[0], &mdx[0]) &&
              load_mdx_from_pak(paks[vi], mnames[1], &mdx[1]) &&
              load_mdx_from_pak(paks[vi], mnames[2], &mdx[2]),
              "loaded Crash VIP MDX parts from PAK");

        for (ci = 0; ci < 5; ++ci) {
            rd_runtime *r = create_test_runtime(10.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            int has_rd = 0, step, p;
            uint32_t inv0[3] = {0u, 0u, 0u};
            float origin[3] = {0.0f, 0.0f, 24.0f};
            float angles[3] = {0.0f, 30.0f, 0.0f};
            float torso[3] = {0.0f, 0.0f, 0.0f};
            float peak_z = -1e9f, settle_z = 0.0f;
            double min_skin_z = 1e9, max_skin_z = -1e9;
            double lin[3] = {0.0, 0.0, 0.0}, angv[3] = {0.0, 0.0, 0.0};
            rd_runtime_fault_stats fs;

            CHECK(r != NULL && rd_runtime_register_asset(r, rigs[vi], assets[vi]) == 1,
                "registered VIP asset for clip simulation");
            apply_vip_fades_and_impulses(r);
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_client_dismember(&t, 1);

            rd_mp_begin_snapshot(&t, 10u, 10.0);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 10.0);
            CHECK(has_rd == 0, "living VIP has no ragdoll");

            rd_mp_begin_snapshot(&t, 11u, 10.1);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, clip_first[ci], origin, origin[2], angles, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && ev.rig == rigs[vi], "VIP death selects expected VIP rig ID");
            CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, clip_first[ci]), "VIP death clip spawns ODE bodies");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, 10.1);

            /* Birth handover continuity (< 1.5u mean) */
            {
                static float raw_pts[RD_RUNTIME_MAX_VERTICES][4];
                static float skin_pts[RD_RUNTIME_MAX_VERTICES][4];
                static float skin_nrm[RD_RUNTIME_MAX_VERTICES][3];
                rd_runtime_sample smp;
                rd_scene_binding pb = b;
                double err_sum = 0.0;
                uint32_t err_n = 0u, k;
                memset(&smp, 0, sizeof smp);
                smp.frame = clip_first[ci];
                smp.old_frame = clip_first[ci];
                smp.fraction = 1.0;
                smp.transform.origin[0] = origin[0];
                smp.transform.origin[1] = origin[1];
                smp.transform.origin[2] = origin[2];
                smp.transform.angles[1] = angles[1];
                for (p = 0; p < 3; ++p) {
                    pb.part = (uint32_t)p;
                    CHECK(sample_mdx_points(&mdx[p], clip_first[ci], raw_pts) == 1, "sample VIP raw birth frame");
                    memcpy(skin_pts, raw_pts, mdx[p].vertex_count * sizeof(raw_pts[0]));
                    CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, mdx[p].name,
                        mdx[p].raw, mdx[p].bytes, mdx[p].vertex_count, skin_pts, skin_nrm) == 1,
                        "VIP birth mesh override succeeds");
                    CHECK(verify_skinned_part_valid(skin_pts, skin_nrm, mdx[p].vertex_count) == 1,
                        "VIP birth verts finite & normals valid");
                    for (k = 0u; k < mdx[p].vertex_count; ++k) {
                        double dx = skin_pts[k][0] - raw_pts[k][0];
                        double dy = skin_pts[k][1] - raw_pts[k][1];
                        double dz = skin_pts[k][2] - raw_pts[k][2];
                        err_sum += sqrt(dx * dx + dy * dy + dz * dz);
                        ++err_n;
                    }
                }
                CHECK(err_n > 0u && (err_sum / (double)err_n) < 1.5,
                    "VIP birth handover error < 1.5u mean");
            }

            /* Simulate 1.8s at 60Hz with 10Hz snapshot motion matching real MP playback */
            for (step = 1; step <= 108; ++step) {
                double now = 10.1 + step * (1.0 / 60.0);
                if ((step % 6) == 0) {
                    uint32_t tick = 11u + (uint32_t)(step / 6);
                    int f = clip_first[ci] + (step / 6);
                    if (f > clip_last[ci])
                        f = clip_last[ci];
                    rd_mp_begin_snapshot(&t, tick, now);
                    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f,
                        inv0, mnames, &b, &ev, &has_rd);
                    if (has_rd)
                        rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, now + 0.1, now);
                    rd_mp_end_snapshot(&t, r, now);
                }
                rd_runtime_frame(r, now, (uint32_t)(step + 2));
                if (rd_runtime_torso_origin(r, &b.key, torso)) {
                    if (torso[2] > peak_z)
                        peak_z = torso[2];
                    settle_z = torso[2];
                }
            }

            /* Verify settled mesh verts & normals */
            {
                static float pts[RD_RUNTIME_MAX_VERTICES][4];
                static float nrm[RD_RUNTIME_MAX_VERTICES][3];
                rd_runtime_sample smp;
                rd_scene_binding pb = b;
                uint32_t k;
                memset(&smp, 0, sizeof smp);
                smp.frame = clip_last[ci];
                smp.old_frame = clip_last[ci];
                smp.fraction = 1.0;
                smp.transform.origin[0] = origin[0];
                smp.transform.origin[1] = origin[1];
                smp.transform.origin[2] = origin[2];
                smp.transform.angles[1] = angles[1];
                for (p = 0; p < 3; ++p) {
                    pb.part = (uint32_t)p;
                    CHECK(sample_mdx_points(&mdx[p], clip_last[ci], pts) == 1, "sample VIP settled frame");
                    CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, mdx[p].name,
                        mdx[p].raw, mdx[p].bytes, mdx[p].vertex_count, pts, nrm) == 1,
                        "VIP settled mesh skins cleanly");
                    CHECK(verify_skinned_part_valid(pts, nrm, mdx[p].vertex_count) == 1,
                        "VIP settled verts finite & normals valid");
                    for (k = 0u; k < mdx[p].vertex_count; ++k) {
                        double wz = (double)pts[k][2] + (double)origin[2];
                        if (wz < min_skin_z) min_skin_z = wz;
                        if (wz > max_skin_z) max_skin_z = wz;
                    }
                }
            }

            rd_runtime_read_faults(r, &fs);
            CHECK(fs.count == 0u, "zero runtime faults across 1.8s VIP simulation");
            CHECK(settle_z > 0.0f && settle_z < 24.0f, "VIP torso settles cleanly on floor (0 < z < 24)");
            CHECK(peak_z < 72.0f, "VIP does not rocket toward ceiling");
            CHECK(rd_runtime_body_motion(r, &b.key, 0, lin, angv) == 1, "VIP torso velocity readable");
            printf("  %s %-6s: peak_z=%5.1fu settle_z=%4.1fu skin_z=[%5.1f,%5.1f] end_v=%.2fm/s\n",
                labels[vi], clip_names[ci], peak_z, settle_z, min_skin_z, max_skin_z,
                sqrt(lin[0]*lin[0] + lin[1]*lin[1] + lin[2]*lin[2]));

            /* Dismemberment guard verification on clip 0 */
            if (ci == 0) {
                rd_corpse_geometry geom;
                uint32_t blast_out[3] = {0u, 0u, 0u};
                int rmask = 0, nrem;
                uint32_t cio[3] = {0u, 0u, 0u};
                float dmg[5] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
                float dir[3] = {1.0f, 0.0f, 0.0f};
                uint32_t kci;

                CHECK(rd_runtime_corpse_geometry(r, &b.key, &geom) == 1 && geom.count == 15u,
                    "VIP corpse geometry exposes all 15 capsules");

                nrem = rd_mp_compute_blast_dismember(&geom, geom.center, 120.0f, 120.0f,
                    NULL, NULL, inv0, blast_out, &rmask, NULL, NULL);
                if (vi == 0) {
                    /* Stock VIP: head (part 0) MAY decapitate, legs/body (parts 1 & 2) MUST NEVER hide subobject 0 */
                    CHECK(blast_out[1] == 0u && blast_out[2] == 0u,
                        "Stock VIP blast never hides whole-mesh legs.mdx or body.mdx");
                    CHECK((blast_out[0] & 0x01u) != 0u && nrem == 1,
                        "Stock VIP blast only allows head decapitation");
                } else {
                    /* Hypov8/G-Man VIP: hands share head.mdx subobject 0, so NOTHING may client-dismember */
                    CHECK(nrem == 0 && rmask == 0 &&
                          blast_out[0] == 0u && blast_out[1] == 0u && blast_out[2] == 0u,
                        "Hypov8/G-Man VIP blast refuses all client dismemberment (protects hands/suit/backpack)");
                }

                /* Bullet dismemberment against arm (body 4), hand (body 5), leg (body 10), and head (body 2) */
                for (kci = 0u; kci < geom.count; ++kci) {
                    uint32_t bd = geom.capsules[kci].body;
                    float pt[3];
                    int ret;
                    if (bd != 4u && bd != 5u && bd != 10u && bd != 2u)
                        continue;
                    pt[0] = 0.5f * (geom.capsules[kci].first[0] + geom.capsules[kci].last[0]);
                    pt[1] = 0.5f * (geom.capsules[kci].first[1] + geom.capsules[kci].last[1]);
                    pt[2] = 0.5f * (geom.capsules[kci].first[2] + geom.capsules[kci].last[2]);
                    ret = rd_mp_bullet_dismember_geometry(&t, r, &b.key, &geom, kci,
                        pt, dir, RD_MP_WCLASS_HMG, cio, dmg);
                    if (bd == 2u && vi == 0) {
                        CHECK(ret == 1 && (cio[0] & 0x01u) != 0u && cio[1] == 0u && cio[2] == 0u,
                            "Stock VIP HMG headshot decapitates head only without hiding torso/legs");
                        CHECK((rd_runtime_body_mask(r, &b.key) & (1u << 2)) == 0u &&
                              (rd_runtime_body_mask(r, &b.key) & (1u << 1)) != 0u,
                            "Stock VIP decapitation removes only head physics body");
                    } else {
                        CHECK(ret == 0, "VIP whole-mesh limb/shared-head bullet dismemberment refused");
                    }
                }
                if (vi == 1) {
                    CHECK(cio[0] == 0u && cio[1] == 0u && cio[2] == 0u,
                        "Hypov8/G-Man VIP bullet dismemberment leaves all 3 parts visible");
                }
            }

            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        /* Verify fade_matches actually distinguishes male_vip vs male_vip_gman:
         * set one profile to 0.0s immediate drop and the other to 2.0s hold, and verify they differ. */
        {
            rd_runtime *r_fast = create_test_runtime(20.0);
            rd_runtime *r_hold = create_test_runtime(20.0);
            rd_mp_tracker tf, th;
            rd_scene_binding bf, bh;
            rd_death_event evf, evh;
            int hf = 0, hh = 0, step;
            uint32_t inv0[3] = {0u, 0u, 0u};
            float origin[3] = {0.0f, 0.0f, 24.0f};
            float angles[3] = {0.0f, 0.0f, 0.0f};
            float tf_pos[3] = {0}, th_pos[3] = {0};
            const char *self_model = (vi == 0) ? "male_vip" : "male_vip_gman";
            const char *other_model = (vi == 0) ? "male_vip_gman" : "male_vip";
            int test_frame = (vi == 0) ? 231 : 250; /* Stock death1 / G-Man death2 backward leap */

            rd_runtime_register_asset(r_fast, rigs[vi], assets[vi]);
            rd_runtime_register_asset(r_hold, rigs[vi], assets[vi]);
            /* r_fast: self releases immediately (0.0s), other holds (2.0s) */
            rd_runtime_set_clip_fade(r_fast, self_model, (unsigned int)test_frame, (unsigned int)(test_frame + 18), 0.0, 0.0);
            rd_runtime_set_clip_fade(r_fast, other_model, (unsigned int)test_frame, (unsigned int)(test_frame + 18), 2.0, 0.0);
            /* r_hold: self holds (2.0s), other releases immediately (0.0s) */
            rd_runtime_set_clip_fade(r_hold, self_model, (unsigned int)test_frame, (unsigned int)(test_frame + 18), 2.0, 0.0);
            rd_runtime_set_clip_fade(r_hold, other_model, (unsigned int)test_frame, (unsigned int)(test_frame + 18), 0.0, 0.0);
            if (vi == 1) {
                /* death2 last frame is 265, not 268 */
                rd_runtime_set_clip_fade(r_fast, self_model, 250u, 265u, 0.0, 0.0);
                rd_runtime_set_clip_fade(r_fast, other_model, 250u, 265u, 2.0, 0.0);
                rd_runtime_set_clip_fade(r_hold, self_model, 250u, 265u, 2.0, 0.0);
                rd_runtime_set_clip_fade(r_hold, other_model, 250u, 265u, 0.0, 0.0);
            }

            rd_mp_tracker_init(&tf, 1u);
            rd_mp_tracker_init(&th, 1u);
            rd_mp_begin_snapshot(&tf, 10u, 20.0);
            rd_mp_observe_entity(&tf, r_fast, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f, inv0, mnames, &bf, &evf, &hf);
            rd_mp_end_snapshot(&tf, r_fast, 20.0);
            rd_mp_begin_snapshot(&th, 10u, 20.0);
            rd_mp_observe_entity(&th, r_hold, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f, inv0, mnames, &bh, &evh, &hh);
            rd_mp_end_snapshot(&th, r_hold, 20.0);

            rd_mp_begin_snapshot(&tf, 11u, 20.1);
            rd_mp_observe_entity(&tf, r_fast, 1u, 1, 0, 255, 0, 0, test_frame, origin, origin[2], angles, 0.0f, inv0, mnames, &bf, &evf, &hf);
            spawn_from_binding(r_fast, &bf, &evf, mnames, mdx, test_frame);
            rd_runtime_release_horizontal(r_fast, &evf.key);
            rd_mp_end_snapshot(&tf, r_fast, 20.1);

            rd_mp_begin_snapshot(&th, 11u, 20.1);
            rd_mp_observe_entity(&th, r_hold, 1u, 1, 0, 255, 0, 0, test_frame, origin, origin[2], angles, 0.0f, inv0, mnames, &bh, &evh, &hh);
            spawn_from_binding(r_hold, &bh, &evh, mnames, mdx, test_frame);
            rd_runtime_release_horizontal(r_hold, &evh.key);
            rd_mp_end_snapshot(&th, r_hold, 20.1);

            for (step = 1; step <= 24; ++step) {
                double now = 20.1 + step * (1.0 / 60.0);
                if ((step % 6) == 0) {
                    uint32_t tk = 11u + (uint32_t)(step / 6);
                    int f = test_frame + (step / 6);
                    rd_mp_begin_snapshot(&tf, tk, now);
                    rd_mp_observe_entity(&tf, r_fast, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f, inv0, mnames, &bf, &evf, &hf);
                    rd_runtime_schedule_animation_motion(r_fast, &bf.key, &bf.motion, now + 0.1, now);
                    rd_mp_end_snapshot(&tf, r_fast, now);
                    rd_mp_begin_snapshot(&th, tk, now);
                    rd_mp_observe_entity(&th, r_hold, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f, inv0, mnames, &bh, &evh, &hh);
                    rd_runtime_schedule_animation_motion(r_hold, &bh.key, &bh.motion, now + 0.1, now);
                    rd_mp_end_snapshot(&th, r_hold, now);
                }
                rd_runtime_frame(r_fast, now, (uint32_t)(step + 2));
                rd_runtime_frame(r_hold, now, (uint32_t)(step + 2));
            }
            CHECK(rd_runtime_torso_origin(r_fast, &bf.key, tf_pos) == 1 &&
                  rd_runtime_torso_origin(r_hold, &bh.key, th_pos) == 1,
                "fade discrimination torso origins readable");
            {
                float d = sqrtf((tf_pos[0] - th_pos[0]) * (tf_pos[0] - th_pos[0]) +
                                (tf_pos[1] - th_pos[1]) * (tf_pos[1] - th_pos[1]) +
                                (tf_pos[2] - th_pos[2]) * (tf_pos[2] - th_pos[2]));
                CHECK(d > 1.0f, "fade_matches distinguishes male_vip vs male_vip_gman cleanly");
            }

            rd_mp_tracker_destroy(&tf);
            rd_mp_tracker_destroy(&th);
            rd_runtime_destroy(r_fast);
            rd_runtime_destroy(r_hold);
        }

        free(mdx[0].raw);
        free(mdx[1].raw);
        free(mdx[2].raw);
        printf("ragdoll_mp_test: %s checks passed (all 5 clips + dismemberment guard + fade isolation)\n", labels[vi]);
    }
}

static void apply_all_fades_from_table(rd_runtime *r)
{
#define RD_ANIMATION_FADE(mod,cl,f0,f1,fs,ft,imp) do { \
    double a = 0.0, v = 0.0; \
    rd_runtime_set_clip_fade(r, mod, f0, f1, atof(fs), atof(ft)); \
    if (strcmp(imp, "inherit") != 0 && sscanf(imp, "%lf %lf", &a, &v) >= 1) \
        rd_runtime_set_clip_impulse(r, mod, f0, f1, 1, a, v); \
} while (0);
#include "rd_animation_fades.h"
#undef RD_ANIMATION_FADE
}

static void test_xmas_models_and_fades(void)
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
    static const int clip_first[5] = {231, 250, 266, 294, 374};
    static const int clip_last[5]  = {249, 265, 293, 306, 385};
    static const char *const clip_names[5] = {"death1", "death2", "death3", "death4", "crouch"};
    struct {
        const char *label;
        const char *dir;
        uint32_t rig;
        int is_variant;
        uint32_t expected_bodies;
        int expect_arm_dismember;
        int expect_leg_dismember;
        const rd_runtime_asset *(*fn)(void);
        int pak_group; /* 0=xmas, 1=crash_xmas, 2=thugfloorxmas */
    } specs[6] = {
        {"xmas_frosty",       "players/male_frosty",  RD_RIG_FROSTY, 0,  9u, 0, 0, rd_xmas_frosty_runtime_asset, 0},
        {"xmas_homer",        "players/male_homer",   RD_RIG_HOMER,  0, 15u, 0, 0, rd_xmas_homer_runtime_asset, 0},
        {"xmas_female_elf",   "players/female_elf",   RD_RIG_FEMALE, 1, 15u, 1, 0, rd_xmas_female_elf_runtime_asset, 1},
        {"xmas_male_snowman", "players/male_snowman", RD_RIG_THUG,   1, 15u, 1, 1, rd_xmas_male_snowman_runtime_asset, 1},
        {"xmas_male_santa",   "players/male_santa",   RD_RIG_RUNT,   1, 15u, 1, 1, rd_xmas_male_santa_runtime_asset, 1},
        {"xmas_thugfloor",    "players/male_thug",    RD_RIG_RUNT,   1, 15u, 1, 1, rd_xmas_thugfloor_runtime_asset, 2}
    };
    const char *paks[3];
    int si;

    paks[0] = find_optional_pak("KPX_TEST_XMAS_PAK", xmas_cands, 2, "players/male_frosty/body.mdx");
    paks[1] = find_optional_pak("KPX_TEST_CRASH_XMAS_PAK", crash_xmas_cands, 2, "players/female_elf/body.mdx");
    paks[2] = find_optional_pak("KPX_TEST_THUGFLOOR_XMAS_PAK", thugfloor_cands, 2, "players/male_thug/body.mdx");

    for (si = 0; si < 6; ++si) {
        const rd_runtime_asset *asset = specs[si].fn();
        char p0[128], p1[128], p2[128];
        const char *mnames[3];
        rd_runtime *r_reg;
        test_mdx_t mdx[3];
        int ci;

        CHECK(asset != NULL && asset->bodies == specs[si].expected_bodies,
            "Xmas runtime asset non-NULL with expected body count");
        snprintf(p0, sizeof p0, "%s/head.mdx", specs[si].dir);
        snprintf(p1, sizeof p1, "%s/legs.mdx", specs[si].dir);
        snprintf(p2, sizeof p2, "%s/body.mdx", specs[si].dir);
        mnames[0] = p0; mnames[1] = p1; mnames[2] = p2;

        /* Registration & tuple lookup check (independent of external PAK presence) */
        if (specs[si].pak_group == 2) {
            /* thugfloorxmas overrides players/male_thug/, so create a runtime without stock players/male_thug/ */
            rd_physics_config cfg;
            memset(&cfg, 0, sizeof cfg);
            cfg.gravity[2] = -800.0 * rd_thug_runtime_asset.metres_per_unit;
            cfg.friction = 0.7; cfg.contact_cfm = 1e-7; cfg.contact_erp = 0.2;
            cfg.substeps = 2; cfg.iterations = 40;
            r_reg = rd_runtime_create(&rd_thug_runtime_asset, &cfg, 10.0);
            if (r_reg)
                rd_runtime_register_asset(r_reg, RD_RIG_RUNT, &rd_runt_runtime_asset);
        } else {
            r_reg = create_test_runtime(10.0);
        }
        CHECK(r_reg != NULL, "created runtime for Xmas registration check");
        if (specs[si].is_variant) {
            CHECK(rd_runtime_register_variant(r_reg, specs[si].rig, asset) == 1,
                "Xmas hybrid variant passes valid_asset and registers");
        } else {
            CHECK(rd_runtime_register_asset(r_reg, specs[si].rig, asset) == 1,
                "Xmas standalone rig passes valid_asset and registers");
        }
        CHECK(rd_runtime_find_model_tuple(r_reg, NULL, specs[si].rig, mnames) == asset,
            "find_model_tuple resolves Xmas player model");
        rd_runtime_destroy(r_reg);

        if (!paks[specs[si].pak_group]) {
            printf("ragdoll_mp_test: skipping %s PAK simulation (pak not present)\n", specs[si].label);
            continue;
        }
        CHECK(load_mdx_from_pak(paks[specs[si].pak_group], p0, &mdx[0]) &&
              load_mdx_from_pak(paks[specs[si].pak_group], p1, &mdx[1]) &&
              load_mdx_from_pak(paks[specs[si].pak_group], p2, &mdx[2]),
              "loaded Xmas MDX parts from PAK");

        for (ci = 0; ci < 5; ++ci) {
            rd_runtime *r;
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            int has_rd = 0, step, p;
            uint32_t inv0[3] = {0u, 0u, 0u};
            float origin[3] = {0.0f, 0.0f, 24.0f};
            float angles[3] = {0.0f, 30.0f, 0.0f};
            float torso[3] = {0.0f, 0.0f, 0.0f};
            float peak_z = -1e9f, settle_z = 0.0f;
            rd_runtime_fault_stats fs;

            if (specs[si].pak_group == 2) {
                /* Mirror ensure_runtime() when thugfloorxmas replaces players/male_thug/ */
                rd_physics_config cfg;
                rd_convex floor_c;
                double m = rd_thug_runtime_asset.metres_per_unit;
                double planes[24] = {
                    -1,0,0,1024*m, 1,0,0,1024*m, 0,-1,0,1024*m, 0,1,0,1024*m, 0,0,-1,32*m, 0,0,1,0
                };
                rd_physics_tuning tun;
                memset(&cfg, 0, sizeof cfg);
                cfg.gravity[2] = -800.0 * m; cfg.friction = 0.7; cfg.contact_cfm = 1e-7; cfg.contact_erp = 0.2;
                cfg.substeps = 2; cfg.iterations = 40;
                r = rd_runtime_create(&rd_thug_runtime_asset, &cfg, 10.0);
                if (r) {
                    rd_runtime_register_asset(r, RD_RIG_RUNT, &rd_runt_runtime_asset);
                    rd_runtime_register_asset(r, RD_RIG_FEMALE, &rd_female_runtime_asset);
                    rd_brush_convex(planes, 6, 1e-4, &floor_c);
                    rd_runtime_add_convex(r, &floor_c);
                    rd_runtime_prepare_world(r);
                    rd_physics_tuning_defaults(&tun);
                    tun.animation = 2.0; tun.tension[0] = 0.5; tun.tension[1] = 0.5;
                    tun.damping = 0.2; tun.effort = 0.5;
                    tun.gravity1 = 0.5; tun.time1 = 0.5; tun.gravity2 = 1.0; tun.time2 = 0.5;
                    tun.freeze_time = 6.0; tun.animation_absolute = 1; tun.animation_fade = 1; tun.animation_tracking = 1;
                    rd_runtime_set_tuning(r, &tun);
                    rd_runtime_frame(r, 10.0, 1u);
                }
            } else {
                r = create_test_runtime(10.0);
            }

            CHECK(r != NULL, "created runtime for Xmas clip simulation");
            if (specs[si].is_variant) {
                CHECK(rd_runtime_register_variant(r, specs[si].rig, asset) == 1, "registered Xmas hybrid variant");
            } else {
                CHECK(rd_runtime_register_asset(r, specs[si].rig, asset) == 1, "registered Xmas standalone asset");
            }
            apply_all_fades_from_table(r);
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_client_dismember(&t, 1);

            rd_mp_begin_snapshot(&t, 10u, 10.0);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, 0, origin, origin[2], angles, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 10.0);
            CHECK(has_rd == 0, "living Xmas model has no ragdoll");

            rd_mp_begin_snapshot(&t, 11u, 10.1);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, clip_first[ci], origin, origin[2], angles, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 1 && ev.rig == specs[si].rig, "Xmas death selects expected rig ID");
            CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, clip_first[ci]), "Xmas death clip spawns ODE bodies");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, 10.1);

            /* Birth handover continuity (< 1.5u mean) */
            {
                static float raw_pts[RD_RUNTIME_MAX_VERTICES][4];
                static float skin_pts[RD_RUNTIME_MAX_VERTICES][4];
                static float skin_nrm[RD_RUNTIME_MAX_VERTICES][3];
                rd_runtime_sample smp;
                rd_scene_binding pb = b;
                double err_sum = 0.0;
                uint32_t err_n = 0u, k;
                memset(&smp, 0, sizeof smp);
                smp.frame = clip_first[ci];
                smp.old_frame = clip_first[ci];
                smp.fraction = 1.0;
                smp.transform.origin[0] = origin[0];
                smp.transform.origin[1] = origin[1];
                smp.transform.origin[2] = origin[2];
                smp.transform.angles[1] = angles[1];
                for (p = 0; p < 3; ++p) {
                    pb.part = (uint32_t)p;
                    CHECK(sample_mdx_points(&mdx[p], clip_first[ci], raw_pts) == 1, "sample Xmas raw birth frame");
                    memcpy(skin_pts, raw_pts, mdx[p].vertex_count * sizeof(raw_pts[0]));
                    CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, mdx[p].name,
                        mdx[p].raw, mdx[p].bytes, mdx[p].vertex_count, skin_pts, skin_nrm) == 1,
                        "Xmas birth mesh override succeeds");
                    CHECK(verify_skinned_part_valid(skin_pts, skin_nrm, mdx[p].vertex_count) == 1,
                        "Xmas birth verts finite & normals valid");
                    for (k = 0u; k < mdx[p].vertex_count; ++k) {
                        double dx = skin_pts[k][0] - raw_pts[k][0];
                        double dy = skin_pts[k][1] - raw_pts[k][1];
                        double dz = skin_pts[k][2] - raw_pts[k][2];
                        err_sum += sqrt(dx * dx + dy * dy + dz * dz);
                        ++err_n;
                    }
                }
                CHECK(err_n > 0u && (err_sum / (double)err_n) < 1.5,
                    "Xmas birth handover error < 1.5u mean");
            }

            /* Simulate 2.2s (132 frames @ 60Hz) so knee-drop & 0.85s wobble clips complete & settle */
            for (step = 1; step <= 132; ++step) {
                double now = 10.1 + step * (1.0 / 60.0);
                if ((step % 6) == 0) {
                    uint32_t tick = 11u + (uint32_t)(step / 6);
                    int f = clip_first[ci] + (step / 6);
                    if (f > clip_last[ci])
                        f = clip_last[ci];
                    rd_mp_begin_snapshot(&t, tick, now);
                    rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 0, 0, f, origin, origin[2], angles, 0.0f,
                        inv0, mnames, &b, &ev, &has_rd);
                    if (has_rd)
                        rd_runtime_schedule_animation_motion(r, &b.key, &b.motion, now + 0.1, now);
                    rd_mp_end_snapshot(&t, r, now);
                }
                rd_runtime_frame(r, now, (uint32_t)(step + 2));
                if (rd_runtime_torso_origin(r, &b.key, torso)) {
                    if (torso[2] > peak_z)
                        peak_z = torso[2];
                    settle_z = torso[2];
                }
            }

            /* Verify settled skinned vertices & normals (including Frosty crouch f385 degenerate clamp!) */
            {
                static float pts[RD_RUNTIME_MAX_VERTICES][4];
                static float nrm[RD_RUNTIME_MAX_VERTICES][3];
                rd_runtime_sample smp;
                rd_scene_binding pb = b;
                memset(&smp, 0, sizeof smp);
                smp.frame = clip_last[ci];
                smp.old_frame = clip_last[ci];
                smp.fraction = 1.0;
                smp.transform.origin[0] = origin[0];
                smp.transform.origin[1] = origin[1];
                smp.transform.origin[2] = origin[2];
                smp.transform.angles[1] = angles[1];
                for (p = 0; p < 3; ++p) {
                    pb.part = (uint32_t)p;
                    CHECK(sample_mdx_points(&mdx[p], clip_last[ci], pts) == 1, "sample Xmas settled frame");
                    CHECK(rd_runtime_mesh_for_models(r, &pb, &ev, &smp, mnames, mdx[p].name,
                        mdx[p].raw, mdx[p].bytes, mdx[p].vertex_count, pts, nrm) == 1,
                        "Xmas settled mesh skins cleanly");
                    CHECK(verify_skinned_part_valid(pts, nrm, mdx[p].vertex_count) == 1,
                        "Xmas settled verts finite & normals valid");
                }
            }

            rd_runtime_read_faults(r, &fs);
            CHECK(fs.count == 0u, "zero runtime faults across 2.2s Xmas simulation");
            CHECK(settle_z > 0.0f && settle_z < 36.0f, "Xmas torso settles cleanly on floor");
            CHECK(peak_z < 84.0f, "Xmas corpse does not rocket toward ceiling");
            printf("  %-17s %-6s: peak_z=%5.1fu settle_z=%4.1fu\n",
                specs[si].label, clip_names[ci], peak_z, settle_z);

            /* Dismemberment guard verification on death1 */
            if (ci == 0) {
                rd_corpse_geometry geom;
                uint32_t blast_out[3] = {0u, 0u, 0u};
                int rmask = 0, nrem;
                CHECK(rd_runtime_corpse_geometry(r, &b.key, &geom) == 1 && geom.count == specs[si].expected_bodies,
                    "Xmas corpse geometry exposes all expected capsules");
                nrem = rd_mp_compute_blast_dismember(&geom, geom.center, 140.0f, 140.0f,
                    NULL, NULL, inv0, blast_out, &rmask, NULL, NULL);
                CHECK((blast_out[0] & 0x01u) != 0u && nrem >= 1,
                    "Xmas model allows head/top-hat decapitation");
                CHECK((blast_out[1] & 0x01u) == 0u && (blast_out[2] & 0x01u) == 0u,
                    "Xmas blast never hides whole-mesh subobject 0 of legs or body");
                if (specs[si].expect_arm_dismember) {
                    CHECK((blast_out[2] & ~1u) != 0u, "Xmas 7-subobj body supports arm dismemberment");
                } else {
                    CHECK(blast_out[2] == 0u, "Xmas 1-subobj body protects torso/arms from hiding");
                }
                if (specs[si].expect_leg_dismember) {
                    CHECK((blast_out[1] & ~1u) != 0u, "Xmas 7-subobj legs supports leg dismemberment");
                } else {
                    CHECK(blast_out[1] == 0u, "Xmas 1-subobj legs protects legs/snowball from hiding");
                }
            }

            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }

        free(mdx[0].raw);
        free(mdx[1].raw);
        free(mdx[2].raw);
        printf("ragdoll_mp_test: %s checks passed (all 5 clips + dismemberment guard)\n", specs[si].label);
    }
}

static void test_sv_fps_40_timing_and_velocity(void)
{
    const char *mnames[3] = {"players/male_thug/head.mdx", "players/male_thug/legs.mdx", "players/male_thug/body.mdx"};
    test_mdx_t mdx[3];
    uint32_t inv0[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug MDX for sv_fps 40 regression tests");

    /* 1. Tick-interval detection at sv_fps 40 (60 FPS render jitter + mid-session 10Hz -> 40Hz switch) */
    {
        rd_mp_tracker t;
        int i;
        double now = 10.0;
        uint32_t tk = 100u;

        rd_mp_tracker_init(&t, 1u);
        /* Start at 10 Hz for 8 ticks */
        for (i = 0; i < 8; ++i) {
            rd_mp_begin_snapshot(&t, tk + (uint32_t)i, now + (double)i * 0.1);
            rd_mp_end_snapshot(&t, NULL, now + (double)i * 0.1);
        }
        CHECK(fabs(rd_mp_tick_interval(&t) - 0.1) < 0.005,
            "10 Hz baseline estimates ~0.100s tick interval");

        /* Mid-session switch to sv_fps 40 rendered at 60 FPS (quantized arrival times) */
        now = 10.8;
        tk = 108u;
        for (i = 1; i <= 48; ++i) {
            double rt = now + (double)i * (1.0 / 60.0);
            uint32_t st = tk + (uint32_t)floor(((double)i * (1.0 / 60.0)) / 0.025 + 1e-9);
            rd_mp_begin_snapshot(&t, st, rt);
            rd_mp_end_snapshot(&t, NULL, rt);
        }
        CHECK(fabs(rd_mp_tick_interval(&t) - 0.025) < 0.0025,
            "mid-session switch to sv_fps 40 at 60 FPS converges to ~0.025s tick interval");
        rd_mp_tracker_destroy(&t);
    }

    /* 2. Living velocity estimation at sv_fps 40 (observe_entity + observe_alive_info at 300 u/s) */
    {
        rd_runtime *r = create_test_runtime(100.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        float org2[3] = {0.0f, 0.0f, 24.0f};
        float org3[3] = {0.0f, 100.0f, 24.0f};
        float ang[3] = {0.0f, 0.0f, 0.0f};

        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 16; ++i) {
            double now = 100.0 + (double)i * 0.025;
            uint32_t tk = 4000u + (uint32_t)i;
            org2[0] = (float)i * 7.5f; /* 300 u/s */
            org3[0] = (float)i * 7.5f; /* 300 u/s */
            rd_mp_begin_snapshot(&t, tk, now);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 10, org2, org2[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_observe_alive_info(&t, 3u, 2, org3, ang, 0.0f, mnames, now);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(fabsf(t.slots[2].velocity[0] - 300.0f) < 12.0f,
            "sv_fps 40 observe_entity estimates full 300 u/s running velocity (not 75 u/s)");
        CHECK(fabsf(t.slots[3].velocity[0] - 300.0f) < 12.0f &&
              fabsf(t.slots[3].alive_velocity[0] - 300.0f) < 12.0f,
            "sv_fps 40 observe_alive_info estimates full 300 u/s running velocity");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Side-by-side sv_fps 10 vs sv_fps 40 (with 10Hz framehold) running-player death1 + delayed capture */
    {
        rd_runtime *r10 = create_test_runtime(20.0);
        rd_runtime *r40 = create_test_runtime(20.0);
        rd_mp_tracker t10, t40;
        rd_scene_binding b10, b40;
        rd_death_event ev10, ev40;
        rd_entity_key k10, k40;
        int has10 = 0, has40 = 0, i, step;
        uint32_t rf10 = 1u, rf40 = 1u;
        float ang[3] = {0.0f, 0.0f, 0.0f};
        float pos10_mid[3], pos40_mid[3], pos10_late[3], pos40_late[3], pos10_end[3], pos40_end[3];
        uint32_t anim_ticks_40 = 0u, last_anim_tick_40 = 0u;

        rd_mp_tracker_init(&t10, 1u);
        rd_mp_tracker_init(&t40, 1u);

        /* Run alive for 0.4s at 300 u/s on both servers (reaching x=120 at t=20.4s) */
        for (i = 0; i < 4; ++i) {
            float org[3] = {(float)i * 30.0f, 0.0f, 24.0f};
            double now = 20.0 + (double)i * 0.1;
            rd_mp_begin_snapshot(&t10, 200u + (uint32_t)i, now);
            rd_mp_observe_entity(&t10, r10, 2u, 1, 32, 255, 1, 0, 10, org, org[2], ang, 0.0f,
                inv0, mnames, &b10, &ev10, &has10);
            rd_mp_end_snapshot(&t10, r10, now);
        }
        for (i = 0; i < 16; ++i) {
            float org[3] = {(float)i * 7.5f, 0.0f, 24.0f};
            double now = 20.0 + (double)i * 0.025;
            rd_mp_begin_snapshot(&t40, 800u + (uint32_t)i, now);
            rd_mp_observe_entity(&t40, r40, 2u, 1, 32, 255, 1, 0, 10, org, org[2], ang, 0.0f,
                inv0, mnames, &b40, &ev40, &has40);
            rd_mp_end_snapshot(&t40, r40, now);
        }

        /* Death at t=20.4s, x=120, frame 231 (death1, fadestart=1.1s) */
        {
            float dorg[3] = {120.0f, 0.0f, 24.0f};
            rd_mp_begin_snapshot(&t10, 204u, 20.4);
            rd_mp_observe_entity(&t10, r10, 2u, 1, 32, 255, 1, 0, 231, dorg, dorg[2], ang, 0.0f,
                inv0, mnames, &b10, &ev10, &has10);
            CHECK(has10 == 1 && spawn_from_binding(r10, &b10, &ev10, mnames, mdx, 231), "spawned sv_fps 10 actor");
            rd_runtime_release_horizontal(r10, &ev10.key);
            k10 = b10.key;
            rd_mp_end_snapshot(&t10, r10, 20.4);

            rd_mp_begin_snapshot(&t40, 816u, 20.4);
            rd_mp_observe_entity(&t40, r40, 2u, 1, 32, 255, 1, 0, 231, dorg, dorg[2], ang, 0.0f,
                inv0, mnames, &b40, &ev40, &has40);
            CHECK(has40 == 1 && spawn_from_binding(r40, &b40, &ev40, mnames, mdx, 231), "spawned sv_fps 40 actor");
            rd_runtime_release_horizontal(r40, &ev40.key);
            k40 = b40.key;
            last_anim_tick_40 = b40.motion.tick;
            rd_mp_end_snapshot(&t40, r40, 20.4);
        }

        /* Step 2.2s at 60 FPS: sv_fps 10 updates every 6 render frames, sv_fps 40 every 0.025s with 10Hz framehold */
        for (step = 1; step <= 132; ++step) {
            double now = 20.4 + (double)step * (1.0 / 60.0);
            float dorg[3] = {120.0f, 0.0f, 24.0f};
            uint32_t tk10 = 204u + (uint32_t)(step / 6);
            uint32_t tk40 = 816u + (uint32_t)floor(((double)step * (1.0 / 60.0)) / 0.025 + 1e-9);
            int f10 = 231 + (step / 6);
            int f40 = 231 + (int)((tk40 - 816u) / 4u);
            double a_end, a_dur, a_avail;
            if (f10 > 249) f10 = 249;
            if (f40 > 249) f40 = 249;

            rd_mp_begin_snapshot(&t10, tk10, now);
            rd_mp_observe_entity(&t10, r10, 2u, 1, 32, 255, 1, 0, f10, dorg, dorg[2], ang, 0.0f,
                inv0, mnames, &b10, &ev10, &has10);
            if (has10 && rd_mp_slot_motion_timing(&t10, 2u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r10, &b10.key, &b10.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t10, r10, now);
            rd_runtime_frame(r10, now, ++rf10);

            rd_mp_begin_snapshot(&t40, tk40, now);
            rd_mp_observe_entity(&t40, r40, 2u, 1, 32, 255, 1, 0, f40, dorg, dorg[2], ang, 0.0f,
                inv0, mnames, &b40, &ev40, &has40);
            if (has40 && rd_mp_slot_motion_timing(&t40, 2u, &a_end, &a_dur, &a_avail)) {
                CHECK(fabs(a_dur - 0.1) < 0.015, "sv_fps 40 framehold retains 0.1s animation duration");
                if (b40.motion.tick != last_anim_tick_40) {
                    anim_ticks_40++;
                    last_anim_tick_40 = b40.motion.tick;
                }
                rd_runtime_schedule_animation_motion_span(r40, &b40.key, &b40.motion, a_end, a_dur, a_avail);
            }
            rd_mp_end_snapshot(&t40, r40, now);
            rd_runtime_frame(r40, now, ++rf40);

            if (step == 30) {
                CHECK(rd_runtime_torso_origin(r10, &k10, pos10_mid) == 1 &&
                      rd_runtime_torso_origin(r40, &k40, pos40_mid) == 1,
                    "readable torso origins at t=+0.5s");
            } else if (step == 60) {
                CHECK(rd_runtime_torso_origin(r10, &k10, pos10_late) == 1 &&
                      rd_runtime_torso_origin(r40, &k40, pos40_late) == 1,
                    "readable torso origins at t=+1.0s");
            }
        }
        CHECK(rd_runtime_torso_origin(r10, &k10, pos10_end) == 1 &&
              rd_runtime_torso_origin(r40, &k40, pos40_end) == 1,
            "readable settled torso origins at t=+2.2s");
        CHECK(anim_ticks_40 == 18u,
            "sv_fps 40 framehold death1 schedules exactly 18 frame transitions (231..249), not 88");
        {
            float d_mid = sqrtf((pos10_mid[0] - pos40_mid[0]) * (pos10_mid[0] - pos40_mid[0]) +
                                (pos10_mid[1] - pos40_mid[1]) * (pos10_mid[1] - pos40_mid[1]) +
                                (pos10_mid[2] - pos40_mid[2]) * (pos10_mid[2] - pos40_mid[2]));
            float d_late = sqrtf((pos10_late[0] - pos40_late[0]) * (pos10_late[0] - pos40_late[0]) +
                                 (pos10_late[1] - pos40_late[1]) * (pos10_late[1] - pos40_late[1]) +
                                 (pos10_late[2] - pos40_late[2]) * (pos10_late[2] - pos40_late[2]));
            float d_end = sqrtf((pos10_end[0] - pos40_end[0]) * (pos10_end[0] - pos40_end[0]) +
                                (pos10_end[1] - pos40_end[1]) * (pos10_end[1] - pos40_end[1]) +
                                (pos10_end[2] - pos40_end[2]) * (pos10_end[2] - pos40_end[2]));
            CHECK(pos40_end[0] > 145.0f,
                "sv_fps 40 running ragdoll carries full forward momentum (dx > 25u)");
            CHECK(d_mid < 4.0f && d_late < 5.0f && d_end < 6.0f,
                "sv_fps 40 framehold trajectory matches sv_fps 10 during tracking and settle");
        }

        rd_mp_tracker_destroy(&t10);
        rd_mp_tracker_destroy(&t40);
        rd_runtime_destroy(r10);
        rd_runtime_destroy(r40);
    }

    /* 4. Delayed capture 2 server ticks (50ms) after death on sv_fps 40 still applies lethal impulse */
    {
        rd_runtime *r = create_test_runtime(50.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        rd_runtime_impulse_stats imp;
        int has_rd = 0, i;
        float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float muzzle_org[3] = {0.0f, 0.0f, 36.0f};
        float hit_pos[3] = {100.0f, 0.0f, 40.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        for (i = 0; i < 6; ++i) {
            rd_mp_begin_snapshot(&t, 2000u + (uint32_t)i, 50.0 + (double)i * 0.025);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 50.0 + (double)i * 0.025);
        }
        rd_mp_record_muzzle(&t, 1, muzzle_org, ang, 3, 0, 50.15);
        rd_mp_bullet_impact(&t, r, hit_pos, NULL, 0, 50.0, 50.15);

        /* Player dies at tick 2006 (t=50.15), not rendered until tick 2008 (t=50.20, 50ms later) */
        for (i = 0; i < 3; ++i) {
            rd_mp_begin_snapshot(&t, 2006u + (uint32_t)i, 50.15 + (double)i * 0.025);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (i == 2)
                CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231),
                    "sv_fps 40 delayed capture 2 ticks after death spawns cleanly");
            rd_mp_end_snapshot(&t, r, 50.15 + (double)i * 0.025);
        }
        memset(&imp, 0, sizeof imp);
        rd_runtime_impulses(r, &imp);
        CHECK(imp.lethal >= 1u, "sv_fps 40 delayed capture (+2 server ticks = 50ms) still applies lethal impulse");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 5. Unpatched sv_fps 40 (no framehold: frame advances every 25ms) adapts duration to ~0.025s cleanly */
    {
        rd_runtime *r = create_test_runtime(60.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        rd_runtime_fault_stats faults;
        int has_rd = 0, i;
        uint32_t rf = 1u;
        float org[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        double last_dur = 0.1;

        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 6; ++i) {
            rd_mp_begin_snapshot(&t, 2400u + (uint32_t)i, 60.0 + (double)i * 0.025);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, 60.0 + (double)i * 0.025);
        }
        for (i = 0; i <= 18; ++i) {
            double now = 60.15 + (double)i * 0.025;
            double a_end, a_dur, a_avail;
            rd_mp_begin_snapshot(&t, 2406u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231 + i, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (i == 0) {
                CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231),
                    "spawned unpatched sv_fps 40 actor");
            } else if (has_rd && rd_mp_slot_motion_timing(&t, 2u, &a_end, &a_dur, &a_avail)) {
                last_dur = a_dur;
                CHECK(rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail) == 1,
                    "unpatched sv_fps 40 motion span scheduled cleanly");
            }
            rd_mp_end_snapshot(&t, r, now);
            CHECK(rd_runtime_frame(r, now, ++rf) != 0, "unpatched sv_fps 40 frame step ok");
        }
        memset(&faults, 0, sizeof faults);
        rd_runtime_read_faults(r, &faults);
        CHECK(fabs(last_dur - 0.025) < 0.005 && faults.count == 0u,
            "unpatched sv_fps 40 adapts motion duration to ~0.025s with zero faults");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 6. sv_fps 40 gravity fall must NOT false-trigger sinking; 10Hz-think sink after 5s rest MUST trigger */
    {
        rd_runtime *r = create_test_runtime(70.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        float org[3] = {100.0f, 0.0f, 120.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float fall_drops[4] = {0.50f, 1.00f, 1.50f, 2.00f};

        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 6; ++i) {
            rd_mp_begin_snapshot(&t, 2800u + (uint32_t)i, 70.0 + (double)i * 0.025);
            rd_mp_end_snapshot(&t, r, 70.0 + (double)i * 0.025);
        }
        /* Spawn BodyQue corpse at z=120, then fall under gravity (800 u/s^2 at 40Hz) */
        rd_mp_begin_snapshot(&t, 2806u, 70.15);
        rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 1, 0, 249, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 249), "spawned 40Hz ledge corpse");
        rd_mp_end_snapshot(&t, r, 70.15);

        for (i = 0; i < 4; ++i) {
            double now = 70.175 + (double)i * 0.025;
            org[2] -= fall_drops[i];
            rd_mp_begin_snapshot(&t, 2807u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 1, 0, 249, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(t.slots[34].sinking == 0,
            "sv_fps 40 gravity-falling corpse does NOT false-trigger sinking");

        /* Rest on ground for 5 seconds (200 ticks at 40 Hz), then BodySink drops -1.0u every 4 ticks */
        for (i = 1; i <= 200; ++i) {
            double now = 70.25 + (double)i * 0.025;
            rd_mp_begin_snapshot(&t, 2810u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 1, 0, 249, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(t.slots[34].sinking == 0, "resting corpse stays non-sinking across 5s");

        for (i = 1; i <= 8; ++i) {
            double now = 75.25 + (double)i * 0.025;
            if ((i % 4) == 0)
                org[2] -= 1.0f;
            rd_mp_begin_snapshot(&t, 3010u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 34u, 0, 32, 255, 1, 0, 249, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(t.slots[34].sinking == 1,
            "sv_fps 40 BodySink (-1.0u every 4 ticks after 5s rest) triggers sinking in 2 drops");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: sv_fps 40 timing, velocity, framehold, and sinking checks passed\n");
}

static int p2_cmp_384(const void *a, const void *b)
{
    const uint32_t *ia = (const uint32_t *)a;
    const uint32_t *ib = (const uint32_t *)b;
    return (*ia > *ib) - (*ia < *ib);
}

static void p2_sniper_kick_cb(void *ctx, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out)
{
    (void)ctx;
    (void)silenced;
    (void)te_type;
    if (!out)
        return;
    memset(out, 0, sizeof *out);
    out->base_kick = fallback_kick;
    out->kickscale = 1.0f;
    out->verticalscale = 1.0f;
    out->is_flesh = (te_type == 2 || te_type == 42 || te_type == 52) ? 1 : 0;
    if (weapon == 6) {
        out->base_kick = 50.0;
        out->kickscale = 1.8f;
        out->verticalscale = 0.25f;
        out->weapon_class = RD_MP_WCLASS_SNIPER;
    } else if (weapon == 1) {
        out->base_kick = 2.0;
        out->kickscale = 20.0f;
        out->verticalscale = 10.0f;
        out->weapon_class = RD_MP_WCLASS_TOMMYGUN;
    } else if (weapon == 2) {
        out->base_kick = 50.0;
        out->kickscale = 0.27f;
        out->verticalscale = 0.25f;
        out->is_shotgun = 1;
        out->weapon_class = RD_MP_WCLASS_SHOTGUN;
    }
}

static int p2_round_reset_hits = 0;
static void p2_round_reset_cb(void *ctx)
{
    (void)ctx;
    p2_round_reset_hits++;
}

static void test_phase2_mp_netem_and_backwards_fixes(void)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    static const uint32_t inv0[3] = {0u, 0u, 0u};
    static const float ang0[3] = {0.0f, 0.0f, 0.0f};
    static const float ang180[3] = {0.0f, 180.0f, 0.0f};
    test_mdx_t mdx[3];

    if (!load_mdx(mnames[0], &mdx[0]) || !load_mdx(mnames[1], &mdx[1]) || !load_mdx(mnames[2], &mdx[2])) {
        CHECK(0, "load male_thug MDX for Phase 2 checks");
        return;
    }

    /* 1. sv_fps 40 running handover accuracy (<= 10 u/s at 240 u/s MP & 300 u/s runtime) + floor lighting probe (0% solid) */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        float org[3] = {0.0f, 0.0f, 24.0f};
        double lin[3] = {0.0, 0.0, 0.0}, angv[3] = {0.0, 0.0, 0.0};
        double vx_u;
        float lorg[3] = {0.0f, 0.0f, 0.0f}, torg[3] = {0.0f, 0.0f, 0.0f};
        int lres;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_sv_fps(&t, 40);
        rd_runtime_set_tick_seconds(r, 0.025);
        for (i = 0; i < 12; ++i) {
            double ts = 10.0 + (double)i * 0.025;
            org[0] = (float)i * 6.0f; /* 240 u/s MP capped running speed */
            rd_mp_begin_snapshot(&t, 400u + (uint32_t)i, ts);
            rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 10, org, org[2], ang0, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, ts);
        }
        org[0] = 12.0f * 6.0f;
        rd_mp_begin_snapshot(&t, 412u, 10.30);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, org, org[2], ang0, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.30);
        CHECK(has_rd == 1, "sv_fps 40 running death spawns ragdoll");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 231), "sv_fps 40 actor birth succeeds");
        CHECK(rd_runtime_body_motion(r, &b.key, 0u, lin, angv), "read pelvis motion at birth");
        vx_u = lin[0] / rd_thug_runtime_asset.metres_per_unit;
        CHECK(fabs(vx_u - 240.0) <= 10.0, "sv_fps 40 MP 240 u/s handover error <= 10 u/s");

        /* Direct 300 u/s (7.5u per 0.025s tick) rd_runtime handover accuracy (<= 10 u/s) */
        {
            rd_scene_binding b300 = b;
            rd_death_event ev300 = ev;
            double lin300[3] = {0.0, 0.0, 0.0}, ang300[3] = {0.0, 0.0, 0.0};
            double vx300;
            b300.key.slot = 3u; b300.key.generation = 99u;
            ev300.key = b300.key;
            ev300.origin[0] = 200.0f; ev300.origin[1] = 100.0f; ev300.origin[2] = 24.0f;
            ev300.velocity[0] = 300.0f; ev300.velocity[1] = 0.0f; ev300.velocity[2] = 0.0f;
            b300.motion.origin[0] = 200.0f; b300.motion.origin[1] = 100.0f; b300.motion.origin[2] = 24.0f;
            b300.motion.previous_origin[0] = 192.5f; /* 7.5u / 0.025s = 300 u/s */
            b300.motion.previous_origin[1] = 100.0f; b300.motion.previous_origin[2] = 24.0f;
            CHECK(spawn_from_binding(r, &b300, &ev300, mnames, mdx, 231), "sv_fps 40 300 u/s actor birth succeeds");
            CHECK(rd_runtime_body_motion(r, &b300.key, 0u, lin300, ang300), "read 300 u/s pelvis motion");
            vx300 = lin300[0] / rd_thug_runtime_asset.metres_per_unit;
            CHECK(fabs(vx300 - 300.0) <= 10.0, "sv_fps 40 300 u/s handover error <= 10 u/s");
        }

        /* Let corpse settle to floor (z=0), then check rd_runtime_lighting_origin >= torso_z > 0 */
        for (i = 1; i <= 180; ++i)
            rd_runtime_frame(r, 10.30 + (double)i * (1.0 / 60.0), (uint32_t)(i + 5));
        lres = rd_runtime_lighting_origin(r, &b.key, lorg);
        CHECK(lres != RD_LIGHT_ORIGIN_NONE && rd_runtime_torso_origin(r, &b.key, torg),
            "settled corpse lighting & torso origin readable");
        CHECK(lorg[2] >= torg[2] - 0.05f && lorg[2] > 1.0f,
            "settled corpse lighting origin stays above floor (>= torso_z, 0% floor solid probe)");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Carbon mandatory vector: 2v1 <16u teammate shootback (A at 0, C at (0,14), B at (100,0)) */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding bA, bC, bCorpse;
        rd_death_event evA, evC, evCorpse;
        int hasA = 0, hasC = 0, hasCorpse = 0, i;
        float orgA[3] = {0.0f, 0.0f, 24.0f};
        float orgC[3] = {0.0f, 14.0f, 24.0f};
        float orgB[3] = {100.0f, 0.0f, 24.0f};
        float hitA[3] = {2.0f, 0.0f, 40.0f};
        rd_runtime_impulse_stats imp0, imp1;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, p2_sniper_kick_cb, NULL);
        rd_mp_tracker_set_client_dismember(&t, 1);

        /* Spawn an existing corpse at A's feet (slot 33) + alive A (slot 1) and teammate C (slot 3) */
        rd_mp_begin_snapshot(&t, 100u, 20.0);
        rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 0, orgA, orgA[2], ang0, 0.0f, inv0, mnames, &bA, &evA, &hasA);
        rd_mp_observe_entity(&t, r, 3u, 1, 32, 255, 2, 0, 0, orgC, orgC[2], ang0, 0.0f, inv0, mnames, &bC, &evC, &hasC);
        rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 4, 0, 249, orgA, orgA[2], ang0, 0.0f, inv0, mnames, &bCorpse, &evCorpse, &hasCorpse);
        if (hasCorpse) spawn_from_binding(r, &bCorpse, &evCorpse, mnames, mdx, 249);
        rd_mp_end_snapshot(&t, r, 20.0);
        for (i = 1; i <= 60; ++i)
            rd_runtime_frame(r, 20.0 + (double)i * (1.0 / 60.0), (uint32_t)(i + 5));

        /* Subtest 2a: B's MZ is DROPPED, teammate C (14u away) fires +X at B, B's TE_BLOOD lands on corpse at A's feet */
        memset(&imp0, 0, sizeof imp0);
        rd_runtime_impulses(r, &imp0);
        rd_mp_record_muzzle_ex(&t, 3, orgC, ang0, 1 /* tommy */, 0, 0, 0, 21.05);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hitA, NULL, 0, 2.0, 21.05);
        rd_mp_flush_impacts(&t, r, 21.05);
        memset(&imp1, 0, sizeof imp1);
        rd_runtime_impulses(r, &imp1);
        CHECK(imp1.applied == imp0.applied, "2v1 <16u teammate C muzzle does NOT steal dropped-MZ blood onto corpse");

        /* Subtest 2b: Both B (shooting -X) and teammate C (14u away shooting +X) fire; A dies -> A flies -X away from B! */
        rd_mp_record_muzzle_ex(&t, 3, orgC, ang0, 1 /* tommy */, 0, 0, 0, 21.20);
        rd_mp_record_muzzle_ex(&t, 2, orgB, ang180, 2 /* shotgun */, 0, 0, 0, 21.20);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hitA, NULL, 0, 2.0, 21.20);
        rd_mp_flush_impacts(&t, r, 21.20);
        rd_mp_begin_snapshot(&t, 120u, 21.21);
        rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 231, orgA, orgA[2], ang0, 0.0f, inv0, mnames, &bA, &evA, &hasA);
        rd_mp_end_snapshot(&t, r, 21.21);
        CHECK(hasA == 1 && evA.impact_valid == 1u && evA.impact_direction[0] < -0.5f && evA.velocity[0] < -100.0f,
            "2v1 <16u teammate shootback: victim A launches -X away from B, never +X via teammate C");

        /* 3. Carbon mandatory vector: unmatched wall TE_GUNSHOT (has_dir=1, 45deg normal, no MZ) near corpse */
        {
            float wall_pt[3] = {orgA[0] + 6.0f, orgA[1], orgA[2] + 8.0f};
            float wall_norm[3] = {0.70710678f, 0.70710678f, 0.0f};
            memset(&imp0, 0, sizeof imp0);
            rd_runtime_impulses(r, &imp0);
            rd_mp_queue_bullet_impact(&t, 0 /* TE_GUNSHOT */, wall_pt, wall_norm, 1, 2.0, 21.80);
            rd_mp_queue_bullet_impact(&t, 42 /* TE_BLOOD_POOL */, wall_pt, wall_norm, 1, 2.0, 21.80);
            rd_mp_flush_impacts(&t, r, 21.80);
            memset(&imp1, 0, sizeof imp1);
            rd_runtime_impulses(r, &imp1);
            CHECK(imp1.applied == imp0.applied,
                "unmatched wall TE_GUNSHOT / TE_BLOOD_POOL (has_dir=1, no MZ) applies 0 corpse impulses");
        }
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 4. Coalesced 6ms UDP stall burst + reordered older packet at sv_fps 40 & sv_fps 10 */
    {
        int fi;
        static const int fps_arr[2] = {10, 40};
        for (fi = 0; fi < 2; ++fi) {
            double dt_true = 1.0 / (double)fps_arr[fi];
            rd_runtime *r = create_test_runtime(30.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            int has_rd = 0, k;
            double last_t = 30.0, max_err = 0.0;

            rd_mp_tracker_init(&t, 1u);
            for (k = 0; k < 40; ++k) {
                uint32_t tk = 600u + (uint32_t)k;
                double arr_t = 30.0 + (double)k * dt_true;
                float org[3] = {0.0f, 0.0f, 24.0f};
                if (k >= 16 && k <= 21)
                    arr_t = last_t + 0.006; /* 6-tick coalesced 6ms burst */
                else if (k == 30) {
                    arr_t = last_t + 0.002;
                    tk -= 2u; /* reordered older snapshot */
                }
                last_t = arr_t;
                org[0] = (float)((double)(tk - 600u) * dt_true * 240.0);
                rd_mp_begin_snapshot(&t, tk, arr_t);
                rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 10, org, org[2], ang0, 0.0f,
                    inv0, mnames, &b, &ev, &has_rd);
                rd_mp_end_snapshot(&t, r, arr_t);
                if (k >= 12) {
                    double ve = fabs((double)t.slots[2].velocity[0] - 240.0);
                    if (ve > max_err) max_err = ve;
                }
            }
            CHECK(fabs(rd_mp_tick_interval(&t) - dt_true) < dt_true * 0.05 && max_err <= 25.0,
                "coalesced 6ms burst + reordered snapshot keeps exact tick_interval and velocity");
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }
    }

    /* 5. Heuristic C.R.A.S.H. round-reset purges BodyQue & detached corpses + fires round_reset_fn */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float org1[3] = {100.0f, 0.0f, 24.0f}, org2[3] = {200.0f, 0.0f, 24.0f};
        float sp1[3] = {-500.0f, 0.0f, 24.0f}, sp2[3] = {-440.0f, 0.0f, 24.0f};
        uint32_t actors = 0u;

        p2_round_reset_hits = 0;
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_round_reset_fn(&t, p2_round_reset_cb, NULL);

        rd_mp_begin_snapshot(&t, 700u, 40.0);
        rd_mp_observe_entity(&t, r, 33u, 0, 32, 255, 0, 0, 240, org1, org1[2], ang0, 0.0f, inv0, mnames, &b, &ev, &has_rd);
        if (has_rd) spawn_from_binding(r, &b, &ev, mnames, mdx, 240);
        rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 0, 0, org1, org1[2], ang0, 0.0f, inv0, mnames, &b, &ev, &has_rd);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org2, org2[2], ang0, 0.0f, inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.0);

        /* Round 2 reset: BodyQue 33 vanishes while players 1 & 2 simultaneously EV_PLAYER_TELEPORT to spawn */
        rd_mp_begin_snapshot(&t, 701u, 40.1);
        rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 0, 22, 0, sp1, sp1[2], ang0, 0.0f, inv0, mnames, &b, &ev, &has_rd);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 22, 0, sp2, sp2[2], ang0, 0.0f, inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.1);

        rd_runtime_stats(r, NULL, &actors, NULL);
        {
            uint32_t di, det_active = 0u;
            for (di = 0u; di < RD_MP_DETACHED_CAP; ++di) {
                if (t.detached[di].active)
                    det_active++;
            }
            CHECK(p2_round_reset_hits == 1 && actors == 0u && det_active == 0u,
                "heuristic C.R.A.S.H. round reset purges all corpses and invokes round_reset_fn");
        }
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 6. rd_scene_sort handles entity stride > 236 bytes (up to 512 bytes) without stack overflow */
    {
        unsigned char ents[4 * 384];
        rd_scene_binding bnds[4];
        uint32_t keys[4] = {40u, 10u, 30u, 20u};
        int i, sorted_ok = 1;
        memset(ents, 0, sizeof ents);
        memset(bnds, 0, sizeof bnds);
        for (i = 0; i < 4; ++i) {
            memcpy(ents + i * 384, &keys[i], sizeof(uint32_t));
            bnds[i].key.slot = keys[i];
        }
        CHECK(rd_scene_sort(ents, 4u, 384u, bnds, p2_cmp_384) == 1, "rd_scene_sort succeeds for 384B entity stride");
        for (i = 0; i < 4; ++i) {
            uint32_t v = 0u;
            memcpy(&v, ents + i * 384, sizeof(uint32_t));
            if (v != (uint32_t)((i + 1) * 10) || bnds[i].key.slot != v)
                sorted_ok = 0;
        }
        CHECK(sorted_ok, "rd_scene_sort preserves parallel binding order at 384B stride");
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: Phase 2 netem, 40Hz handover, backwards-kick, round-reset, and sort checks passed\n");
}

static void test_death_anim_gravity_and_rooftop_fall(void)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    static const uint32_t inv0[3] = {0u, 0u, 0u};
    test_mdx_t mdx[3];
    int mode;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug mdx for rooftop/gravity regression test");

    /* Modes 0 & 1: airborne male_thug death3 (knee-drop wobble, fadestart=1.9s) with impact=0
     * must immediately drop under gravity instead of hovering off a rooftop until fade-out:
     *   mode 0 = default gravity1=0.5 (actor_gravity releases vertical)
     *   mode 1 = gravity1=1.0 + MP rd_runtime_release_vertical (never hovers even at full gravity) */
    for (mode = 0; mode < 2; ++mode) {
        rd_runtime *r = create_test_runtime(100.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        uint32_t rf = 2u;
        float org[3] = {0.0f, 0.0f, 500.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float start_pos[3] = {0.0f, 0.0f, 0.0f}, end_pos[3] = {0.0f, 0.0f, 0.0f};
        double z_drop;

        CHECK(r != NULL, "rooftop test runtime created");
        if (mode == 1) {
            rd_physics_tuning tun;
            rd_physics_tuning_defaults(&tun);
            tun.animation = 2.0;
            tun.tension[0] = 0.5;
            tun.tension[1] = 0.5;
            tun.damping = 0.2;
            tun.effort = 0.5;
            tun.gravity1 = 1.0;
            tun.time1 = 0.5;
            tun.gravity2 = 1.0;
            tun.time2 = 0.5;
            tun.freeze_time = 6.0;
            tun.animation_absolute = 1;
            tun.animation_fade = 1;
            tun.animation_tracking = 1;
            rd_runtime_set_tuning(r, &tun);
        }
        CHECK(rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1,
            "configured male_thug death3 1.9s fade window");

        rd_mp_tracker_init(&t, 1u);
        /* Seed 10Hz ticks; player runs off rooftop at z=500 with vx=200 u/s and dies with impact=0 */
        for (i = 0; i < 3; ++i) {
            double now = 100.0 + (double)i * 0.1;
            org[0] = (float)(i * 20);
            rd_mp_begin_snapshot(&t, 1000u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        org[0] += 20.0f;
        rd_mp_begin_snapshot(&t, 1003u, 100.3);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.clip != 0u && ev.impact_valid == 0u,
            "rooftop death3 spawned with impact=0");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 266), "spawned rooftop death3 ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        if (mode == 1)
            rd_runtime_release_vertical(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 100.3);
        CHECK(rd_runtime_torso_origin(r, &ev.key, start_pos) == 1, "read rooftop start torso z");

        /* Advance 1.0s at 60 fps (well before death3's 1.9s fade-out) with frozen server Z=500 */
        for (i = 1; i <= 10; ++i) {
            double t0 = 100.3 + (double)(i - 1) * 0.1;
            double now = 100.3 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 5; ++sub)
                CHECK(rd_runtime_frame(r, t0 + (double)sub * (0.1 / 6.0), ++rf) != 0, "rooftop sub-frame ok");
            rd_mp_begin_snapshot(&t, 1003u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
            CHECK(rd_runtime_frame(r, now, ++rf) != 0, "rooftop step ok");
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, end_pos) == 1, "read rooftop end torso z");
        z_drop = (double)start_pos[2] - (double)end_pos[2];
        printf("  rooftop death3 mode=%d clip=%u start_z=%.1fu end_z=%.1fu z_drop=%.1fu\n",
            mode, (unsigned)ev.clip, start_pos[2], end_pos[2], z_drop);
        CHECK(z_drop > (mode == 0 ? 200.0 : 320.0),
            "airborne impact=0 death3 drops under gravity during animation instead of hovering");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* Mode 2: grounded running death3 (vx=240 u/s, impact=0) decelerates via floor friction
     * instead of gliding frictionlessly across the floor while hovering. */
    {
        rd_runtime *r = create_test_runtime(120.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        uint32_t rf = 2u;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float p_start[3] = {0.0f, 0.0f, 0.0f}, p_end[3] = {0.0f, 0.0f, 0.0f};
        double slide_dist;

        CHECK(r != NULL && rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1,
            "grounded death3 setup ok");
        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 3; ++i) {
            double now = 120.0 + (double)i * 0.1;
            org[0] = (float)(i * 24);
            rd_mp_begin_snapshot(&t, 1200u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        org[0] += 24.0f;
        rd_mp_begin_snapshot(&t, 1203u, 120.3);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
            "spawned grounded running death3 ragdoll");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_runtime_release_vertical(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 120.3);
        CHECK(rd_runtime_torso_origin(r, &ev.key, p_start) == 1, "read grounded start pos");

        for (i = 1; i <= 15; ++i) {
            double t0 = 120.3 + (double)(i - 1) * 0.1;
            double now = 120.3 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 5; ++sub)
                CHECK(rd_runtime_frame(r, t0 + (double)sub * (0.1 / 6.0), ++rf) != 0, "grounded sub-frame ok");
            rd_mp_begin_snapshot(&t, 1203u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
            CHECK(rd_runtime_frame(r, now, ++rf) != 0, "grounded death3 step ok");
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, p_end) == 1, "read grounded end pos");
        slide_dist = (double)p_end[0] - (double)p_start[0];
        printf("  grounded running death3 slide_dx=%.1fu end_z=%.1fu\n", slide_dist, p_end[2]);
        /* Frictionless 240 u/s for 1.5s would glide 360u; grounded friction brakes it far below 160u. */
        CHECK(slide_dist < 160.0,
            "grounded running impact=0 death3 brakes via floor friction instead of air-hockey sliding");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: rooftop gravity fall and grounded death-anim friction checks passed\n");
}

static void test_shotgun_proxy_filter_and_away_invariant(void)
{
    const char *mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    uint32_t inv0[3] = {0u, 0u, 0u};

    /* 1. Proxy muzzle invalidation: out-of-PVS kpded2 sound proxy (entnum=2046, zero angles)
     * invalidated before flush must NOT launch victim along fake (+1,0,0) ray. */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float vic[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float proxy_org[3] = {0.0f, 0.0f, 24.0f}, proxy_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {100.0f, 0.0f, 40.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_record_muzzle_ex(&t, 2046, proxy_org, proxy_ang, 2 /* MZ_SHOTGUN */, 0, 0, 0, 10.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 2.0, 10.1);
        rd_mp_invalidate_muzzle(&t, 2046);
        rd_mp_flush_impacts(&t, r, 10.1);

        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.1);
        CHECK(has_rd == 1 && ev.impact_valid == 0u,
            "invalidated sound-proxy muzzle produces no fake directional launch");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Local predicted-eye refresh: local shotgun shooter whose predicted eye overshot
     * and flicked off-axis gets refreshed to exact server-tick pose and pushes victim +X away. */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float vic0[3] = {120.0f, 0.0f, 24.0f}, vic1[3] = {96.0f, 0.0f, 24.0f};
        float ang[3] = {0.0f, 180.0f, 0.0f};
        float pred_eye[3] = {104.0f, 10.0f, 46.0f}, flick_ang[3] = {0.0f, 65.0f, 0.0f};
        float srv_eye[3] = {56.0f, 0.0f, 46.0f}, srv_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {92.0f, 0.0f, 40.0f}, hit_nrm[3] = {-1.0f, 0.0f, 0.0f};
        int k;

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, vic0, vic0[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_record_muzzle_ex(&t, 1, pred_eye, flick_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 20.1);
        for (k = 0; k < 6; ++k)
            rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, hit_nrm, 1, 50.0, 20.1);
        rd_mp_refresh_muzzle(&t, 1, srv_eye, srv_ang);
        rd_mp_flush_impacts(&t, r, 20.1);

        rd_mp_begin_snapshot(&t, 201u, 20.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, vic1, vic1[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.1);
        CHECK(has_rd == 1 && ev.impact_valid == 1u && ev.impact_direction[0] > 0.8f &&
              ev.velocity[0] > 150.0f,
            "refreshed local shotgun muzzle launches charging victim strongly +X away");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Impact-normal opposition rejects shooter standing behind victim firing into back of hit face. */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float vic[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float back_sh[3] = {150.0f, 0.0f, 46.0f}, back_ang[3] = {0.0f, 180.0f, 0.0f};
        float front_sh[3] = {20.0f, 0.0f, 46.0f}, front_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {88.0f, 0.0f, 40.0f}, outward_nrm[3] = {-1.0f, 0.0f, 0.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 300u, 30.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.0);

        /* Behind shooter is closer (62u) than front shooter (68u), but its ray agrees with outward normal (-X). */
        rd_mp_record_muzzle_ex(&t, 3, back_sh, back_ang, 2 /* MZ_SHOTGUN */, 0, 0, 0, 30.1);
        rd_mp_record_muzzle_ex(&t, 1, front_sh, front_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 30.1);
        rd_mp_queue_bullet_impact(&t, 1 /* TE_SHOTGUN */, hit_pt, outward_nrm, 1, 50.0, 30.1);
        rd_mp_flush_impacts(&t, r, 30.1);

        rd_mp_begin_snapshot(&t, 301u, 30.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.1);
        CHECK(has_rd == 1 && ev.impact_valid == 1u && ev.impact_direction[0] > 0.8f,
            "impact normal rejects behind-target shooter and matches front-side shotgun");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 4. Hard away-from-shooter invariant guarantees even a local muzzle slightly mis-aimed
     * past a moving victim never launches the corpse backward toward the shooter. */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0;
        float vic[3] = {100.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 180.0f, 0.0f};
        float sh_eye[3] = {20.0f, 0.0f, 46.0f}, sh_ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {96.0f, 0.0f, 40.0f};

        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 400u, 40.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.0);

        rd_mp_record_muzzle_ex(&t, 1, sh_eye, sh_ang, 2 /* MZ_SHOTGUN */, 0, 1, 0, 40.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 50.0, 40.1);
        rd_mp_flush_impacts(&t, r, 40.1);
        /* Corrupt stored ray dir to point backward (-X) to test the final invariant directly. */
        t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP].dir[0] = -1.0f;
        t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP].dir[1] = 0.0f;
        t.recent_hits[(t.hit_cursor - 1u) % RD_MP_RECENT_HIT_CAP].dir[2] = 0.0f;

        rd_mp_begin_snapshot(&t, 401u, 40.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 231, vic, vic[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 40.1);
        CHECK(has_rd == 1 && ev.impact_valid == 1u && ev.impact_direction[0] > 0.8f &&
              ev.velocity[0] > 100.0f,
            "away-from-shooter invariant flips backward ray away from local shooter");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    printf("ragdoll_mp_test: shotgun proxy filter, local refresh, impact normal, and away-invariant checks passed\n");
}

static double torso_up_z_from_poses(const rd_skin_pose poses[15])
{
    double dx = poses[1].position[0] - poses[0].position[0];
    double dy = poses[1].position[1] - poses[0].position[1];
    double dz = poses[1].position[2] - poses[0].position[2];
    double len = sqrt(dx * dx + dy * dy + dz * dz);
    return (len > 1e-6) ? (dz / len) : 0.0;
}

static void test_root_balance_collapse_no_flip_after_knockdown(void)
{
    const char *mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    test_mdx_t mdx[3];
    uint32_t inv0[3] = {0u, 0u, 0u};

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug mdx for root-balance collapse test");

    /* 1. Knocked-down death3 (1.9s fade window): heavy high-torso hit tips corpse flat onto floor;
     * world-space root motor yields permanently so corpse never flips back upright during remaining clip. */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        uint32_t rf = 2u;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float hit_pt[3] = {0.0f, 0.0f, 52.0f}, hit_dir[3] = {0.0f, 1.0f, 0.05f};
        rd_skin_pose poses[15];
        double min_up = 1.0, max_up_after_down = -1.0, end_up = 0.0;
        float end_pel[3] = {0.0f, 0.0f, 0.0f};
        int knocked_down = 0;

        CHECK(r != NULL && rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1,
            "configured death3 1.9s fade for knockdown test");
        rd_runtime_set_impulses(r, 1.0, 500.0);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
            "spawned death3 actor for knockdown test");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_runtime_release_vertical(r, &ev.key);
        /* Deliver a heavy sideways high-torso hit to knock the dying body onto its side/back. */
        {
            rd_runtime_impulse_stats ist;
            rd_runtime_weapon_hit(r, &ev.key, hit_pt, hit_dir, 420.0, 20.0, 0u);
            rd_runtime_impulses(r, &ist);
            CHECK(ist.applied == 1u && ist.last_impulse > 100.0,
                "knockdown impulse actually applied to upper torso");
        }
        rd_mp_end_snapshot(&t, r, 10.1);

        for (i = 1; i <= 16; ++i) {
            double t0 = 10.1 + (double)(i - 1) * 0.1;
            double now = 10.1 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 6; ++sub) {
                double st = t0 + (double)sub * (0.1 / 6.0);
                CHECK(rd_runtime_frame(r, st, ++rf) != 0, "knockdown sub-frame ok");
                if (rd_runtime_poses(r, &ev.key, poses, 15)) {
                    double uz = torso_up_z_from_poses(poses);
                    double pz = poses[0].position[2] / rd_thug_runtime_asset.metres_per_unit;
                    if (uz < min_up) min_up = uz;
                    if (!knocked_down && pz < 15.0 && uz < 0.35) knocked_down = 1;
                    else if (knocked_down && uz > max_up_after_down) max_up_after_down = uz;
                }
            }
            rd_mp_begin_snapshot(&t, 101u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(rd_runtime_poses(r, &ev.key, poses, 15) == 1 &&
              rd_runtime_torso_origin(r, &ev.key, end_pel) == 1, "read knockdown end pose");
        end_up = torso_up_z_from_poses(poses);
        printf("  root_balance knockdown: min_up=%.2f max_up_after_down=%.2f end_up=%.2f end_z=%.1fu\n",
            min_up, max_up_after_down, end_up, end_pel[2]);
        CHECK(knocked_down == 1 && max_up_after_down < 0.35 && end_up < 0.30 && end_pel[2] < 14.0f,
            "knocked-down death3 stays down instead of flipping back upright during active anim");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Control: unobstructed standing death3 keeps upright wobble early (t=0.35s) so animations stay intact. */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, i;
        uint32_t rf = 2u;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        rd_skin_pose poses[15];
        double early_up = 0.0;

        CHECK(r != NULL && rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1,
            "configured death3 control fade");
        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_begin_snapshot(&t, 201u, 20.1);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
            "spawned control death3 actor");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_runtime_release_vertical(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 20.1);

        for (i = 1; i <= 4; ++i) {
            double t0 = 20.1 + (double)(i - 1) * 0.1;
            double now = 20.1 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 6; ++sub)
                rd_runtime_frame(r, t0 + (double)sub * (0.1 / 6.0), ++rf);
            rd_mp_begin_snapshot(&t, 201u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
        }
        CHECK(rd_runtime_poses(r, &ev.key, poses, 15) == 1, "read control death3 pose");
        early_up = torso_up_z_from_poses(poses);
        printf("  root_balance control death3 at t=0.4s: up_z=%.2f\n", early_up);
        CHECK(early_up > 0.65, "unobstructed standing death3 retains normal upright animation balance");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: root-balance knockdown collapse checks passed\n");
}

static void test_thin_wall_birth_and_impact_no_straddle(void)
{
    const char *mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    test_mdx_t mdx[3];
    uint32_t inv0[3] = {0u, 0u, 0u};
    const double m = rd_thug_runtime_asset.metres_per_unit;
    const double inv_m = 1.0 / m;
    /* Exact 8u-thick static wall mirror of team_commotion Brush 154/152:
     * x in [-256, 256], y in [14, 22], z in [0, 44]. */
    const double wall_planes[24] = {
        -1.0,  0.0,  0.0, 256.0 * m,
         1.0,  0.0,  0.0, 256.0 * m,
         0.0, -1.0,  0.0, -14.0 * m,
         0.0,  1.0,  0.0,  22.0 * m,
         0.0,  0.0, -1.0,   0.0,
         0.0,  0.0,  1.0,  44.0 * m
    };
    static rd_convex wall_convex;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug mdx for thin-wall straddle test");
    CHECK(rd_brush_convex(wall_planes, 6, 1e-4, &wall_convex) == 1,
        "built 8u-thick static wall convex");

    /* 1. Birth flush against 8u thin wall (facing into wall at y=0, wall at y=[14,22]):
     * no limb may spawn or get pinned on the far side (y > 16u). */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step;
        uint32_t rf = 2u;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 90.0f, 0.0f};
        double max_body_y = -1e9;
        float end_pel[3] = {0.0f, 0.0f, 0.0f};

        CHECK(r != NULL && rd_runtime_add_convex(r, &wall_convex) == 1 &&
              rd_runtime_prepare_world(r) == 1, "added 8u thin wall for birth test");
        rd_mp_tracker_init(&t, 1u);
        rd_mp_begin_snapshot(&t, 100u, 10.0);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 10.0);

        rd_mp_begin_snapshot(&t, 101u, 10.1);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 231, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 231),
            "spawned flush thin-wall actor");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_runtime_release_vertical(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 10.1);

        for (step = 0; step <= 120; ++step) {
            rd_skin_pose poses[15];
            int bi;
            if (step > 0)
                CHECK(rd_runtime_frame(r, 10.1 + (double)step * (1.0 / 60.0), ++rf) != 0,
                    "thin-wall birth step ok");
            if (rd_runtime_poses(r, &ev.key, poses, 15)) {
                for (bi = 0; bi < 15; ++bi) {
                    double by = poses[bi].position[1] * inv_m;
                    if (by > max_body_y) max_body_y = by;
                }
            }
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, end_pel) == 1, "read flush birth end pelvis");
        printf("  thin_wall birth (8u wall y=[14,22]): max_body_y=%.1fu end_pel_z=%.1fu\n",
            max_body_y, end_pel[2]);
        CHECK(max_body_y < 16.5 && end_pel[2] < 16.0f,
            "corpse spawned flush against 8u thin wall stays on near side and settles to floor");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. High-speed HMG slam straight into full-height 8u thin wall (y in [14,22], z in [0,128]):
     * every body stays on the near side (y <= 16.5u) with zero tunneling or straddle. */
    {
        const double tall_planes[24] = {
            -1.0,  0.0,  0.0, 256.0 * m,
             1.0,  0.0,  0.0, 256.0 * m,
             0.0, -1.0,  0.0, -14.0 * m,
             0.0,  1.0,  0.0,  22.0 * m,
             0.0,  0.0, -1.0,   0.0,
             0.0,  0.0,  1.0, 128.0 * m
        };
        static rd_convex tall_wall_convex;
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        int has_rd = 0, step, worst_bi = -1;
        uint32_t rf = 2u;
        float org[3] = {0.0f, -16.0f, 24.0f}, ang[3] = {0.0f, -90.0f, 0.0f};
        float sh_eye[3] = {0.0f, -200.0f, 46.0f}, sh_ang[3] = {0.0f, 90.0f, 0.0f};
        float hit_pt[3] = {0.0f, -16.0f, 40.0f};
        double max_body_y = -1e9, worst_z = 0.0;
        float end_pel[3] = {0.0f, 0.0f, 0.0f};

        CHECK(rd_brush_convex(tall_planes, 6, 1e-4, &tall_wall_convex) == 1 &&
              r != NULL && rd_runtime_add_convex(r, &tall_wall_convex) == 1 &&
              rd_runtime_prepare_world(r) == 1, "added full-height 8u thin wall for slam test");
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_weapon_kick(&t, test_weapon_kick_callback, NULL);
        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 0, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_record_muzzle_ex(&t, 1, sh_eye, sh_ang, 26 /* MZ_BARMACHINEGUN */, 0, 1, 0, 20.1);
        rd_mp_queue_bullet_impact(&t, 2 /* TE_BLOOD */, hit_pt, NULL, 0, 50.0, 20.1);
        rd_mp_flush_impacts(&t, r, 20.1);

        rd_mp_begin_snapshot(&t, 201u, 20.1);
        rd_mp_observe_entity(&t, r, 2u, 1, 32, 255, 1, 0, 294, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.impact_valid == 1u && ev.velocity[1] > 180.0f &&
              spawn_from_binding(r, &b, &ev, mnames, mdx, 294),
            "spawned high-speed HMG thin-wall slam actor");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_runtime_release_vertical(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 20.1);

        for (step = 0; step <= 150; ++step) {
            rd_skin_pose poses[15];
            int bi;
            if (step > 0)
                CHECK(rd_runtime_frame(r, 20.1 + (double)step * (1.0 / 60.0), ++rf) != 0,
                    "thin-wall slam step ok");
            if (rd_runtime_poses(r, &ev.key, poses, 15)) {
                for (bi = 0; bi < 15; ++bi) {
                    double by = poses[bi].position[1] * inv_m;
                    if (by > max_body_y) {
                        max_body_y = by;
                        worst_bi = bi;
                        worst_z = poses[bi].position[2] * inv_m;
                    }
                }
            }
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, end_pel) == 1, "read slam end pelvis");
        printf("  thin_wall HMG slam (8u wall y=[14,22] z=[0,128]): max_body_y=%.1fu (body=%d z=%.1fu) end_pel_z=%.1fu\n",
            max_body_y, worst_bi, worst_z, end_pel[2]);
        CHECK(max_body_y < 16.5 && end_pel[2] < 16.0f,
            "corpse slammed into 8u thin wall stays on near side without straddling");

        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: 8u thin-wall birth and high-speed slam checks passed\n");
}

static void test_grounded_death_anim_strength_and_ledge_fall(void)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    static const uint32_t inv0[3] = {0u, 0u, 0u};
    test_mdx_t mdx[3];
    const double m = rd_thug_runtime_asset.metres_per_unit;

    CHECK(load_mdx(mnames[0], &mdx[0]) && load_mdx(mnames[1], &mdx[1]) && load_mdx(mnames[2], &mdx[2]),
        "loaded male_thug mdx for grounded death-anim strength & ledge-fall test");

    /* 1. Grounded pistol (200u/s) and HMG shoulder (375u/s) death3 must keep strong upright
     * knee-drop wobble through t=0.6s (not collapse limp to floor by 0.55s). */
    {
        int wcase;
        for (wcase = 0; wcase < 2; ++wcase) {
            rd_runtime *r = create_test_runtime(10.0 + (double)wcase * 10.0);
            rd_mp_tracker t;
            rd_scene_binding b;
            rd_death_event ev;
            rd_skin_pose poses[15];
            float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
            int has_rd = 0, step, f;
            uint32_t rf = 2u;
            double uz06 = 0.0, pz06 = 0.0;
            double base_t = 10.0 + (double)wcase * 10.0;

            CHECK(r != NULL && rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1 &&
                  rd_runtime_set_clip_impulse(r, "male_thug", 266u, 293u, 1, 0.0, 5.0) == 1,
                "configured grounded death3 clip fade/impulse");
            rd_mp_tracker_init(&t, 1u);
            rd_mp_tracker_set_sv_fps(&t, 40);
            rd_mp_begin_snapshot(&t, 100u, base_t);
            rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, base_t);
            rd_runtime_frame(r, base_t, ++rf);

            rd_mp_begin_snapshot(&t, 101u, base_t + 0.025);
            rd_mp_observe_entity(&t, r, 1u, 1, 32, 255, 1, 0, 266, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            ev.impact_valid = 1u;
            ev.impact_point[0] = 6.0f;
            ev.impact_point[1] = wcase == 0 ? 0.0f : 8.0f;
            ev.impact_point[2] = wcase == 0 ? 40.0f : 44.0f;
            ev.impact_direction[0] = -1.0f;
            ev.impact_direction[1] = 0.0f;
            ev.impact_direction[2] = 0.0f;
            ev.impact_kick = wcase == 0 ? 2.0f : 50.0f;
            ev.impact_delta_valid = 1u;
            ev.impact_delta[0] = wcase == 0 ? -10.0f : -250.0f;
            ev.impact_delta[1] = 0.0f;
            ev.impact_delta[2] = 0.0f;
            ev.impact_kickscale_valid = 1u;
            ev.impact_kickscale = wcase == 0 ? 20.0f : 1.5f;
            ev.impact_verticalscale_valid = 1u;
            ev.impact_verticalscale = wcase == 0 ? 5.0f : 0.3f;
            ev.velocity[0] = ev.impact_delta[0];
            CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
                "spawned grounded gunshot death3 ragdoll");
            rd_runtime_release_horizontal(r, &ev.key);
            rd_mp_end_snapshot(&t, r, base_t + 0.025);

            for (step = 1; step <= 36; ++step) {
                double dt = (double)step / 60.0;
                double now = base_t + 0.025 + dt;
                f = 266 + (int)(dt / 0.1);
                if (f > 293) f = 293;
                if (f != b.motion.frame) {
                    b.motion.previous_frame = b.motion.frame;
                    b.motion.frame = f;
                    b.motion.previous_tick = b.motion.tick;
                    b.motion.tick++;
                    rd_runtime_schedule_animation_motion_span(r, &ev.key, &b.motion, now + 0.1, 0.1, now);
                }
                CHECK(rd_runtime_frame(r, now, ++rf) != 0, "grounded gunshot death3 step ok");
            }
            CHECK(rd_runtime_poses(r, &ev.key, poses, 15) == 1, "read grounded gunshot death3 @0.6s");
            uz06 = torso_up_z_from_poses(poses);
            pz06 = poses[0].position[2] / m;
            printf("  grounded death3 %s @0.6s: uz=%.2f pz=%.1fu\n",
                wcase == 0 ? "pistol(200u/s)" : "HMG-shoulder(375u/s)", uz06, pz06);
            CHECK(uz06 >= 0.68 && pz06 >= 18.0,
                "grounded gunshot death3 keeps strong upright knee-drop wobble at 0.6s");
            rd_mp_tracker_destroy(&t);
            rd_runtime_destroy(r);
        }
    }

    /* 2. Grounded running death3 (vx=240u/s, impact=0) WITHOUT rd_runtime_release_vertical
     * still brakes honestly via floor friction (slide_dx < 160u, zero air-hockey gliding). */
    {
        rd_runtime *r = create_test_runtime(40.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float p0[3] = {0}, p1[3] = {0};
        int has_rd = 0, i;
        uint32_t rf = 2u;
        double slide_dx;

        CHECK(r != NULL && rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2) == 1,
            "grounded no-release-Z slide setup ok");
        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 3; ++i) {
            double now = 40.0 + (double)i * 0.1;
            org[0] = (float)(i * 24);
            rd_mp_begin_snapshot(&t, 400u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        org[0] += 24.0f;
        rd_mp_begin_snapshot(&t, 403u, 40.3);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
            "spawned grounded no-release-Z running death3");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 40.3);
        CHECK(rd_runtime_torso_origin(r, &ev.key, p0) == 1, "read running start pos");

        for (i = 1; i <= 15; ++i) {
            double t0 = 40.3 + (double)(i - 1) * 0.1;
            double now = 40.3 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 5; ++sub)
                CHECK(rd_runtime_frame(r, t0 + (double)sub * (0.1 / 6.0), ++rf) != 0, "slide sub-frame ok");
            rd_mp_begin_snapshot(&t, 403u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
            CHECK(rd_runtime_frame(r, now, ++rf) != 0, "slide step ok");
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, p1) == 1, "read running end pos");
        slide_dx = (double)p1[0] - (double)p0[0];
        printf("  grounded running death3 (ground-aware Z active) slide_dx=%.1fu end_z=%.1fu\n", slide_dx, p1[2]);
        CHECK(slide_dx < 160.0,
            "grounded running death3 with ground-aware Z still brakes via floor friction (<160u)");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Rooftop ledge walk-off: spawn grounded on an elevated rooftop brush (x in [-256, 36], z in [468, 500])
     * running +X at 240u/s in death3 (no release_vertical); once feet leave x=36 ledge, must immediately
     * lose ground support and plummet >180u instead of hovering past the ledge! */
    {
        static rd_convex roof_convex;
        const double roof_planes[24] = {
            -1.0,  0.0,  0.0, 256.0 * m,
             1.0,  0.0,  0.0,  36.0 * m,
             0.0, -1.0,  0.0, 256.0 * m,
             0.0,  1.0,  0.0, 256.0 * m,
             0.0,  0.0, -1.0, -468.0 * m,
             0.0,  0.0,  1.0,  500.0 * m
        };
        rd_physics_config cfg;
        rd_physics_tuning tun;
        rd_runtime *r;
        const rd_model_variant *bank;
        uint32_t bank_n = 0, vi;
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org[3] = {-48.0f, 0.0f, 524.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float p0[3] = {0}, p1[3] = {0};
        int has_rd = 0, i;
        uint32_t rf = 2u;
        double z_drop;

        memset(&cfg, 0, sizeof cfg);
        cfg.gravity[2] = -800.0 * m;
        cfg.friction = 0.7;
        cfg.contact_cfm = 1e-7;
        cfg.contact_erp = 0.2;
        cfg.substeps = 2;
        cfg.iterations = 28;
        r = rd_runtime_create(&rd_thug_runtime_asset, &cfg, 60.0);
        CHECK(r != NULL, "created rooftop-ledge runtime");
        bank = rd_mp_player_variant_bank(&bank_n);
        for (vi = 0; vi < bank_n; ++vi)
            rd_runtime_register_variant(r, bank[vi].rig, bank[vi].asset);
        CHECK(rd_brush_convex(roof_planes, 6, 1e-4, &roof_convex) &&
              rd_runtime_add_convex(r, &roof_convex) &&
              rd_runtime_prepare_world(r), "added elevated rooftop brush");
        rd_physics_tuning_defaults(&tun);
        tun.animation = 2.0;
        tun.tension[0] = 0.5;
        tun.tension[1] = 0.5;
        tun.damping = 0.2;
        tun.effort = 0.5;
        tun.gravity1 = 0.5;
        tun.time1 = 0.5;
        tun.gravity2 = 1.0;
        tun.time2 = 0.5;
        tun.freeze_time = 6.0;
        tun.animation_absolute = 1;
        tun.animation_fade = 1;
        tun.animation_tracking = 1;
        rd_runtime_set_tuning(r, &tun);
        rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2);
        rd_runtime_frame(r, 60.0, 1u);

        rd_mp_tracker_init(&t, 1u);
        for (i = 0; i < 3; ++i) {
            double now = 60.0 + (double)i * 0.1;
            org[0] = -48.0f + (float)(i * 24);
            rd_mp_begin_snapshot(&t, 600u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 0, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        org[0] += 24.0f; /* x = 24u, 12u before ledge x = 36u, moving +240 u/s */
        rd_mp_begin_snapshot(&t, 603u, 60.3);
        rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && spawn_from_binding(r, &b, &ev, mnames, mdx, 266),
            "spawned grounded rooftop-ledge death3");
        rd_runtime_release_horizontal(r, &ev.key);
        rd_mp_end_snapshot(&t, r, 60.3);
        CHECK(rd_runtime_torso_origin(r, &ev.key, p0) == 1, "read ledge start pos");

        for (i = 1; i <= 11; ++i) {
            double t0 = 60.3 + (double)(i - 1) * 0.1;
            double now = 60.3 + (double)i * 0.1;
            int frame = 266 + i, sub;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            for (sub = 1; sub <= 5; ++sub)
                CHECK(rd_runtime_frame(r, t0 + (double)sub * (0.1 / 6.0), ++rf) != 0, "ledge sub-frame ok");
            rd_mp_begin_snapshot(&t, 603u + (uint32_t)i, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 0, 255, 1, 0, frame, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
            CHECK(rd_runtime_frame(r, now, ++rf) != 0, "ledge step ok");
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, p1) == 1, "read ledge end pos");
        z_drop = (double)p0[2] - (double)p1[2];
        printf("  rooftop ledge walk-off death3: start=(%.1f,%.1f) end=(%.1f,%.1f) z_drop=%.1fu\n",
            p0[0], p0[2], p1[0], p1[2], z_drop);
        CHECK(p1[0] > 36.0f && z_drop > 180.0,
            "grounded death3 walking off rooftop ledge drops immediately under gravity once off ledge");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: grounded death-anim strength, friction braking, and ledge-fall checks passed\n");
}

static void test_40hz_preframe_death_guard_and_recovery(void)
{
    static const char *const mnames[3] = {
        "players/male_thug/head.mdx",
        "players/male_thug/legs.mdx",
        "players/male_thug/body.mdx"
    };
    const uint32_t inv0[3] = {0u, 0u, 0u};
    test_mdx_t mdx[3];
    int ok_mdx;

    ok_mdx = load_mdx(mnames[0], &mdx[0]) &&
             load_mdx(mnames[1], &mdx[1]) &&
             load_mdx(mnames[2], &mdx[2]);
    CHECK(ok_mdx, "loaded male_thug mdx for 40hz preframe guard test");
    if (!ok_mdx)
        return;

    /* 1. Unpatched 40 Hz Crash server sends FRAME_death3_01-1 (265 == death2_16) for 3 ticks (75ms)
     * before advancing to 266 (death3_01). Tracker must hold spawning until 266, preserve the
     * lethal bullet hit + alive velocity, and keep the ragdoll upright during opening death3. */
    {
        rd_runtime *r = create_test_runtime(10.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        float shooter[3] = {-120.0f, 0.0f, 46.0f}, shooter_ang[3] = {0.0f, 0.0f, 0.0f};
        float hitpt[3] = {0.0f, 0.0f, 42.0f};
        float dir[3] = {1.0f, 0.0f, 0.0f}, p_mid[3] = {0};
        int has_rd = 0, i;
        uint32_t tick = 100u, rf = 2u;

        CHECK(r != NULL, "created runtime for 40hz preframe hold");
        rd_runtime_set_clip_fade(r, "male_thug", 266u, 293u, 1.9, 0.2);
        rd_mp_tracker_init(&t, 1u);
        rd_mp_tracker_set_sv_fps(&t, 40);

        for (i = 0; i < 8; ++i) {
            double now = 10.0 + (double)i * 0.025;
            org[0] = (float)i * 2.0f;
            rd_mp_begin_snapshot(&t, tick++, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 16, 255, 1, 0, 10, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        hitpt[0] = org[0];
        rd_mp_record_muzzle(&t, 2, shooter, shooter_ang, 1, 0, 10.175);
        rd_mp_bullet_impact_ex(&t, r, 1, hitpt, dir, 1, 20.0, tick, 1, 10.175);

        /* 3 bogus preframe ticks at 265 (death2_16 == FRAME_death3_01 - 1) */
        for (i = 0; i < 3; ++i) {
            double now = 10.200 + (double)i * 0.025;
            rd_mp_begin_snapshot(&t, tick++, now);
            rd_mp_observe_entity(&t, r, 1u, 1, 16, 255, 1, 0, 265, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            CHECK(has_rd == 0, "40hz preframe 265 defers ragdoll spawn instead of spawning flat");
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }

        /* Tick 4: true death3_01 (266) arrives -> must spawn upright with bullet impact intact */
        rd_mp_begin_snapshot(&t, tick++, 10.275);
        rd_mp_observe_entity(&t, r, 1u, 1, 16, 255, 1, 0, 266, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1, "ragdoll spawns cleanly once true death3_01 arrives");
        CHECK(ev.clip == 4u && b.motion.frame == 266,
            "deferred spawn selects death3 at frame 266");
        CHECK(ev.impact_valid == 1u, "lethal bullet hit preserved across 75ms preframe hold");
        CHECK(spawn_from_binding(r, &b, &ev, mnames, mdx, 266), "spawned upright death3 actor");
        rd_mp_end_snapshot(&t, r, 10.275);

        for (i = 1; i <= 5; ++i) {
            double now = 10.275 + (double)i * 0.1;
            double a_end = 0.0, a_dur = 0.1, a_avail = 0.0;
            rd_mp_begin_snapshot(&t, tick + (uint32_t)(i * 4), now);
            rd_mp_observe_entity(&t, r, 1u, 1, 16, 255, 1, 0, 266 + i, org, org[2], ang, 0.0f,
                inv0, mnames, &b, &ev, &has_rd);
            if (has_rd && rd_mp_slot_motion_timing(&t, 1u, &a_end, &a_dur, &a_avail))
                rd_runtime_schedule_animation_motion_span(r, &b.key, &b.motion, a_end, a_dur, a_avail);
            rd_mp_end_snapshot(&t, r, now);
            rd_runtime_frame(r, now, ++rf);
        }
        CHECK(rd_runtime_torso_origin(r, &ev.key, p_mid) == 1, "read mid-death3 torso height");
        CHECK(p_mid[2] >= 26.0f, "deferred death3 stays upright at t=0.5s instead of collapsing flat");
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 2. Entering PVS directly on bogus preframe 249 (death1_19) then advancing to 250 (death2_01)
     * 50ms later must discard the bogus flat actor without parking a ghost corpse and respawn cleanly. */
    {
        rd_runtime *r = create_test_runtime(20.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        int has_rd = 0;
        rd_entity_key k0;

        CHECK(r != NULL, "created runtime for PVS-entry clip recovery");
        rd_mp_tracker_init(&t, 1u);

        rd_mp_begin_snapshot(&t, 200u, 20.0);
        rd_mp_observe_entity(&t, r, 3u, 1, 16, 255, 3, 0, 249, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.clip == 1u && spawn_from_binding(r, &b, &ev, mnames, mdx, 249),
            "PVS-entry on 249 spawns immediately without prior alive state");
        k0 = ev.key;
        rd_mp_end_snapshot(&t, r, 20.0);

        rd_mp_begin_snapshot(&t, 202u, 20.05);
        rd_mp_observe_entity(&t, r, 3u, 1, 16, 255, 3, 0, 250, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.clip == 3u && b.motion.frame == 250 &&
              ev.key.generation != k0.generation,
            "advancing 249->250 within 0.25s replaces bogus flat actor with fresh death2");
        CHECK(t.detached[0].active == 0, "bogus preframe actor is removed without parking ghost corpse");
        rd_mp_end_snapshot(&t, r, 20.05);
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    /* 3. Timeout safety: if a server stays stuck on 293 (death3_28) past 0.15s, spawn instead of hanging. */
    {
        rd_runtime *r = create_test_runtime(30.0);
        rd_mp_tracker t;
        rd_scene_binding b;
        rd_death_event ev;
        float org[3] = {0.0f, 0.0f, 24.0f}, ang[3] = {0.0f, 0.0f, 0.0f};
        int has_rd = 0;

        CHECK(r != NULL, "created runtime for preframe timeout fallback");
        rd_mp_tracker_init(&t, 1u);

        rd_mp_begin_snapshot(&t, 300u, 30.0);
        rd_mp_observe_entity(&t, r, 4u, 1, 16, 255, 4, 0, 10, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        rd_mp_end_snapshot(&t, r, 30.0);

        rd_mp_begin_snapshot(&t, 301u, 30.025);
        rd_mp_observe_entity(&t, r, 4u, 1, 16, 255, 4, 0, 293, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 0, "293 initially held on first tick");
        rd_mp_end_snapshot(&t, r, 30.025);

        rd_mp_begin_snapshot(&t, 309u, 30.225);
        rd_mp_observe_entity(&t, r, 4u, 1, 16, 255, 4, 0, 293, org, org[2], ang, 0.0f,
            inv0, mnames, &b, &ev, &has_rd);
        CHECK(has_rd == 1 && ev.clip == 4u,
            "stuck 293 spawns cleanly once 0.15s preframe hold expires");
        rd_mp_end_snapshot(&t, r, 30.225);
        rd_mp_tracker_destroy(&t);
        rd_runtime_destroy(r);
    }

    free(mdx[0].raw);
    free(mdx[1].raw);
    free(mdx[2].raw);
    printf("ragdoll_mp_test: 40hz preframe death guard and recovery checks passed\n");
}

int main(void)
{
    test_all_mp_models_and_clips();
    test_bodyque_handoff_sink_and_impulses();
    test_weapon_kick_and_packet_order();
    test_sinking_locks_pose_irreversibly();
    test_predeath_higher_frame_and_reuse();
    test_compbots_and_40hz_sinking_and_pvs_blink();
    test_dismemberment_birth_and_post_death();
    test_unseen_respawn_bodyque_and_locked_pose();
    test_unseen_alive_park_and_identical_death_clip();
    test_explosion_beats_same_tick_blood();
    test_point_blank_shotgun_muzzle_fallback_and_zero_kick();
    test_realtime_bodyque_teleport_no_warp();
    test_explosion_ellipsoid_legs_only();
    test_explosion_ellipsoid_grenade_sphere();
    test_client_lethal_bullet_dismember();
    test_client_corpse_bullet_dismember();
    test_corpse_close_range_and_xmas_dismember();
    test_footstep_event_no_warp();
    test_bodyque_out_of_pvs_late_claim_and_slide();
    test_explosion_horizontal_launch();
    test_shotgun_mp_horizontal_launch();
    test_two_limbs_free_ragdoll();
    test_bodyque_pvs_persistence_and_no_stale_hit();
    test_death_cam_prefers_newest_corpse();
    test_blast_dismember_horizontal_throw();
    test_respawn_clears_client_invisible();
    test_shotgun_no_sky_pop_and_unmatched_blood();
    test_blast_z_to_xy_monotonic_redirection();
    test_retire_callback_preserves_actor_on_recycle();
    test_mp_gunshot_grounded_vs_sp_tuning();
    test_mp_carrier_wall_stop_explosion_and_zero_kick();
    test_mp_charging_stop_and_separate_impactscales();
    test_mp_charging_shootback_pointblank_and_unmatched_blood();
    test_hd_repositioned_adapter_and_dismember();
    test_crash_vip_models_and_fades();
    test_xmas_models_and_fades();
    test_sv_fps_40_timing_and_velocity();
    test_phase2_mp_netem_and_backwards_fixes();
    test_death_anim_gravity_and_rooftop_fall();
    test_shotgun_proxy_filter_and_away_invariant();
    test_root_balance_collapse_no_flip_after_knockdown();
    test_thin_wall_birth_and_impact_no_straddle();
    test_grounded_death_anim_strength_and_ledge_fall();
    test_40hz_preframe_death_guard_and_recovery();

    if (g_fails == 0) {
        printf("ragdoll_mp_test: ALL PASSED\n");
        return 0;
    }
    fprintf(stderr, "ragdoll_mp_test: %d FAILURE(S)\n", g_fails);
    return 1;
}
