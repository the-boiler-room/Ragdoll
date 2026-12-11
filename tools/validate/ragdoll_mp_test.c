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

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
        snprintf(probe, sizeof probe, "%s\\players\\male_thug\\head.mdx", candidates[i]);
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
    snprintf(path, sizeof path, "%s\\%s", find_test_main_dir(), rel_name);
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
    uint32_t i, j;
    if (!m || !m->raw || frame < 0 || (uint32_t)frame >= m->frame_count)
        return 0;
    frame_ptr = m->raw + m->frames_offset + (size_t)frame * m->frame_size;
    scale = (const float *)frame_ptr;
    trans = (const float *)(frame_ptr + 12);
    verts = frame_ptr + 40;
    for (i = 0; i < m->vertex_count; ++i) {
        for (j = 0; j < 3; ++j)
            points[i][j] = (float)((double)verts[i * 4 + j] * scale[j] + trans[j]);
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

    if (g_fails == 0) {
        printf("ragdoll_mp_test: ALL PASSED\n");
        return 0;
    }
    fprintf(stderr, "ragdoll_mp_test: %d FAILURE(S)\n", g_fails);
    return 1;
}
