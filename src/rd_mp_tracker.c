#include "rd_mp_tracker.h"
#include "rd_corpse.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static float vec3_dist(const float a[3], const float b[3])
{
    float dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
    return sqrtf(dx * dx + dy * dy + dz * dz);
}

static void angle_forward(const float angles[3], float forward[3])
{
    const float deg2rad = 3.14159265358979323846f / 180.0f;
    float pitch = angles[0] * deg2rad;
    float yaw = angles[1] * deg2rad;
    float sp = sinf(pitch), cp = cosf(pitch);
    float sy = sinf(yaw), cy = cosf(yaw);
    forward[0] = cp * cy;
    forward[1] = cp * sy;
    forward[2] = -sp;
}

static float clamp_gunshot_pre_vz(float vz_pre)
{
    /* Suppress stair step-ups, small bob, and unscaled vanilla-server prior-shot vertical kick.
     * For genuine jumps (>120 u/s), keep a damped/capped arc so bodies never rocket to the ceiling
     * when stacked with lethal_impulse at gravity1 = 0.5. Always preserve downward falling velocity. */
    if (vz_pre <= 0.0f)
        return vz_pre;
    if (vz_pre <= 120.0f)
        return 0.0f;
    {
        float damped = (vz_pre - 120.0f) * 0.35f;
        return (damped > 55.0f) ? 55.0f : damped;
    }
}

static void clamp_gunshot_pre_xy(const float v_pre[3], float out_xy[2])
{
    /* Cap inherited pre-death horizontal speed to normal running speed (240 u/s) so unscaled
     * vanilla-server knockback from a prior non-lethal shotgun blast doesn't compound with
     * our lethal ragdoll kick. */
    float vx = v_pre[0], vy = v_pre[1];
    float h = sqrtf(vx * vx + vy * vy);
    if (h > 240.0f) {
        float s = 240.0f / h;
        vx *= s;
        vy *= s;
    }
    out_xy[0] = vx;
    out_xy[1] = vy;
}

#define RD_MP_BULLET_HORIZ_MULT 2.0

static void damp_incoming_gunshot_xy(const float v_pre[3], const float shot_dir[3], float out_xy[2])
{
    float hlen;
    clamp_gunshot_pre_xy(v_pre, out_xy);
    if (!shot_dir)
        return;
    hlen = sqrtf(shot_dir[0] * shot_dir[0] + shot_dir[1] * shot_dir[1]);
    if (hlen > 1e-4f) {
        float hx = shot_dir[0] / hlen;
        float hy = shot_dir[1] / hlen;
        float v_along = out_xy[0] * hx + out_xy[1] * hy;
        float px = out_xy[0] - v_along * hx;
        float py = out_xy[1] - v_along * hy;
        if (v_along < 0.0f) {
            v_along *= 0.15f;
            if (v_along < -35.0f)
                v_along = -35.0f;
        } else if (v_along > 160.0f) {
            v_along = 160.0f;
        }
        out_xy[0] = px + v_along * hx;
        out_xy[1] = py + v_along * hy;
    }
}

void rd_mp_compute_blast_dir(const float origin[3], const float angles[3],
    const float blast_point[3], float out_dir[3])
{
    const float deg2rad = 3.14159265358979323846f / 180.0f;
    float dx = origin[0] - blast_point[0];
    float dy = origin[1] - blast_point[1];
    float dz = (origin[2] + 4.0f) - blast_point[2];
    float hdist = sqrtf(dx * dx + dy * dy);
    float len;

    if (hdist > 1.0f) {
        out_dir[0] = dx;
        out_dir[1] = dy;
        out_dir[2] = dz;
    } else {
        /* Dead-center blast beneath or atop target keeps a small facing-away horizontal vector
         * so upward-to-lateral blast redirection has a well-defined XY direction. */
        float hx = 1.0f, hy = 0.0f;
        if (angles) {
            float yaw_rad = angles[1] * deg2rad;
            hx = -cosf(yaw_rad);
            hy = -sinf(yaw_rad);
        }
        out_dir[0] = hx * 0.25f * (fabsf(dz) > 1.0f ? fabsf(dz) : 16.0f);
        out_dir[1] = hy * 0.25f * (fabsf(dz) > 1.0f ? fabsf(dz) : 16.0f);
        out_dir[2] = (fabsf(dz) > 1.0f) ? dz : 16.0f;
    }

    len = sqrtf(out_dir[0] * out_dir[0] + out_dir[1] * out_dir[1] + out_dir[2] * out_dir[2]);
    if (len > 1e-4f) {
        out_dir[0] /= len;
        out_dir[1] /= len;
        out_dir[2] /= len;
    } else {
        out_dir[0] = 0.0f;
        out_dir[1] = 0.0f;
        out_dir[2] = 1.0f;
    }
}

static void resolve_weapon_kick(const rd_mp_tracker *t, int weapon, int silenced, int te_type,
    double fallback_kick, rd_mp_weapon_kick *out)
{
    memset(out, 0, sizeof *out);
    out->base_kick = fallback_kick;
    out->kickscale = 1.0f;
    out->verticalscale = 1.0f;
    if (t && t->weapon_kick_fn)
        t->weapon_kick_fn(t->weapon_kick_ctx, weapon, silenced, te_type, fallback_kick, out);
    if (out->weapon_class == RD_MP_WCLASS_NONE && out->is_shotgun)
        out->weapon_class = RD_MP_WCLASS_SHOTGUN;
    if (out->weapon_class == RD_MP_WCLASS_NONE && out->is_melee)
        out->weapon_class = RD_MP_WCLASS_MELEE;
}

static int part_subobj_to_group(unsigned int part, unsigned int subobject)
{
    if (part == 0u)
        return 0; /* head */
    if (part == 2u) {
        if (subobject >= 1u && subobject <= 3u)
            return 1; /* left arm */
        if (subobject >= 4u && subobject <= 6u)
            return 2; /* right arm */
    }
    if (part == 1u) {
        if (subobject >= 1u && subobject <= 3u)
            return 3; /* left leg */
        if (subobject >= 4u && subobject <= 6u)
            return 4; /* right leg */
    }
    return -1;
}

static void group_to_part_mask(int group, uint32_t *out_part, uint32_t *out_mask)
{
    switch (group) {
    case 0: *out_part = 0u; *out_mask = (1u << 0) | (1u << 1); break;
    case 1: *out_part = 2u; *out_mask = (1u << 1) | (1u << 2) | (1u << 3); break;
    case 2: *out_part = 2u; *out_mask = (1u << 4) | (1u << 5) | (1u << 6); break;
    case 3: *out_part = 1u; *out_mask = (1u << 1) | (1u << 2) | (1u << 3); break;
    case 4: *out_part = 1u; *out_mask = (1u << 4) | (1u << 5) | (1u << 6); break;
    default: *out_part = 0u; *out_mask = 0u; break;
    }
}

static int capsule_to_group(const rd_corpse_capsule *c)
{
    if (!c)
        return -1;
    if (c->body == 2u)
        return 0; /* head */
    if (c->body >= 3u && c->body <= 5u)
        return 1; /* left arm */
    if (c->body >= 6u && c->body <= 8u)
        return 2; /* right arm */
    if (c->body >= 9u && c->body <= 11u)
        return 3; /* left leg */
    if (c->body >= 12u && c->body <= 14u)
        return 4; /* right leg */
    if (c->body == 1u)
        return -1; /* chest */
    return part_subobj_to_group(c->part, c->subobject);
}

static void geom_group_to_part_mask(const rd_corpse_geometry *geom, int group,
    uint32_t *out_part, uint32_t *out_mask)
{
    uint32_t part = 0u, mask = 0u, i;
    int found = 0;

    if (geom) {
        for (i = 0u; i < geom->count; ++i) {
            const rd_corpse_capsule *c = geom->capsules + i;
            if (capsule_to_group(c) != group)
                continue;
            if (!found) {
                part = c->part;
                found = 1;
            }
            if (c->subobject < 8u)
                mask |= (1u << c->subobject);
        }
    }
    if (group == 0) {
        /* Refuse head decapitation when non-head bodies share part 0 subobject 0
         * (e.g., Hypov8/G-Man VIP packs both hands inside head.mdx subobject 0). */
        if (geom) {
            for (i = 0u; i < geom->count; ++i) {
                const rd_corpse_capsule *c = geom->capsules + i;
                if (c->body != 2u && c->part == 0u && c->subobject == 0u) {
                    *out_part = 0u;
                    *out_mask = 0u;
                    return;
                }
            }
        }
        *out_part = 0u;
        *out_mask = mask | (1u << 0) | (1u << 1);
        return;
    }
    if (found) {
        /* Limb groups 1..4 must never hide subobject 0 (root torso/legs whole-mesh). */
        mask &= ~1u;
        if (mask != 0u) {
            *out_part = part;
            *out_mask = mask;
            return;
        }
        *out_part = 0u;
        *out_mask = 0u;
        return;
    }
    group_to_part_mask(group, out_part, out_mask);
}

static double blast_ellipsoid_point(const double point[3], double horizontal, double vertical, double closest[3])
{
    double scale[3], s2[3], p = 0.0, d = 0.0, x[3], a, b, t;
    unsigned int i, iteration;
    scale[0] = horizontal; scale[1] = horizontal; scale[2] = vertical;
    for (i = 0; i < 3; ++i) {
        if (scale[i] > 0.0) {
            double r = point[i] / scale[i];
            p += r * r;
            s2[i] = scale[i] * scale[i];
        } else {
            s2[i] = 0.0;
        }
    }
    if (p <= 1.0) {
        for (i = 0; i < 3; ++i)
            closest[i] = point[i];
        return 0.0;
    }
    a = -s2[0];
    for (i = 0; i < 3; ++i) {
        double v;
        if (scale[i] > 0.0) {
            v = fabs(point[i]) * scale[i] - s2[i];
            if (v > a) a = v;
        } else {
            v = -s2[i];
            if (v > a) a = v;
        }
    }
    b = 0.0;
    for (i = 0; i < 3; ++i)
        b += (point[i] * scale[i]) * (point[i] * scale[i]);
    b = sqrt(b);
    for (iteration = 0; iteration < 64; ++iteration) {
        double g = -1.0;
        t = 0.5 * (a + b);
        for (i = 0; i < 3; ++i) {
            double q = (t + s2[i] > 0.0 && scale[i] > 0.0) ? (scale[i] * point[i] / (t + s2[i])) : 0.0;
            g += q * q;
        }
        if (fabs(g) < 1e-10)
            break;
        if (g > 0.0) a = t;
        else b = t;
    }
    t = 0.5 * (a + b);
    for (i = 0; i < 3; ++i) {
        x[i] = (t + s2[i] > 0.0 && scale[i] > 0.0) ? (s2[i] * point[i] / (t + s2[i])) : 0.0;
        closest[i] = x[i];
        d += (point[i] - x[i]) * (point[i] - x[i]);
    }
    return d;
}

static double blast_axis_distance(const double first[3], const double span[3], double t,
    double horizontal, double vertical, double point[3], double closest[3])
{
    unsigned int i;
    for (i = 0; i < 3; ++i)
        point[i] = first[i] + t * span[i];
    return blast_ellipsoid_point(point, horizontal, vertical, closest);
}

static int blast_capsule_ellipsoid(const rd_corpse_capsule *capsule, const float source[3],
    float horizontal, float vertical, float closest[3], float *distance)
{
    double first[3], span[3], point[3], surface[3], radius = capsule->radius, d2 = 0.0;
    unsigned int i;
    if (horizontal == vertical) {
        rd_corpse_geometry one;
        memset(&one, 0, sizeof one);
        one.count = 1;
        one.capsules[0] = *capsule;
        *distance = rd_corpse_distance(&one, source, closest);
        return *distance <= horizontal;
    }
    for (i = 0; i < 3; ++i) {
        double a = (double)capsule->first[i] - source[i];
        double b = (double)capsule->last[i] - source[i];
        double bound = (i == 2) ? vertical : horizontal;
        if ((a < b ? a : b) - radius > bound || (a > b ? a : b) + radius < -bound)
            return 0;
        first[i] = a;
        span[i] = b - a;
    }
    {
        double low = 0.0, high = 1.0;
        double left = 0.3819660112501051, right = 0.6180339887498949;
        double scratch[3], q[3], dl, dr, t;
        unsigned int iteration;
        dl = blast_axis_distance(first, span, left, horizontal, vertical, scratch, q);
        dr = blast_axis_distance(first, span, right, horizontal, vertical, scratch, q);
        for (iteration = 0; iteration < 48; ++iteration) {
            if (high - low < 1e-8)
                break;
            if (dl < dr) {
                high = right;
                right = left;
                dr = dl;
                left = low + (high - low) * 0.3819660112501051;
                dl = blast_axis_distance(first, span, left, horizontal, vertical, scratch, q);
            } else {
                low = left;
                left = right;
                dl = dr;
                right = low + (high - low) * 0.6180339887498949;
                dr = blast_axis_distance(first, span, right, horizontal, vertical, scratch, q);
            }
        }
        t = 0.5 * (low + high);
        d2 = blast_axis_distance(first, span, t, horizontal, vertical, point, surface);
        for (iteration = 0; iteration < 2; ++iteration) {
            double end = blast_axis_distance(first, span, (double)iteration, horizontal, vertical, scratch, q);
            if (end < d2) {
                d2 = end;
                memcpy(point, scratch, sizeof point);
                memcpy(surface, q, sizeof surface);
            }
        }
    }
    if (d2 > radius * radius + 1e-7 * (1.0 + radius * radius))
        return 0;
    {
        double sum = 0.0, factor = (d2 > 1e-20) ? (radius / sqrt(d2)) : 0.0;
        for (i = 0; i < 3; ++i) {
            double p = point[i] + (surface[i] - point[i]) * factor;
            closest[i] = (float)(source[i] + p);
            sum += p * p;
        }
        *distance = (float)sqrt(sum);
    }
    return 1;
}

int rd_mp_compute_blast_dismember(
    const rd_corpse_geometry *geom,
    const float source[3],
    float horizontal,
    float vertical,
    rd_mp_los_fn los_fn,
    void *los_ctx,
    const uint32_t current_invisible[3],
    uint32_t out_invisible[3],
    int *out_removed_groups,
    float out_gib_points[5][3],
    float out_gib_dirs[5][3])
{
    float best[5], points[5][3], dirs[5][3];
    unsigned int selected[5], i, j;
    int group, removed = 0, removed_mask = 0;

    if (out_removed_groups)
        *out_removed_groups = 0;
    if (out_invisible) {
        for (i = 0; i < 3u; ++i)
            out_invisible[i] = current_invisible ? current_invisible[i] : 0u;
    }
    if (!geom || !source || !(horizontal >= 0.0f && vertical >= 0.0f) || (horizontal == 0.0f && vertical == 0.0f))
        return 0;
    for (group = 0; group < 5; ++group) {
        best[group] = 1e30f;
        selected[group] = RD_CORPSE_MAX_BODIES;
        memset(points[group], 0, sizeof points[group]);
        memset(dirs[group], 0, sizeof dirs[group]);
    }
    for (i = 0; i < geom->count; ++i) {
        const rd_corpse_capsule *c = geom->capsules + i;
        float closest[3], distance;
        uint32_t part = 0u, mask = 0u;
        group = capsule_to_group(c);
        if (group < 0)
            continue;
        geom_group_to_part_mask(geom, group, &part, &mask);
        if (mask == 0u)
            continue;
        if (current_invisible && (current_invisible[part] & mask) == mask)
            continue;
        if (blast_capsule_ellipsoid(c, source, horizontal, vertical, closest, &distance) && distance < best[group]) {
            float mid[3], len;
            if (los_fn && !los_fn(los_ctx, source, closest))
                continue;
            best[group] = distance;
            selected[group] = i;
            for (j = 0; j < 3u; ++j) {
                mid[j] = 0.5f * (c->first[j] + c->last[j]);
                dirs[group][j] = mid[j] - source[j];
            }
            len = sqrtf(dirs[group][0] * dirs[group][0] + dirs[group][1] * dirs[group][1] + dirs[group][2] * dirs[group][2]);
            if (len > 1e-4f) {
                dirs[group][0] /= len;
                dirs[group][1] /= len;
                dirs[group][2] /= len;
            } else {
                dirs[group][0] = 0.0f;
                dirs[group][1] = 0.0f;
                dirs[group][2] = 1.0f;
            }
            memcpy(points[group], mid, sizeof points[group]);
        }
    }
    for (group = 0; group < 5; ++group) {
        if (selected[group] < geom->count) {
            uint32_t part = 0u, mask = 0u;
            geom_group_to_part_mask(geom, group, &part, &mask);
            if (mask == 0u)
                continue;
            if (out_invisible)
                out_invisible[part] |= mask;
            removed_mask |= (1 << group);
            ++removed;
            if (out_gib_points)
                memcpy(out_gib_points[group], points[group], sizeof out_gib_points[group]);
            if (out_gib_dirs)
                memcpy(out_gib_dirs[group], dirs[group], sizeof out_gib_dirs[group]);
        }
    }
    if (out_removed_groups)
        *out_removed_groups = removed_mask;
    return removed;
}

static int find_death_clip_for_asset(const rd_runtime_asset *asset, int frame, const rd_runtime_clip **out_clip)
{
    uint32_t i;
    if (!asset || frame < 0)
        return 0;
    for (i = 0; i < asset->clip_count; ++i) {
        const rd_runtime_clip *c = asset->clips + i;
        if ((uint32_t)frame >= c->first_frame && (uint32_t)frame <= c->last_frame) {
            if (out_clip)
                *out_clip = c;
            return 1;
        }
    }
    return 0;
}

static int is_adjacent_death_preframe(const rd_runtime_asset *asset,
    const rd_runtime_clip *clip, int frame)
{
    uint32_t i;
    if (!asset || !clip || frame < 0)
        return 0;
    if (clip->last_frame <= clip->first_frame + 2u || (uint32_t)frame != clip->last_frame)
        return 0;
    for (i = 0; i < asset->clip_count; ++i) {
        if (asset->clips[i].first_frame == (uint32_t)frame + 1u)
            return 1;
    }
    return 0;
}

static const rd_runtime_asset *find_asset_any_rig(const rd_runtime *r, const char *const names[3], uint32_t *out_rig)
{
    static const uint32_t rigs[7] = {
        RD_RIG_THUG, RD_RIG_RUNT, RD_RIG_FEMALE,
        RD_RIG_VIP_STOCK, RD_RIG_VIP_GMAN, RD_RIG_FROSTY, RD_RIG_HOMER
    };
    uint32_t i;
    if (out_rig)
        *out_rig = 0;
    if (!r || !names || !names[0] || !names[1] || !names[2])
        return NULL;
    for (i = 0; i < 7; ++i) {
        const rd_runtime_asset *a = rd_runtime_find_model_tuple(r, NULL, rigs[i], names);
        if (a) {
            if (out_rig)
                *out_rig = rigs[i];
            return a;
        }
    }
    return NULL;
}

static int try_retire_slot(rd_mp_tracker *t, uint32_t slot_num, const rd_mp_slot_state *s)
{
    uint32_t inv[3];
    const char *mnames[3];
    int i;
    if (!t || !t->retire_fn || !s || !s->has_actor || !s->model_names[0][0])
        return 0;
    for (i = 0; i < 3; ++i) {
        inv[i] = s->invisible_objects[i] | s->client_invisible[i];
        mnames[i] = s->model_names[i];
    }
    return t->retire_fn(t->retire_ctx, &s->key, slot_num, s->rig, s->clip, s->frame,
        s->skinnum, s->motion_origin, s->motion_angles, s->scale, inv, mnames);
}

static int try_retire_detached(rd_mp_tracker *t, const rd_mp_detached *d)
{
    uint32_t inv[3];
    const char *mnames[3];
    int i;
    if (!t || !t->retire_fn || !d || !d->active || !d->model_names[0][0])
        return 0;
    for (i = 0; i < 3; ++i) {
        inv[i] = d->invisible_objects[i] | d->client_invisible[i];
        mnames[i] = d->model_names[i];
    }
    return t->retire_fn(t->retire_ctx, &d->key, 0u, d->rig, d->clip, d->frame,
        d->skinnum, d->locked_origin, d->locked_angles, d->scale, inv, mnames);
}

static void park_detached_corpse(rd_mp_tracker *t, rd_mp_slot_state *s, double now)
{
    int i, empty = -1, oldest = 0;
    if (!t || !s || !s->has_actor)
        return;
    for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
        if (!t->detached[i].active) {
            empty = i;
            break;
        }
        if (t->detached[i].expire_time < t->detached[oldest].expire_time)
            oldest = i;
    }
    if (empty < 0) {
        if (!try_retire_detached(t, &t->detached[oldest])) {
            if (t->orphan_count < RD_MP_ORPHAN_CAP)
                t->orphan_keys[t->orphan_count++] = t->detached[oldest].key;
        }
        empty = oldest;
    }
    t->detached[empty].active = 1;
    t->detached[empty].key = s->key;
    t->detached[empty].rig = s->rig;
    t->detached[empty].clip = s->clip;
    t->detached[empty].death_sequence = s->death_sequence;
    t->detached[empty].birth_time = s->birth_time;
    t->detached[empty].skinnum = s->skinnum & 0xff;
    memcpy(t->detached[empty].death_origin, s->death_origin, sizeof s->death_origin);
    memcpy(t->detached[empty].last_dead_origin, s->origin, sizeof s->origin);
    memcpy(t->detached[empty].locked_origin, s->locked_origin, sizeof s->locked_origin);
    memcpy(t->detached[empty].locked_angles, s->locked_angles, sizeof s->locked_angles);
    memcpy(t->detached[empty].launch_velocity, s->launch_velocity, sizeof s->launch_velocity);
    t->detached[empty].start_z = s->start_z;
    t->detached[empty].impact_valid = s->impact_valid;
    t->detached[empty].impact_death_tick = s->impact_death_tick;
    memcpy(t->detached[empty].impact_point, s->impact_point, sizeof s->impact_point);
    memcpy(t->detached[empty].impact_direction, s->impact_direction, sizeof s->impact_direction);
    t->detached[empty].impact_kick = s->impact_kick;
    t->detached[empty].impact_delta_valid = s->impact_delta_valid;
    memcpy(t->detached[empty].impact_delta, s->impact_delta, sizeof s->impact_delta);
    t->detached[empty].impact_kickscale_valid = s->impact_kickscale_valid;
    t->detached[empty].impact_kickscale = s->impact_kickscale;
    t->detached[empty].impact_verticalscale_valid = s->impact_verticalscale_valid;
    t->detached[empty].impact_verticalscale = s->impact_verticalscale;
    t->detached[empty].impact_radial = s->impact_radial;
    t->detached[empty].impact_weapon = s->impact_weapon;
    t->detached[empty].expire_time = now + 12.0;
    t->detached[empty].frame = s->frame;
    t->detached[empty].scale = s->scale;
    t->detached[empty].anim_tick = s->anim_tick;
    t->detached[empty].anim_frame = s->anim_frame;
    t->detached[empty].anim_prev_frame = s->anim_prev_frame;
    t->detached[empty].anim_frame_time = s->anim_frame_time;
    t->detached[empty].anim_last_dt = s->anim_last_dt;
    t->detached[empty].anim_period = s->anim_period;
    t->detached[empty].anim_end_time = s->anim_end_time;
    t->detached[empty].anim_avail_time = s->anim_avail_time;
    memcpy(t->detached[empty].model_names, s->model_names, sizeof s->model_names);
    memcpy(t->detached[empty].invisible_objects, s->invisible_objects, sizeof s->invisible_objects);
    memcpy(t->detached[empty].client_invisible, s->client_invisible, sizeof s->client_invisible);
    memcpy(t->detached[empty].limb_damage, s->limb_damage, sizeof s->limb_damage);
    s->has_actor = 0;
    memset(s->client_invisible, 0, sizeof s->client_invisible);
    memset(s->limb_damage, 0, sizeof s->limb_damage);
}

static uint32_t alloc_actor_slot(const rd_mp_tracker *t, uint32_t preferred)
{
    uint32_t cand, i;
    int used;

    if (preferred >= 1u && preferred < 256u) {
        used = 0;
        for (i = 0; i < t->slot_capacity; ++i) {
            if (t->slots[i].active && t->slots[i].has_actor && t->slots[i].key.slot == preferred) {
                used = 1;
                break;
            }
        }
        if (!used) {
            for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
                if (t->detached[i].active && t->detached[i].key.slot == preferred) {
                    used = 1;
                    break;
                }
            }
        }
        if (!used) {
            for (i = 0; i < RD_MP_EXT_CAP; ++i) {
                if (t->ext_corpses[i].active && t->ext_corpses[i].key.slot == preferred) {
                    used = 1;
                    break;
                }
            }
        }
        if (!used)
            return preferred;
    }

    for (cand = 1u; cand < (uint32_t)(RD_ENTITY_CAPACITY - 32u); ++cand) {
        used = 0;
        for (i = 0; i < t->slot_capacity; ++i) {
            if (t->slots[i].active && t->slots[i].has_actor && t->slots[i].key.slot == cand) {
                used = 1;
                break;
            }
        }
        if (used)
            continue;
        for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
            if (t->detached[i].active && t->detached[i].key.slot == cand) {
                used = 1;
                break;
            }
        }
        if (used)
            continue;
        for (i = 0; i < RD_MP_EXT_CAP; ++i) {
            if (t->ext_corpses[i].active && t->ext_corpses[i].key.slot == cand) {
                used = 1;
                break;
            }
        }
        if (!used)
            return cand;
    }
    return (preferred >= 1u && preferred < (uint32_t)(RD_ENTITY_CAPACITY - 32u)) ? preferred : 1u;
}

static int claim_detached_corpse(rd_mp_tracker *t, int skinnum, const float origin[3], rd_mp_slot_state *dst)
{
    int i, best = -1;
    float best_dist = 512.0f;
    for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
        float d0, d1, d;
        if (!t->detached[i].active || t->detached[i].skinnum != (skinnum & 0xff))
            continue;
        d0 = vec3_dist(t->detached[i].death_origin, origin);
        d1 = vec3_dist(t->detached[i].last_dead_origin, origin);
        d = (d0 < d1) ? d0 : d1;
        if (d <= best_dist) {
            best_dist = d;
            best = i;
        }
    }
    if (best < 0)
        return 0;
    dst->has_actor = 1;
    dst->actor_claim_tick = t->server_tick;
    dst->key = t->detached[best].key;
    dst->rig = t->detached[best].rig;
    dst->clip = t->detached[best].clip;
    dst->death_sequence = t->detached[best].death_sequence;
    dst->birth_time = t->detached[best].birth_time;
    memcpy(dst->death_origin, t->detached[best].death_origin, sizeof dst->death_origin);
    memcpy(dst->locked_origin, t->detached[best].locked_origin, sizeof dst->locked_origin);
    memcpy(dst->locked_angles, t->detached[best].locked_angles, sizeof dst->locked_angles);
    memcpy(dst->motion_origin, dst->locked_origin, sizeof dst->motion_origin);
    memcpy(dst->motion_prev_origin, dst->locked_origin, sizeof dst->motion_prev_origin);
    memcpy(dst->motion_angles, dst->locked_angles, sizeof dst->motion_angles);
    memcpy(dst->motion_prev_angles, dst->locked_angles, sizeof dst->motion_prev_angles);
    memcpy(dst->launch_velocity, t->detached[best].launch_velocity, sizeof dst->launch_velocity);
    dst->start_z = origin[2];
    dst->last_z = origin[2];
    dst->last_z_time = t->now;
    dst->last_z_tick = t->server_tick;
    dst->sink_base_z = origin[2];
    dst->small_drop_count = 0;
    dst->small_drop_time = 0.0;
    dst->last_drop_rate = 0.0;
    dst->sinking = 0;
    dst->anim_tick = t->detached[best].anim_tick;
    dst->anim_frame = t->detached[best].anim_frame;
    dst->anim_prev_frame = t->detached[best].anim_prev_frame;
    dst->anim_frame_time = t->detached[best].anim_frame_time;
    dst->anim_last_dt = t->detached[best].anim_last_dt;
    dst->anim_period = t->detached[best].anim_period;
    dst->anim_end_time = t->detached[best].anim_end_time;
    dst->anim_avail_time = t->detached[best].anim_avail_time;
    dst->impact_valid = t->detached[best].impact_valid;
    dst->impact_death_tick = t->detached[best].impact_death_tick;
    memcpy(dst->impact_point, t->detached[best].impact_point, sizeof dst->impact_point);
    memcpy(dst->impact_direction, t->detached[best].impact_direction, sizeof dst->impact_direction);
    dst->impact_kick = t->detached[best].impact_kick;
    dst->impact_delta_valid = t->detached[best].impact_delta_valid;
    memcpy(dst->impact_delta, t->detached[best].impact_delta, sizeof dst->impact_delta);
    dst->impact_kickscale_valid = t->detached[best].impact_kickscale_valid;
    dst->impact_kickscale = t->detached[best].impact_kickscale;
    dst->impact_verticalscale_valid = t->detached[best].impact_verticalscale_valid;
    dst->impact_verticalscale = t->detached[best].impact_verticalscale;
    dst->impact_radial = t->detached[best].impact_radial;
    dst->impact_weapon = t->detached[best].impact_weapon;
    memcpy(dst->invisible_objects, t->detached[best].invisible_objects, sizeof dst->invisible_objects);
    memcpy(dst->client_invisible, t->detached[best].client_invisible, sizeof dst->client_invisible);
    memcpy(dst->limb_damage, t->detached[best].limb_damage, sizeof dst->limb_damage);
    t->detached[best].active = 0;
    return 1;
}

static int claim_active_player_corpse(rd_mp_tracker *t, int max_clients, int skinnum, const float origin[3], rd_mp_slot_state *dst)
{
    uint32_t i, limit, best = UINT32_MAX;
    float best_dist = 512.0f;
    if (!t || !t->slots || t->slot_capacity <= 1u)
        return 0;
    if (max_clients > 0 && (uint32_t)max_clients < t->slot_capacity)
        limit = (uint32_t)max_clients;
    else
        limit = (t->slot_capacity > 256u) ? 255u : (t->slot_capacity - 1u);
    for (i = 1u; i <= limit; ++i) {
        const rd_mp_slot_state *p = &t->slots[i];
        float d0, d1, d;
        if (!p->active || !p->has_actor || !p->is_player || p->seen_this_frame)
            continue;
        if ((p->skinnum & 0xff) != (skinnum & 0xff))
            continue;
        d0 = vec3_dist(p->death_origin, origin);
        d1 = vec3_dist(p->origin, origin);
        d = (d0 < d1) ? d0 : d1;
        if (d <= best_dist) {
            best_dist = d;
            best = i;
        }
    }
    if (best == UINT32_MAX)
        return 0;
    {
        rd_mp_slot_state *p = &t->slots[best];
        dst->has_actor = 1;
        dst->actor_claim_tick = t->server_tick;
        dst->key = p->key;
        dst->rig = p->rig;
        dst->clip = p->clip;
        dst->death_sequence = p->death_sequence;
        dst->birth_time = p->birth_time;
        memcpy(dst->death_origin, p->death_origin, sizeof dst->death_origin);
        memcpy(dst->locked_origin, p->locked_origin, sizeof dst->locked_origin);
        memcpy(dst->locked_angles, p->locked_angles, sizeof dst->locked_angles);
        memcpy(dst->motion_origin, dst->locked_origin, sizeof dst->motion_origin);
        memcpy(dst->motion_prev_origin, dst->locked_origin, sizeof dst->motion_prev_origin);
        memcpy(dst->motion_angles, dst->locked_angles, sizeof dst->motion_angles);
        memcpy(dst->motion_prev_angles, dst->locked_angles, sizeof dst->motion_prev_angles);
        memcpy(dst->launch_velocity, p->launch_velocity, sizeof dst->launch_velocity);
        dst->start_z = origin[2];
        dst->last_z = origin[2];
        dst->last_z_time = t->now;
        dst->sink_base_z = origin[2];
        dst->small_drop_count = 0;
        dst->sinking = 0;
        dst->anim_tick = p->anim_tick;
        dst->anim_frame = p->anim_frame;
        dst->anim_prev_frame = p->anim_prev_frame;
        dst->anim_frame_time = p->anim_frame_time;
        dst->anim_last_dt = p->anim_last_dt;
        dst->anim_period = p->anim_period;
        dst->anim_end_time = p->anim_end_time;
        dst->anim_avail_time = p->anim_avail_time;
        dst->impact_valid = p->impact_valid;
        dst->impact_death_tick = p->impact_death_tick;
        memcpy(dst->impact_point, p->impact_point, sizeof dst->impact_point);
        memcpy(dst->impact_direction, p->impact_direction, sizeof dst->impact_direction);
        dst->impact_kick = p->impact_kick;
        dst->impact_delta_valid = p->impact_delta_valid;
        memcpy(dst->impact_delta, p->impact_delta, sizeof dst->impact_delta);
        dst->impact_kickscale_valid = p->impact_kickscale_valid;
        dst->impact_kickscale = p->impact_kickscale;
        dst->impact_verticalscale_valid = p->impact_verticalscale_valid;
        dst->impact_verticalscale = p->impact_verticalscale;
        dst->impact_radial = p->impact_radial;
        dst->impact_weapon = p->impact_weapon;
        memcpy(dst->invisible_objects, p->invisible_objects, sizeof dst->invisible_objects);
        memcpy(dst->client_invisible, p->client_invisible, sizeof dst->client_invisible);
        memcpy(dst->limb_damage, p->limb_damage, sizeof dst->limb_damage);
        p->has_actor = 0;
        p->active = 0;
        p->frame = 0;
        p->prev_frame = 0;
        memset(p->client_invisible, 0, sizeof p->client_invisible);
        memset(p->limb_damage, 0, sizeof p->limb_damage);
    }
    return 1;
}

void rd_mp_tracker_init(rd_mp_tracker *t, uint32_t epoch)
{
    if (!t)
        return;
    memset(t, 0, sizeof *t);
    t->epoch = epoch ? epoch : 1u;
    t->next_generation = 1u;
    t->packet_seq = 1u;
    t->tick_interval = 0.1;
    t->slot_capacity = 512u;
    t->slots = (rd_mp_slot_state *)calloc(t->slot_capacity, sizeof *t->slots);
}

void rd_mp_tracker_reset(rd_mp_tracker *t, uint32_t epoch)
{
    rd_mp_slot_state *slots;
    uint32_t cap;
    rd_mp_weapon_kick_fn wk_fn;
    void *wk_ctx;
    rd_mp_gib_fn gib_fn;
    void *gib_ctx;
    rd_mp_blast_radii_fn br_fn;
    void *br_ctx;
    rd_mp_retire_fn ret_fn;
    void *ret_ctx;
    rd_mp_round_reset_fn rr_fn;
    void *rr_ctx;
    double host_ti;
    int cdism;
    if (!t)
        return;
    slots = t->slots;
    cap = t->slot_capacity;
    wk_fn = t->weapon_kick_fn;
    wk_ctx = t->weapon_kick_ctx;
    gib_fn = t->gib_fn;
    gib_ctx = t->gib_ctx;
    br_fn = t->blast_radii_fn;
    br_ctx = t->blast_radii_ctx;
    ret_fn = t->retire_fn;
    ret_ctx = t->retire_ctx;
    rr_fn = t->round_reset_fn;
    rr_ctx = t->round_reset_ctx;
    host_ti = t->host_tick_interval;
    cdism = t->client_dismember_enabled;
    memset(t, 0, sizeof *t);
    t->slots = slots;
    t->slot_capacity = cap;
    t->weapon_kick_fn = wk_fn;
    t->weapon_kick_ctx = wk_ctx;
    t->gib_fn = gib_fn;
    t->gib_ctx = gib_ctx;
    t->blast_radii_fn = br_fn;
    t->blast_radii_ctx = br_ctx;
    t->retire_fn = ret_fn;
    t->retire_ctx = ret_ctx;
    t->round_reset_fn = rr_fn;
    t->round_reset_ctx = rr_ctx;
    t->host_tick_interval = host_ti;
    t->client_dismember_enabled = cdism;
    if (t->slots && t->slot_capacity)
        memset(t->slots, 0, (size_t)t->slot_capacity * sizeof *t->slots);
    t->epoch = epoch ? epoch : 1u;
    t->next_generation = 1u;
    t->packet_seq = 1u;
    t->tick_interval = (host_ti >= 0.005 && host_ti <= 0.25) ? host_ti : 0.1;
}

void rd_mp_tracker_set_sv_fps(rd_mp_tracker *t, int sv_fps)
{
    if (!t)
        return;
    if (sv_fps >= 10 && sv_fps <= 200) {
        double dt = 1.0 / (double)sv_fps;
        if (dt >= 0.005 && dt <= 0.25) {
            t->host_tick_interval = dt;
            t->tick_interval = dt;
            return;
        }
    }
    t->host_tick_interval = 0.0;
}

void rd_mp_tracker_set_round_reset_fn(rd_mp_tracker *t, rd_mp_round_reset_fn fn, void *ctx)
{
    if (!t)
        return;
    t->round_reset_fn = fn;
    t->round_reset_ctx = ctx;
}

void rd_mp_tracker_set_weapon_kick(rd_mp_tracker *t, rd_mp_weapon_kick_fn fn, void *ctx)
{
    if (!t)
        return;
    t->weapon_kick_fn = fn;
    t->weapon_kick_ctx = ctx;
}

void rd_mp_tracker_set_gib_fn(rd_mp_tracker *t, rd_mp_gib_fn fn, void *ctx)
{
    if (!t)
        return;
    t->gib_fn = fn;
    t->gib_ctx = ctx;
}

void rd_mp_tracker_set_blast_radii_fn(rd_mp_tracker *t, rd_mp_blast_radii_fn fn, void *ctx)
{
    if (!t)
        return;
    t->blast_radii_fn = fn;
    t->blast_radii_ctx = ctx;
}

void rd_mp_tracker_set_retire_callback(rd_mp_tracker *t, rd_mp_retire_fn fn, void *ctx)
{
    if (!t)
        return;
    t->retire_fn = fn;
    t->retire_ctx = ctx;
}

void rd_mp_tracker_set_client_dismember(rd_mp_tracker *t, int enabled)
{
    if (!t)
        return;
    t->client_dismember_enabled = enabled ? 1 : 0;
}

void rd_mp_register_ext_corpse(rd_mp_tracker *t, const rd_entity_key *key, const uint32_t invisible[3])
{
    int i, empty = -1;
    if (!t || !key)
        return;
    for (i = 0; i < RD_MP_EXT_CAP; ++i) {
        if (t->ext_corpses[i].active && rd_key_equal(&t->ext_corpses[i].key, key)) {
            if (invisible)
                memcpy(t->ext_corpses[i].invisible_objects, invisible, sizeof t->ext_corpses[i].invisible_objects);
            return;
        }
        if (!t->ext_corpses[i].active && empty < 0)
            empty = i;
    }
    if (empty >= 0) {
        memset(&t->ext_corpses[empty], 0, sizeof t->ext_corpses[empty]);
        t->ext_corpses[empty].active = 1;
        t->ext_corpses[empty].key = *key;
        if (invisible)
            memcpy(t->ext_corpses[empty].invisible_objects, invisible, sizeof t->ext_corpses[empty].invisible_objects);
    }
}

void rd_mp_unregister_ext_corpse(rd_mp_tracker *t, const rd_entity_key *key)
{
    int i;
    if (!t || !key)
        return;
    for (i = 0; i < RD_MP_EXT_CAP; ++i) {
        if (t->ext_corpses[i].active && rd_key_equal(&t->ext_corpses[i].key, key))
            t->ext_corpses[i].active = 0;
    }
}

int rd_mp_get_ext_invisible(const rd_mp_tracker *t, const rd_entity_key *key, uint32_t out_invisible[3])
{
    int i;
    if (!t || !key || !out_invisible)
        return 0;
    for (i = 0; i < RD_MP_EXT_CAP; ++i) {
        if (t->ext_corpses[i].active && rd_key_equal(&t->ext_corpses[i].key, key)) {
            memcpy(out_invisible, t->ext_corpses[i].invisible_objects, 3u * sizeof(uint32_t));
            return 1;
        }
    }
    return 0;
}

void rd_mp_tracker_destroy(rd_mp_tracker *t)
{
    if (!t)
        return;
    free(t->slots);
    memset(t, 0, sizeof *t);
}

static rd_mp_slot_state *ensure_slot(rd_mp_tracker *t, uint32_t slot_num)
{
    if (!t || slot_num >= RD_ENTITY_CAPACITY)
        return NULL;
    if (slot_num >= t->slot_capacity) {
        uint32_t new_cap = t->slot_capacity ? t->slot_capacity : 512u;
        rd_mp_slot_state *grown;
        while (new_cap <= slot_num)
            new_cap *= 2u;
        if (new_cap > RD_ENTITY_CAPACITY)
            new_cap = RD_ENTITY_CAPACITY;
        grown = (rd_mp_slot_state *)realloc(t->slots, (size_t)new_cap * sizeof *grown);
        if (!grown)
            return NULL;
        memset(grown + t->slot_capacity, 0, (size_t)(new_cap - t->slot_capacity) * sizeof *grown);
        t->slots = grown;
        t->slot_capacity = new_cap;
    }
    return t->slots + slot_num;
}

double rd_mp_tick_interval(const rd_mp_tracker *t)
{
    if (!t)
        return 0.1;
    if (t->host_tick_interval >= 0.005 && t->host_tick_interval <= 0.25)
        return t->host_tick_interval;
    if (!(t->tick_interval >= 0.005 && t->tick_interval <= 0.25))
        return 0.1;
    return t->tick_interval;
}

int rd_mp_slot_motion_timing(const rd_mp_tracker *t, uint32_t slot_num,
    double *out_end, double *out_duration, double *out_available)
{
    const rd_mp_slot_state *s;
    if (!t || !t->slots || slot_num >= t->slot_capacity)
        return 0;
    s = &t->slots[slot_num];
    if (!s->active || !s->has_actor)
        return 0;
    if (out_end)
        *out_end = s->anim_end_time;
    if (out_duration)
        *out_duration = (s->anim_period >= 0.005 && s->anim_period <= 1.0) ? s->anim_period : 0.1;
    if (out_available)
        *out_available = s->anim_avail_time;
    return 1;
}

static void update_tick_interval(rd_mp_tracker *t, uint32_t server_tick, double now)
{
    static const double canonical[4] = {0.1, 0.05, 1.0 / 30.0, 0.025};
    uint32_t idx;
    if (!t || server_tick == 0u)
        return;
    if (t->host_tick_interval >= 0.005 && t->host_tick_interval <= 0.25) {
        t->tick_interval = t->host_tick_interval;
        return;
    }
    if (t->tick_hist_count > 0u) {
        uint32_t last_idx = (t->tick_hist_head + t->tick_hist_count - 1u) % RD_MP_TICK_HIST_CAP;
        const rd_mp_tick_sample *last = &t->tick_hist[last_idx];
        double dt_wall = now - last->time;
        if (server_tick == last->tick)
            return;
        /* Ignore small out-of-order reordered UDP snapshots without wiping tick history. */
        if (server_tick < last->tick && (last->tick - server_tick) <= 64u)
            return;
        if (server_tick < last->tick || dt_wall < -0.5 ||
            dt_wall > 2.0 || server_tick - last->tick > 200u) {
            t->tick_hist_head = 0u;
            t->tick_hist_count = 1u;
            t->tick_hist[0].tick = server_tick;
            t->tick_hist[0].time = now;
            return;
        }
        /* Ignore coalesced UDP burst deliveries arriving within 2ms without wiping history. */
        if (dt_wall <= 0.002)
            return;
    }
    if (t->tick_hist_count < RD_MP_TICK_HIST_CAP) {
        idx = (t->tick_hist_head + t->tick_hist_count) % RD_MP_TICK_HIST_CAP;
        t->tick_hist_count++;
    } else {
        idx = t->tick_hist_head;
        t->tick_hist_head = (t->tick_hist_head + 1u) % RD_MP_TICK_HIST_CAP;
    }
    t->tick_hist[idx].tick = server_tick;
    t->tick_hist[idx].time = now;

    if (t->tick_hist_count >= 2u) {
        double spans[RD_MP_TICK_HIST_CAP];
        uint32_t scount = 0u, k, a, b;
        uint32_t stride = (t->tick_hist_count >= 5u) ? 4u : (t->tick_hist_count - 1u);
        double est = 0.0;

        /* Median of 4-step spans: averages +-25ms jitter and 60Hz render quantization
         * while rejecting 5-6 packet coalesced UDP stall bursts (6ms apart). */
        for (k = stride; k < t->tick_hist_count; ++k) {
            uint32_t i0 = (t->tick_hist_head + k - stride) % RD_MP_TICK_HIST_CAP;
            uint32_t i1 = (t->tick_hist_head + k) % RD_MP_TICK_HIST_CAP;
            const rd_mp_tick_sample *s0 = &t->tick_hist[i0];
            const rd_mp_tick_sample *s1 = &t->tick_hist[i1];
            if (s1->tick > s0->tick && s1->time > s0->time + 1e-4) {
                double r = (s1->time - s0->time) / (double)(s1->tick - s0->tick);
                if (r >= 0.005 && r <= 0.25)
                    spans[scount++] = r;
            }
        }
        if (scount > 0u) {
            for (a = 1u; a < scount; ++a) {
                double v = spans[a];
                b = a;
                while (b > 0u && spans[b - 1u] > v) {
                    spans[b] = spans[b - 1u];
                    --b;
                }
                spans[b] = v;
            }
            est = (scount & 1u) ? spans[scount / 2u]
                : 0.5 * (spans[scount / 2u - 1u] + spans[scount / 2u]);
        }

        /* Fast convergence on genuine mid-session sv_fps switch (e.g., 10Hz -> 40Hz):
         * if the most recent >=12 samples span >=0.25s consistently at a new canonical rate,
         * prefer that rate over older pre-switch history. */
        if (t->tick_hist_count >= 12u) {
            uint32_t rstart = t->tick_hist_count - 12u;
            uint32_t ri0 = (t->tick_hist_head + rstart) % RD_MP_TICK_HIST_CAP;
            const rd_mp_tick_sample *rs0 = &t->tick_hist[ri0];
            const rd_mp_tick_sample *rs1 = &t->tick_hist[idx];
            if (rs1->tick > rs0->tick && (rs1->time - rs0->time) >= 0.25) {
                double rspan = (rs1->time - rs0->time) / (double)(rs1->tick - rs0->tick);
                double rspans[12];
                uint32_t rcnt = 0u;
                for (k = rstart + 4u; k < t->tick_hist_count; ++k) {
                    uint32_t j0 = (t->tick_hist_head + k - 4u) % RD_MP_TICK_HIST_CAP;
                    uint32_t j1 = (t->tick_hist_head + k) % RD_MP_TICK_HIST_CAP;
                    const rd_mp_tick_sample *p0 = &t->tick_hist[j0];
                    const rd_mp_tick_sample *p1 = &t->tick_hist[j1];
                    if (p1->tick > p0->tick && p1->time > p0->time + 1e-4)
                        rspans[rcnt++] = (p1->time - p0->time) / (double)(p1->tick - p0->tick);
                }
                if (rcnt >= 5u && rspan >= 0.015 && rspan <= 0.25) {
                    double rmed;
                    for (a = 1u; a < rcnt; ++a) {
                        double v = rspans[a];
                        b = a;
                        while (b > 0u && rspans[b - 1u] > v) {
                            rspans[b] = rspans[b - 1u];
                            --b;
                        }
                        rspans[b] = v;
                    }
                    rmed = (rcnt & 1u) ? rspans[rcnt / 2u]
                        : 0.5 * (rspans[rcnt / 2u - 1u] + rspans[rcnt / 2u]);
                    /* Require all recent 4-step spans to be non-burst (>=15ms) and consistent
                     * (max/min <= 2.0) so a 6ms coalesced UDP stall burst never mimics a rate switch. */
                    if (est > 0.0 && rspans[0] >= 0.015 && rspans[rcnt - 1u] <= 2.0 * rspans[0] &&
                        fabs(rmed - rspan) <= 0.15 * rmed &&
                        fabs(rmed - est) > 0.25 * rmed) {
                        est = rmed;
                    }
                }
            }
        }

        if (est > 0.0) {
            if (t->tick_hist_count >= 4u) {
                for (k = 0u; k < 4u; ++k) {
                    if (k == 3u) {
                        /* Non-overlapping 40 Hz snap window [0.0205, 0.0285] keeps >=4.8ms margin from 30 Hz. */
                        if (est >= 0.0205 && est <= 0.0285) {
                            est = canonical[k];
                            break;
                        }
                    } else if (fabs(est - canonical[k]) <= 0.12 * canonical[k]) {
                        est = canonical[k];
                        break;
                    }
                }
            }
            if (est < 0.005) est = 0.005;
            if (est > 0.25) est = 0.25;
            t->tick_interval = est;
        }
    }
}

void rd_mp_begin_snapshot(rd_mp_tracker *t, uint32_t server_tick, double now)
{
    uint32_t i;
    if (!t)
        return;
    update_tick_interval(t, server_tick, now);
    t->server_tick = server_tick;
    t->now = now;
    t->in_snapshot = 1;
    t->snap_player_teleports = 0;
    t->snap_dead_respawns = 0;
    t->snap_had_bodyque = 0;
    t->snap_seen_bodyque = 0;
    for (i = 0; i < t->slot_capacity; ++i) {
        if (t->slots[i].active && t->slots[i].has_actor && !t->slots[i].is_player && t->slots[i].modelindex == 255)
            t->snap_had_bodyque++;
        t->slots[i].seen_this_frame = 0;
    }
}

void rd_mp_observe_alive_info(rd_mp_tracker *t, uint32_t slot_num, int skinnum,
    const float origin[3], const float angles[3], float scale, const char *const model_names[3], double now)
{
    rd_mp_slot_state *s;
    int i;
    if (!t || !origin || !angles)
        return;
    s = ensure_slot(t, slot_num);
    if (!s)
        return;
    /* Drop out-of-order older living snapshots so velocity/origin never jump backwards. */
    if (s->active && !s->has_actor && t->server_tick < s->prev_tick &&
        (s->prev_tick - t->server_tick) <= 64u) {
        s->seen_this_frame = 1;
        return;
    }
    if (s->active && s->has_actor && s->is_player)
        park_detached_corpse(t, s, now);
    if (!s->has_actor) {
        memset(s->client_invisible, 0, sizeof s->client_invisible);
        memset(s->limb_damage, 0, sizeof s->limb_damage);
    }
    if (s->active && t->server_tick != s->prev_tick) {
        double tick_sec = rd_mp_tick_interval(t);
        double dt = tick_sec;
        if (t->server_tick > s->prev_tick) {
            dt = tick_sec * (double)(t->server_tick - s->prev_tick);
            if (dt < 0.005) dt = 0.005;
            if (dt > 0.5) dt = 0.5;
        }
        if (vec3_dist(origin, s->origin) < 256.0f) {
            for (i = 0; i < 3; ++i)
                s->velocity[i] = (float)((origin[i] - s->origin[i]) / dt);
        } else {
            memset(s->velocity, 0, sizeof s->velocity);
        }
        memcpy(s->prev_origin, s->origin, sizeof s->prev_origin);
        memcpy(s->prev_angles, s->angles, sizeof s->prev_angles);
    } else if (!s->active) {
        memcpy(s->prev_origin, origin, sizeof s->prev_origin);
        memcpy(s->prev_angles, angles, sizeof s->prev_angles);
        memset(s->velocity, 0, sizeof s->velocity);
    }
    s->active = 1;
    s->seen_this_frame = 1;
    s->is_player = 1;
    s->frame = 0;
    s->prev_frame = 0;
    if (!s->has_actor) {
        memset(s->client_invisible, 0, sizeof s->client_invisible);
        memset(s->limb_damage, 0, sizeof s->limb_damage);
    }

    s->prev_tick = t->server_tick;
    if (skinnum >= 0)
        s->skinnum = skinnum;
    s->scale = scale;
    memcpy(s->origin, origin, sizeof s->origin);
    memcpy(s->angles, angles, sizeof s->angles);
    s->last_seen_time = now;
    s->last_sample_time = now;
    s->has_alive_state = 1;
    s->alive_tick = t->server_tick;
    if (skinnum >= 0)
        s->alive_skinnum = skinnum;
    memcpy(s->alive_origin, origin, sizeof s->alive_origin);
    memcpy(s->alive_angles, angles, sizeof s->alive_angles);
    memcpy(s->alive_velocity, s->velocity, sizeof s->alive_velocity);
    s->alive_scale = scale;
    s->alive_time = now;
    if (model_names && model_names[0] && model_names[1] && model_names[2]) {
        for (i = 0; i < 3; ++i)
            snprintf(s->alive_model_names[i], sizeof s->alive_model_names[i], "%s", model_names[i]);
    }
}

void rd_mp_observe_alive(rd_mp_tracker *t, uint32_t slot_num, const float origin[3], const float angles[3], double now)
{
    rd_mp_observe_alive_info(t, slot_num, -1, origin, angles, 0.0f, NULL, now);
}

void rd_mp_end_snapshot(rd_mp_tracker *t, rd_runtime *r, double now)
{
    uint32_t i;
    int round_reset = 0;
    if (!t)
        return;
    t->now = now;
    t->in_snapshot = 0;

    if (t->orphan_count > 0u) {
        if (r) {
            for (i = 0u; i < t->orphan_count; ++i)
                rd_runtime_remove(r, &t->orphan_keys[i]);
        }
        t->orphan_count = 0u;
    }

    if ((t->snap_had_bodyque > 0 && t->snap_seen_bodyque == 0 && t->snap_player_teleports >= 2) ||
        t->snap_dead_respawns >= 3) {
        round_reset = 1;
    }

    if (round_reset) {
        for (i = 0; i < t->slot_capacity; ++i) {
            rd_mp_slot_state *s = t->slots + i;
            if (!s->active)
                continue;
            if (s->has_actor) {
                if (r)
                    rd_runtime_remove(r, &s->key);
                s->has_actor = 0;
                memset(s->client_invisible, 0, sizeof s->client_invisible);
                memset(s->limb_damage, 0, sizeof s->limb_damage);
            }
            if (!s->seen_this_frame) {
                s->active = 0;
                s->frame = 0;
                s->prev_frame = 0;
            }
        }
        for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
            if (t->detached[i].active) {
                if (r)
                    rd_runtime_remove(r, &t->detached[i].key);
                t->detached[i].active = 0;
            }
        }
        for (i = 0; i < RD_MP_EXT_CAP; ++i) {
            if (t->ext_corpses[i].active) {
                if (r)
                    rd_runtime_remove(r, &t->ext_corpses[i].key);
                t->ext_corpses[i].active = 0;
            }
        }
        if (t->round_reset_fn)
            t->round_reset_fn(t->round_reset_ctx);
        return;
    }

    for (i = 0; i < t->slot_capacity; ++i) {
        rd_mp_slot_state *s = t->slots + i;
        if (!s->active)
            continue;
        if (!s->seen_this_frame) {
            if (s->has_actor) {
                if (s->is_player) {
                    park_detached_corpse(t, s, now);
                    s->active = 0;
                    s->frame = 0;
                    s->prev_frame = 0;
                } else if (now - s->last_seen_time > (s->sinking ? 0.5 : 16.0)) {
                    if (s->sinking || !try_retire_slot(t, i, s)) {
                        if (r)
                            rd_runtime_remove(r, &s->key);
                    }
                    s->has_actor = 0;
                    s->active = 0;
                    s->frame = 0;
                    s->prev_frame = 0;
                    memset(s->client_invisible, 0, sizeof s->client_invisible);
                    memset(s->limb_damage, 0, sizeof s->limb_damage);
                }
            } else if (now - s->last_seen_time > 0.5) {
                s->active = 0;
                s->frame = 0;
                s->prev_frame = 0;
                memset(s->client_invisible, 0, sizeof s->client_invisible);
                memset(s->limb_damage, 0, sizeof s->limb_damage);
            }
        }
    }
    for (i = 0; i < RD_MP_DETACHED_CAP; ++i) {
        if (t->detached[i].active && now >= t->detached[i].expire_time) {
            if (!try_retire_detached(t, &t->detached[i])) {
                if (r)
                    rd_runtime_remove(r, &t->detached[i].key);
            }
            t->detached[i].active = 0;
        }
    }
}

static const rd_mp_muzzle *match_muzzle_for_impact_ex(const rd_mp_tracker *t, const float pos[3],
    const float *impact_normal, uint32_t packet_seq, int has_packet_seq, double now, int exclude_entnum);
static void compute_muzzle_ray_dir(const rd_mp_muzzle *m, const float pos[3], float ray_dir[3]);

static int should_prefer_hit(const rd_mp_recent_hit *cand, float cand_dist,
    const rd_mp_recent_hit *best, float best_dist)
{
    double dt;
    if (!best)
        return 1;
    dt = cand->time - best->time;
    if (dt > 0.06)
        return 1;
    if (dt < -0.06)
        return 0;
    if (cand->radial != best->radial) {
        if (cand->radial && !best->radial && best->weapon == RD_MP_WEAPON_NONE)
            return 1;
        if (best->radial && !cand->radial && cand->weapon == RD_MP_WEAPON_NONE)
            return 0;
        if (fabs(dt) <= 0.025) {
            if (cand->radial)
                return (cand_dist <= 0.65f * cand->radius) ? 1 : 0;
            return (best_dist <= 0.65f * best->radius) ? 0 : 1;
        }
    }
    if (dt > 0.02)
        return 1;
    if (dt < -0.02)
        return 0;
    if (cand->is_flesh != best->is_flesh)
        return cand->is_flesh ? 1 : 0;
    if (dt > 0.005)
        return 1;
    if (dt < -0.005)
        return 0;
    return cand_dist < best_dist;
}

int rd_mp_observe_entity(
    rd_mp_tracker *t,
    rd_runtime *r,
    uint32_t slot_num,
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
    const char *const model_names[3],
    rd_scene_binding *out_binding,
    rd_death_event *out_event,
    int *out_has_ragdoll)
{
    rd_mp_slot_state *s;
    const rd_runtime_asset *asset = NULL;
    const rd_runtime_clip *clip = NULL;
    const rd_runtime_clip *prev_clip = NULL;
    uint32_t found_rig = 0;
    int in_death = 0, prev_in_death = 0, i;
    int just_died = 0, claimed = 0, new_tick = 0, slot_reused = 0;
    double tick_sec, obs_dt;

    if (out_has_ragdoll)
        *out_has_ragdoll = 0;
    if (!t || !r || !origin || !angles || !model_names || !model_names[0] || !model_names[1] || !model_names[2])
        return 0;
    tick_sec = rd_mp_tick_interval(t);
    rd_runtime_set_tick_seconds(r, tick_sec);
    obs_dt = tick_sec;
    if (out_binding)
        memset(out_binding, 0, sizeof *out_binding);
    if (out_event)
        memset(out_event, 0, sizeof *out_event);

    s = ensure_slot(t, slot_num);
    if (!s)
        return 0;

    new_tick = (!s->active || t->server_tick != s->prev_tick);

    asset = find_asset_any_rig(r, model_names, &found_rig);
    if (asset)
        in_death = find_death_clip_for_asset(asset, frame, &clip);

    /* Track round-reset signals (simultaneous player respawns + BodyQue wipe). */
    if (is_player && new_tick) {
        int ev_tp = (event_id == RD_KP_EV_PLAYER_TELEPORT) ||
            (s->active && vec3_dist(origin, s->origin) > 192.0f && !in_death);
        if (ev_tp && !in_death) {
            t->snap_player_teleports++;
            if (s->active && s->has_actor)
                t->snap_dead_respawns++;
        }
    } else if (!is_player && modelindex == 255 && s->active && s->has_actor) {
        t->snap_seen_bodyque++;
    }

    /* Player respawn / teleport while holding an active ragdoll: hand off to detached queue for BodyQue */
    if (s->active && s->has_actor && s->is_player) {
        int teleported = (new_tick && (event_id == RD_KP_EV_OTHER_TELEPORT || event_id == RD_KP_EV_PLAYER_TELEPORT) &&
            t->server_tick != s->actor_claim_tick) ||
            (vec3_dist(origin, s->origin) > 192.0f);
        if (teleported || !in_death) {
            park_detached_corpse(t, s, t->now);
        } else if (clip && clip->id != s->clip) {
            if ((t->now - s->birth_time) <= 0.25 &&
                s->anim_frame == s->anim_prev_frame &&
                (uint32_t)frame == clip->first_frame) {
                rd_runtime_remove(r, &s->key);
                s->has_actor = 0;
                memset(s->client_invisible, 0, sizeof s->client_invisible);
                memset(s->limb_damage, 0, sizeof s->limb_damage);
                slot_reused = 1;
            } else {
                park_detached_corpse(t, s, t->now);
            }
        }
    }

    /* Non-player slot changed model, left death anim, or BodyQue slot was reused for a new corpse */
    if (s->active && s->has_actor && !s->is_player) {
        int corpse_replaced = new_tick && (
            (event_id == RD_KP_EV_OTHER_TELEPORT && t->server_tick != s->actor_claim_tick) ||
            frame < s->frame - 2 ||
            vec3_dist(origin, s->origin) > 256.0f ||
            (modelindex == 255 && (skinnum & 0xff) != (s->skinnum & 0xff)));
        if (!in_death || (clip && clip->id != s->clip) || strcmp(s->model_names[0], model_names[0]) != 0 ||
            corpse_replaced) {
            if (s->sinking || !try_retire_slot(t, slot_num, s))
                rd_runtime_remove(r, &s->key);
            s->has_actor = 0;
            memset(s->client_invisible, 0, sizeof s->client_invisible);
            memset(s->limb_damage, 0, sizeof s->limb_damage);
            if (corpse_replaced)
                slot_reused = 1;
        }
    }

    /* Try BodyQue claim if this is a corpse slot entering a death animation without an actor yet */
    if (!s->has_actor && !is_player && (max_clients <= 0 || slot_num > (uint32_t)max_clients) && modelindex == 255 && in_death) {
        if (claim_detached_corpse(t, skinnum, origin, s) ||
            claim_active_player_corpse(t, max_clients, skinnum, origin, s)) {
            claimed = 1;
            if (!rd_runtime_asset_clip(asset, s->clip) && clip)
                s->clip = clip->id;
        }
    }

    /* Detect newly dead transition (either transitioned from non-death frame OR newly spawned corpse) */
    if (!s->has_actor && !claimed && in_death && asset && clip) {
        prev_in_death = (s->active && strcmp(s->model_names[0], model_names[0]) == 0)
            ? find_death_clip_for_asset(asset, s->frame, &prev_clip) : 0;
        if (is_player && is_adjacent_death_preframe(asset, clip, frame)) {
            int recently_alive = (s->active && !prev_in_death &&
                    (t->now - s->last_seen_time) <= 0.35) ||
                (s->has_alive_state && (t->now - s->alive_time) <= 0.35);
            if (recently_alive) {
                if (s->preframe_hold_frame != frame || t->now < s->preframe_hold_start) {
                    s->preframe_hold_frame = frame;
                    s->preframe_hold_start = t->now;
                }
                if ((t->now - s->preframe_hold_start) <= 0.15) {
                    s->seen_this_frame = 1;
                    s->last_seen_time = t->now;
                    return 0;
                }
            }
        }
        s->preframe_hold_frame = 0;
        s->preframe_hold_start = 0.0;
        if (!prev_in_death || slot_reused || (s->active && prev_clip && prev_clip->id != clip->id)) {
            uint32_t rig = found_rig ? found_rig : RD_RIG_THUG;
            float v_pre[3] = {0.0f, 0.0f, 0.0f};
            float vcenter[3] = {origin[0], origin[1], origin[2] + 18.0f};
            float prev_vcenter[3] = {s->origin[0], s->origin[1], s->origin[2] + 18.0f};
            int has_prev = (s->active && vec3_dist(origin, s->origin) < 160.0f);
            const rd_mp_recent_hit *best_rh = NULL, *best_rh_orig = NULL;
            rd_mp_recent_hit best_rh_storage;
            float best_dist = 1e30f;
            int stale_bodyque = (!is_player && (max_clients <= 0 || slot_num > (uint32_t)max_clients) &&
                modelindex == 255 && frame > (int)clip->first_frame + 2);

            if (s->active)
                memcpy(v_pre, s->velocity, sizeof v_pre);

            s->key.epoch = t->epoch;
            s->key.slot = alloc_actor_slot(t, slot_num);
            s->key.generation = t->next_generation++;
            s->rig = rig;
            s->clip = clip->id;
            s->death_sequence = ++t->death_sequence;
            s->birth_time = t->now;
            s->actor_claim_tick = t->server_tick;
            s->has_actor = 1;
            s->sinking = 0;
            memset(s->client_invisible, 0, sizeof s->client_invisible);
            memset(s->limb_damage, 0, sizeof s->limb_damage);
            s->start_z = origin[2];
            s->last_z = origin[2];
            s->last_z_time = t->now;
            s->last_z_tick = t->server_tick;
            s->sink_base_z = origin[2];
            s->small_drop_count = 0;
            s->small_drop_time = 0.0;
            s->last_drop_rate = 0.0;
            s->anim_tick = (t->server_tick > 0u) ? t->server_tick : 1u;
            s->anim_frame = frame;
            s->anim_prev_frame = frame;
            s->anim_frame_time = t->now;
            s->anim_last_dt = 0.1;
            s->anim_period = 0.1;
            s->anim_avail_time = t->now;
            s->anim_end_time = t->now;
            s->impact_valid = 0;
            s->impact_death_tick = s->anim_tick;
            memset(s->impact_point, 0, sizeof s->impact_point);
            memset(s->impact_direction, 0, sizeof s->impact_direction);
            s->impact_kick = 0.0f;
            s->impact_delta_valid = 0;
            memset(s->impact_delta, 0, sizeof s->impact_delta);
            s->impact_kickscale_valid = 0;
            s->impact_kickscale = 1.0f;
            s->impact_verticalscale_valid = 0;
            s->impact_verticalscale = 1.0f;
            s->impact_radial = 0u;
            s->impact_weapon = RD_MP_WEAPON_NONE;
            memcpy(s->death_origin, origin, sizeof s->death_origin);
            memcpy(s->locked_origin, origin, sizeof s->locked_origin);
            memcpy(s->locked_angles, angles, sizeof s->locked_angles);
            if (!stale_bodyque) {
                uint32_t k;
                for (k = 0; k < RD_MP_RECENT_HIT_CAP; ++k) {
                    const rd_mp_recent_hit *rh = &t->recent_hits[k];
                    float d;
                    if (!rh->valid || t->now < rh->time - 0.05 || t->now - rh->time > 0.50)
                        continue;
                    if (rh->radial) {
                        float d0 = vec3_dist(rh->point, origin);
                        float d1 = vec3_dist(rh->point, vcenter);
                        d = (d0 < d1) ? d0 : d1;
                        if (d > rh->radius)
                            continue;
                    } else {
                        float d0 = vec3_dist(rh->point, origin);
                        float d1 = vec3_dist(rh->point, vcenter);
                        d = (d0 < d1) ? d0 : d1;
                        if (has_prev) {
                            float d2 = vec3_dist(rh->point, s->origin);
                            float d3 = vec3_dist(rh->point, prev_vcenter);
                            if (d2 < d) d = d2;
                            if (d3 < d) d = d3;
                        }
                        if (d > 96.0f)
                            continue;
                    }
                    {
                        int need_rematch = 0;
                        if (!rh->radial && (!rh->dir_valid || rh->shooter_entnum == (int)slot_num)) {
                            need_rematch = 1;
                        } else if (!rh->radial) {
                            float sh_eye[3];
                            int has_sh_eye = 0;
                            if (rh->shooter_entnum > 0 && (uint32_t)rh->shooter_entnum < t->slot_capacity) {
                                const rd_mp_slot_state *sh = &t->slots[rh->shooter_entnum];
                                if (sh->active && !sh->has_actor && fabs(t->now - sh->last_seen_time) <= 0.35) {
                                    sh_eye[0] = sh->origin[0];
                                    sh_eye[1] = sh->origin[1];
                                    sh_eye[2] = sh->origin[2] + 22.0f;
                                    has_sh_eye = 1;
                                }
                            }
                            if (!has_sh_eye && rh->shooter_origin_valid) {
                                memcpy(sh_eye, rh->shooter_origin, sizeof sh_eye);
                                has_sh_eye = 1;
                            }
                            if (has_sh_eye) {
                                float sdx = vcenter[0] - sh_eye[0];
                                float sdy = vcenter[1] - sh_eye[1];
                                float sdz = vcenter[2] - sh_eye[2];
                                float slen = sqrtf(sdx * sdx + sdy * sdy + sdz * sdz);
                                float salong = sdx * rh->dir[0] + sdy * rh->dir[1] + sdz * rh->dir[2];
                                if (slen > 16.0f && (salong < 12.0f || (salong / slen) < 0.35f))
                                    need_rematch = 1;
                            }
                        }
                        if (need_rematch) {
                            const rd_mp_muzzle *m2 = match_muzzle_for_impact_ex(
                                t, rh->point, NULL, rh->packet_seq, 1, rh->time, (int)slot_num);
                            rd_mp_recent_hit cand;
                            rd_mp_weapon_kick wk2;
                            if (!m2)
                                continue;
                            resolve_weapon_kick(t, m2->weapon, m2->silenced, rh->te_type, rh->fallback_kick, &wk2);
                            if (wk2.base_kick <= 0.0)
                                continue;
                            cand = *rh;
                            compute_muzzle_ray_dir(m2, rh->point, cand.dir);
                            cand.kick = wk2.base_kick;
                            cand.kickscale = wk2.kickscale;
                            cand.verticalscale = wk2.verticalscale;
                            cand.weapon = m2->weapon;
                            cand.weapon_class = wk2.weapon_class;
                            cand.is_shotgun = wk2.is_shotgun;
                            cand.shooter_dist = vec3_dist(rh->point, m2->origin);
                            cand.shooter_entnum = m2->entnum;
                            memcpy(cand.shooter_origin, m2->origin, sizeof cand.shooter_origin);
                            cand.shooter_origin_valid = 1;
                            cand.dir_valid = 1;
                            if (should_prefer_hit(&cand, d, best_rh, best_dist)) {
                                best_rh_storage = cand;
                                best_rh = &best_rh_storage;
                                best_rh_orig = rh;
                                best_dist = d;
                            }
                        } else if (should_prefer_hit(rh, d, best_rh, best_dist)) {
                            best_rh = rh;
                            best_rh_orig = rh;
                            best_dist = d;
                        }
                    }
                }
            }
            if (best_rh) {
                s->impact_valid = 1;
                s->impact_weapon = best_rh->weapon;
                s->impact_kickscale_valid = 1;
                s->impact_kickscale = best_rh->kickscale;
                s->impact_verticalscale_valid = 1;
                s->impact_verticalscale = best_rh->verticalscale;
                if (best_rh->radial) {
                    float dvec[3], vpre_c[3], vxy_len;
                    double falloff, eff_kick;
                    rd_mp_compute_blast_dir(origin, angles, best_rh->point, dvec);
                    falloff = (best_dist < 36.0f) ? 1.0 : (1.0 - (double)best_dist / (double)best_rh->radius);
                    if (falloff < 0.1)
                        falloff = 0.1;
                    eff_kick = best_rh->kick * falloff;
                    s->impact_radial = 1u;
                    s->impact_kick = (float)eff_kick;
                    memcpy(s->impact_point, best_rh->point, sizeof s->impact_point);
                    memcpy(s->impact_direction, dvec, sizeof s->impact_direction);
                    s->impact_delta_valid = 1;
                    for (i = 0; i < 3; ++i)
                        s->impact_delta[i] = dvec[i] * (float)(2.5 * eff_kick);
                    vpre_c[0] = v_pre[0];
                    vpre_c[1] = v_pre[1];
                    vpre_c[2] = v_pre[2];
                    vxy_len = sqrtf(vpre_c[0] * vpre_c[0] + vpre_c[1] * vpre_c[1]);
                    if (vxy_len > 600.0f) {
                        float sc = 600.0f / vxy_len;
                        vpre_c[0] *= sc;
                        vpre_c[1] *= sc;
                    }
                    if (vpre_c[2] > 400.0f) vpre_c[2] = 400.0f;
                    if (vpre_c[2] < -400.0f) vpre_c[2] = -400.0f;
                    for (i = 0; i < 3; ++i)
                        s->launch_velocity[i] = vpre_c[i] + s->impact_delta[i];
                    if (t->client_dismember_enabled && t->blast_radii_fn &&
                        (!invisible_objects || (invisible_objects[0] == 0u && invisible_objects[1] == 0u && invisible_objects[2] == 0u))) {
                        float radii[2] = {0.0f, 0.0f};
                        t->blast_radii_fn(t->blast_radii_ctx, best_rh->weapon, radii);
                        if (radii[0] > 0.0f || radii[1] > 0.0f) {
                            rd_death_event ev_open;
                            rd_corpse_geometry geom;
                            memset(&ev_open, 0, sizeof ev_open);
                            ev_open.version = RD_BRIDGE_VERSION;
                            ev_open.bytes = sizeof ev_open;
                            ev_open.kind = RD_EVENT_DEATH;
                            ev_open.key = s->key;
                            ev_open.rig = s->rig;
                            ev_open.clip = s->clip;
                            ev_open.scale = scale;
                            memcpy(ev_open.origin, origin, sizeof ev_open.origin);
                            memcpy(ev_open.angles, angles, sizeof ev_open.angles);
                            if (rd_runtime_opening_geometry(r, &ev_open, model_names, frame, &geom)) {
                                uint32_t cur_inv[3] = {0u, 0u, 0u}, new_inv[3] = {0u, 0u, 0u};
                                float gpts[5][3], gdirs[5][3];
                                int rmask = 0, nrem, k;
                                nrem = rd_mp_compute_blast_dismember(&geom, best_rh->point, radii[0], radii[1],
                                    NULL, NULL, cur_inv, new_inv, &rmask, gpts, gdirs);
                                if (nrem > 0) {
                                    for (k = 0; k < 3; ++k)
                                        s->client_invisible[k] |= new_inv[k];
                                    for (k = 0; k < 5; ++k) {
                                        if (rmask & (1 << k)) {
                                            s->limb_damage[k] = 100.0f;
                                            if (t->gib_fn)
                                                t->gib_fn(t->gib_ctx, gpts[k], gdirs[k], 3);
                                        }
                                    }
                                }
                            }
                        }
                    }
                } else {
                    int pellet_count = 1;
                    float hit_dir[3];
                    float sh_eye[3];
                    int has_sh_eye = 0;
                    if (best_rh->is_shotgun) {
                        uint32_t k;
                        int cnt = 0, dist_floor = 1;
                        float sdist = best_rh->shooter_dist;
                        for (k = 0; k < RD_MP_RECENT_HIT_CAP; ++k) {
                            const rd_mp_recent_hit *rh = &t->recent_hits[k];
                            float d0, d1, dmin;
                            if (!rh->valid || rh->radial)
                                continue;
                            if (best_rh->shooter_entnum > 0 && rh->shooter_entnum > 0 &&
                                rh->shooter_entnum != best_rh->shooter_entnum)
                                continue;
                            if (best_rh->shooter_entnum > 0 && rh->shooter_entnum <= 0 && !rh->is_shotgun)
                                continue;
                            if (rh->packet_seq != best_rh->packet_seq && fabs(rh->time - best_rh->time) > 0.05)
                                continue;
                            d0 = vec3_dist(rh->point, origin);
                            d1 = vec3_dist(rh->point, vcenter);
                            dmin = (d0 < d1) ? d0 : d1;
                            if (has_prev) {
                                float d2 = vec3_dist(rh->point, s->origin);
                                float d3 = vec3_dist(rh->point, prev_vcenter);
                                if (d2 < dmin) dmin = d2;
                                if (d3 < dmin) dmin = d3;
                            }
                            if ((rh->is_shotgun && dmin <= 80.0f) || (rh->is_flesh && dmin <= 88.0f))
                                ++cnt;
                        }
                        if (sdist > 0.0f) {
                            if (sdist <= 112.0f) dist_floor = 8;
                            else if (sdist <= 192.0f) dist_floor = 6;
                            else if (sdist <= 288.0f) dist_floor = 4;
                            else dist_floor = 2;
                        }
                        pellet_count = (cnt > dist_floor) ? cnt : dist_floor;
                        if (pellet_count > 10)
                            pellet_count = 10;
                    }
                    memcpy(hit_dir, best_rh->dir, sizeof hit_dir);
                    /* Hard invariant: a bullet fired by a tracked live or local shooter can
                     * never launch the victim back toward that shooter. */
                    if (best_rh->shooter_entnum > 0 && (uint32_t)best_rh->shooter_entnum < t->slot_capacity) {
                        const rd_mp_slot_state *sh = &t->slots[best_rh->shooter_entnum];
                        if (sh->active && !sh->has_actor && fabs(t->now - sh->last_seen_time) <= 0.35) {
                            sh_eye[0] = sh->origin[0];
                            sh_eye[1] = sh->origin[1];
                            sh_eye[2] = sh->origin[2] + 22.0f;
                            has_sh_eye = 1;
                        }
                    }
                    if (!has_sh_eye && best_rh->shooter_origin_valid) {
                        memcpy(sh_eye, best_rh->shooter_origin, sizeof sh_eye);
                        has_sh_eye = 1;
                    }
                    if (has_sh_eye) {
                        float adx = vcenter[0] - sh_eye[0];
                        float ady = vcenter[1] - sh_eye[1];
                        float adz = vcenter[2] - sh_eye[2];
                        float hlen = sqrtf(adx * adx + ady * ady);
                        if (hlen > 12.0f) {
                            float hdot = (adx * hit_dir[0] + ady * hit_dir[1]) / hlen;
                            if (hdot < 0.15f) {
                                float alen = sqrtf(adx * adx + ady * ady + adz * adz);
                                if (alen > 1.0f) {
                                    hit_dir[0] = adx / alen;
                                    hit_dir[1] = ady / alen;
                                    hit_dir[2] = adz / alen;
                                    if (hit_dir[2] > 0.15f) {
                                        float nh = sqrtf(hit_dir[0] * hit_dir[0] + hit_dir[1] * hit_dir[1]);
                                        if (nh > 1e-4f) {
                                            float sc = sqrtf(1.0f - 0.15f * 0.15f) / nh;
                                            hit_dir[0] *= sc;
                                            hit_dir[1] *= sc;
                                            hit_dir[2] = 0.15f;
                                        }
                                    }
                                }
                            }
                        }
                    }
                    s->impact_radial = 0u;
                    s->impact_kick = (float)best_rh->kick;
                    memcpy(s->impact_point, best_rh->point, sizeof s->impact_point);
                    memcpy(s->impact_direction, hit_dir, sizeof s->impact_direction);
                    s->impact_delta_valid = 1;
                    {
                        float dz_dir = (hit_dir[2] > 0.25f) ? (hit_dir[2] - 0.25f)
                            : ((hit_dir[2] < 0.0f) ? hit_dir[2] : 0.0f);
                        float vz_pre = clamp_gunshot_pre_vz(v_pre[2]);
                        float vxy_pre[2];
                        damp_incoming_gunshot_xy(v_pre, hit_dir, vxy_pre);
                        for (i = 0; i < 2; ++i) {
                            s->impact_delta[i] = best_rh->is_shotgun
                                ? hit_dir[i] * (float)(2.5 * RD_MP_BULLET_HORIZ_MULT * best_rh->kick * (double)pellet_count)
                                : hit_dir[i] * (float)(2.5 * RD_MP_BULLET_HORIZ_MULT * best_rh->kick);
                            s->launch_velocity[i] = vxy_pre[i] + s->impact_delta[i];
                        }
                        s->impact_delta[2] = dz_dir * (float)(2.5 * best_rh->kick);
                        s->launch_velocity[2] = vz_pre + s->impact_delta[2];
                    }
                    if (t->client_dismember_enabled &&
                        (!invisible_objects || (invisible_objects[0] == 0u && invisible_objects[1] == 0u && invisible_objects[2] == 0u))) {
                        int wc = best_rh->weapon_class;
                        rd_death_event ev_open;
                        rd_corpse_geometry geom;
                        if (wc == RD_MP_WCLASS_NONE && best_rh->is_shotgun)
                            wc = RD_MP_WCLASS_SHOTGUN;
                        memset(&ev_open, 0, sizeof ev_open);
                        ev_open.version = RD_BRIDGE_VERSION;
                        ev_open.bytes = sizeof ev_open;
                        ev_open.kind = RD_EVENT_DEATH;
                        ev_open.key = s->key;
                        ev_open.rig = s->rig;
                        ev_open.clip = s->clip;
                        ev_open.scale = scale;
                        memcpy(ev_open.origin, origin, sizeof ev_open.origin);
                        memcpy(ev_open.angles, angles, sizeof ev_open.angles);
                        if (rd_runtime_opening_geometry(r, &ev_open, model_names, frame, &geom)) {
                            float rstart[3], rend[3], nrm[3], frac = 2.0f;
                            unsigned int cap_idx = 0u, j;
                            int group = -1;
                            int traced;
                            for (j = 0; j < 3u; ++j) {
                                rstart[j] = best_rh->point[j] - hit_dir[j] * 24.0f;
                                rend[j] = best_rh->point[j] + hit_dir[j] * 32.0f;
                            }
                            traced = rd_corpse_trace(&geom, rstart, rend, 2.5f, &cap_idx, &frac, nrm);
                            if (traced) {
                                group = capsule_to_group(&geom.capsules[cap_idx]);
                            } else {
                                float best_d2 = 16.0f * 16.0f;
                                int best_group = -1;
                                for (j = 0; j < geom.count; ++j) {
                                    const rd_corpse_capsule *c = &geom.capsules[j];
                                    float ab[3], ap[3], ab2, tproj, closest[3], d2;
                                    int k;
                                    for (k = 0; k < 3; ++k) {
                                        ab[k] = c->last[k] - c->first[k];
                                        ap[k] = best_rh->point[k] - c->first[k];
                                    }
                                    ab2 = ab[0]*ab[0] + ab[1]*ab[1] + ab[2]*ab[2];
                                    tproj = (ab2 > 1e-6f) ? ((ap[0]*ab[0] + ap[1]*ab[1] + ap[2]*ab[2]) / ab2) : 0.0f;
                                    if (tproj < 0.0f) tproj = 0.0f;
                                    if (tproj > 1.0f) tproj = 1.0f;
                                    for (k = 0; k < 3; ++k)
                                        closest[k] = c->first[k] + tproj * ab[k];
                                    d2 = (best_rh->point[0]-closest[0])*(best_rh->point[0]-closest[0]) +
                                         (best_rh->point[1]-closest[1])*(best_rh->point[1]-closest[1]) +
                                         (best_rh->point[2]-closest[2])*(best_rh->point[2]-closest[2]);
                                    if (d2 < best_d2) {
                                        best_d2 = d2;
                                        best_group = capsule_to_group(c);
                                    }
                                }
                                group = best_group;
                            }
                            if (group < 0 && wc == RD_MP_WCLASS_SHOTGUN) {
                                uint32_t k;
                                for (k = 0u; k < RD_MP_RECENT_HIT_CAP && group < 0; ++k) {
                                    const rd_mp_recent_hit *rh = &t->recent_hits[k];
                                    const float *pdir;
                                    if (!rh->valid || rh->radial || rh == best_rh_orig)
                                        continue;
                                    if (rh->packet_seq != best_rh->packet_seq && fabs(rh->time - best_rh->time) > 0.05)
                                        continue;
                                    if (vec3_dist(rh->point, vcenter) > 96.0f && vec3_dist(rh->point, origin) > 96.0f)
                                        continue;
                                    pdir = (rh->dir_valid && rh->shooter_entnum != (int)slot_num) ? rh->dir : best_rh->dir;
                                    for (j = 0; j < 3u; ++j) {
                                        rstart[j] = rh->point[j] - pdir[j] * 24.0f;
                                        rend[j] = rh->point[j] + pdir[j] * 32.0f;
                                    }
                                    if (rd_corpse_trace(&geom, rstart, rend, 2.5f, &cap_idx, &frac, nrm)) {
                                        int pg = capsule_to_group(&geom.capsules[cap_idx]);
                                        if (pg >= 0)
                                            group = pg;
                                    }
                                }
                            }
                            if (group >= 0) {
                                int allow = 0;
                                if (group == 0) {
                                    allow = (wc == RD_MP_WCLASS_PISTOL || wc == RD_MP_WCLASS_SHOTGUN ||
                                             wc == RD_MP_WCLASS_TOMMYGUN || wc == RD_MP_WCLASS_HMG ||
                                             wc == RD_MP_WCLASS_SNIPER);
                                } else {
                                    allow = (wc == RD_MP_WCLASS_SHOTGUN || wc == RD_MP_WCLASS_HMG ||
                                             wc == RD_MP_WCLASS_SNIPER ||
                                             (wc == RD_MP_WCLASS_TOMMYGUN && best_rh->shooter_dist > 0.0f && best_rh->shooter_dist <= 220.0f));
                                }
                                if (allow) {
                                    uint32_t part = 0u, mask = 0u;
                                    geom_group_to_part_mask(&geom, group, &part, &mask);
                                    if (mask != 0u) {
                                        s->client_invisible[part] |= mask;
                                        s->limb_damage[group] = 100.0f;
                                        if (t->gib_fn)
                                            t->gib_fn(t->gib_ctx, best_rh->point, best_rh->dir, 4);
                                    }
                                }
                            }
                        }
                    }
                }
            } else if (stale_bodyque) {
                memset(s->launch_velocity, 0, sizeof s->launch_velocity);
            } else {
                const rd_mp_muzzle *best_m = NULL;
                double best_m_score = 1e30;
                float best_m_dist = 0.0f;
                uint32_t k;
                for (k = 0; k < RD_MP_MUZZLE_CAP; ++k) {
                    const rd_mp_muzzle *m = &t->muzzles[k];
                    double dx, dy, dz, dist2, dist, along, perp2, perp, max_perp, err, age, score;
                    if (!m->valid || m->entnum == (int)slot_num || t->now < m->time - 0.05 || t->now - m->time > 0.12)
                        continue;
                    dx = (double)vcenter[0] - m->origin[0];
                    dy = (double)vcenter[1] - m->origin[1];
                    dz = (double)vcenter[2] - m->origin[2];
                    dist2 = dx * dx + dy * dy + dz * dz;
                    if (m->is_melee && dist2 > 72.0 * 72.0)
                        continue;
                    along = dx * m->dir[0] + dy * m->dir[1] + dz * m->dir[2];
                    if (along < (m->is_melee ? 4.0 : 12.0))
                        continue;
                    dist = sqrt(dist2);
                    if (!m->is_melee && dist > 1.0 && (along / dist) < 0.96)
                        continue;
                    perp2 = dist2 - along * along;
                    if (perp2 < 0.0)
                        perp2 = 0.0;
                    perp = sqrt(perp2);
                    max_perp = 20.0 + 0.10 * (along > 0.0 ? along : 0.0);
                    if (perp > max_perp)
                        continue;
                    err = perp / (along + 32.0);
                    age = fabs(t->now - m->time);
                    score = err + age * 2.0;
                    if (!best_m || score < best_m_score) {
                        best_m = m;
                        best_m_score = score;
                        best_m_dist = (float)dist;
                    }
                }
                if (best_m) {
                    rd_mp_weapon_kick wk;
                    resolve_weapon_kick(t, best_m->weapon, best_m->silenced, 0, 18.0, &wk);
                    if (wk.base_kick > 0.0) {
                        int pellet_count = 1;
                        if (wk.is_shotgun && best_m_dist > 0.0f) {
                            if (best_m_dist <= 112.0f) pellet_count = 8;
                            else if (best_m_dist <= 192.0f) pellet_count = 6;
                            else if (best_m_dist <= 288.0f) pellet_count = 4;
                            else pellet_count = 2;
                        }
                        s->impact_valid = 1;
                        s->impact_weapon = best_m->weapon;
                        s->impact_kickscale_valid = 1;
                        s->impact_kickscale = wk.kickscale;
                        s->impact_verticalscale_valid = 1;
                        s->impact_verticalscale = wk.verticalscale;
                        s->impact_radial = 0u;
                        s->impact_kick = (float)wk.base_kick;
                        memcpy(s->impact_point, vcenter, sizeof s->impact_point);
                        memcpy(s->impact_direction, best_m->dir, sizeof s->impact_direction);
                        s->impact_delta_valid = 1;
                        {
                            float dz_dir = (best_m->dir[2] > 0.25f) ? (best_m->dir[2] - 0.25f)
                                : ((best_m->dir[2] < 0.0f) ? best_m->dir[2] : 0.0f);
                            float vz_pre = clamp_gunshot_pre_vz(v_pre[2]);
                            float vxy_pre[2];
                            damp_incoming_gunshot_xy(v_pre, best_m->dir, vxy_pre);
                            for (i = 0; i < 2; ++i) {
                                s->impact_delta[i] = wk.is_shotgun
                                    ? best_m->dir[i] * (float)(2.5 * RD_MP_BULLET_HORIZ_MULT * wk.base_kick * (double)pellet_count)
                                    : best_m->dir[i] * (float)(2.5 * RD_MP_BULLET_HORIZ_MULT * wk.base_kick);
                                s->launch_velocity[i] = vxy_pre[i] + s->impact_delta[i];
                            }
                            s->impact_delta[2] = dz_dir * (float)(2.5 * wk.base_kick);
                            s->launch_velocity[2] = vz_pre + s->impact_delta[2];
                        }
                    } else {
                        float vxy_pre[2];
                        clamp_gunshot_pre_xy(v_pre, vxy_pre);
                        s->launch_velocity[0] = vxy_pre[0];
                        s->launch_velocity[1] = vxy_pre[1];
                        s->launch_velocity[2] = clamp_gunshot_pre_vz(v_pre[2]);
                    }
                } else {
                    float vxy_pre[2];
                    clamp_gunshot_pre_xy(v_pre, vxy_pre);
                    s->launch_velocity[0] = vxy_pre[0];
                    s->launch_velocity[1] = vxy_pre[1];
                    s->launch_velocity[2] = clamp_gunshot_pre_vz(v_pre[2]);
                }
            }
            just_died = 1;
        }
    }

    /* Update velocity estimate from server tick interval before overwriting origin */
    if (s->active && !s->has_actor && !just_died && !in_death &&
        t->server_tick < s->prev_tick && (s->prev_tick - t->server_tick) <= 64u) {
        s->seen_this_frame = 1;
        return 0;
    }
    if (s->active && new_tick) {
        double dt = tick_sec;
        if (t->server_tick > s->prev_tick) {
            dt = tick_sec * (double)(t->server_tick - s->prev_tick);
            if (dt < 0.005)
                dt = 0.005;
            if (dt > 0.5)
                dt = 0.5;
        }
        obs_dt = dt;
        if (vec3_dist(origin, s->origin) < 256.0f && !s->has_actor) {
            for (i = 0; i < 3; ++i)
                s->velocity[i] = (float)((origin[i] - s->origin[i]) / dt);
        } else if (!s->has_actor) {
            memset(s->velocity, 0, sizeof s->velocity);
        }
        memcpy(s->prev_origin, s->origin, sizeof s->prev_origin);
        memcpy(s->prev_angles, s->angles, sizeof s->prev_angles);
        s->prev_frame = (just_died || claimed) ? frame : s->frame;
        s->prev_scale = s->scale;
    } else if (!s->active) {
        memcpy(s->prev_origin, origin, sizeof s->prev_origin);
        memcpy(s->prev_angles, angles, sizeof s->prev_angles);
        s->prev_frame = frame;
        s->prev_scale = scale;
        memset(s->velocity, 0, sizeof s->velocity);
        if (!just_died)
            memset(s->launch_velocity, 0, sizeof s->launch_velocity);
    }

    s->active = 1;
    s->seen_this_frame = 1;
    s->is_player = is_player;
    s->modelindex = modelindex;
    s->skinnum = skinnum;
    s->event_id = event_id;
    s->frame = frame;
    memcpy(s->origin, origin, sizeof s->origin);
    memcpy(s->angles, angles, sizeof s->angles);
    s->scale = scale;
    s->last_seen_time = t->now;
    s->last_sample_time = t->now;
    for (i = 0; i < 3; ++i) {
        s->invisible_objects[i] = (invisible_objects ? invisible_objects[i] : 0u) | s->client_invisible[i];
        snprintf(s->model_names[i], sizeof s->model_names[i], "%s", model_names[i]);
    }
    if (is_player && !in_death) {
        s->preframe_hold_frame = 0;
        s->preframe_hold_start = 0.0;
        s->has_alive_state = 1;
        s->alive_tick = t->server_tick;
        s->alive_skinnum = skinnum;
        memcpy(s->alive_origin, origin, sizeof s->alive_origin);
        memcpy(s->alive_angles, angles, sizeof s->alive_angles);
        memcpy(s->alive_velocity, s->velocity, sizeof s->alive_velocity);
        s->alive_scale = scale;
        s->alive_time = t->now;
        for (i = 0; i < 3; ++i)
            snprintf(s->alive_model_names[i], sizeof s->alive_model_names[i], "%s", model_names[i]);
    }

    if (s->has_actor && !is_player) {
        if (!s->sinking && new_tick) {
            uint32_t tick_delta = (s->prev_tick > 0u && t->server_tick > s->prev_tick)
                ? (t->server_tick - s->prev_tick) : 1u;
            double tick_dt = tick_sec * (double)tick_delta;
            uint32_t z_ticks = (s->last_z_tick > 0u && t->server_tick > s->last_z_tick)
                ? (t->server_tick - s->last_z_tick) : tick_delta;
            double z_dt = tick_sec * (double)z_ticks;
            if (z_dt < 0.005)
                z_dt = 0.005;
            if (origin[2] < s->last_z) {
                float step_drop = s->last_z - origin[2];
                double drop_dt = z_dt;
                int fresh_after_rest = (s->small_drop_count == 0 && (s->last_z_tick == 0u || z_dt > 0.85));
                double rate;
                int accel_reject;
                if (fresh_after_rest)
                    drop_dt = (tick_dt >= 0.05) ? tick_dt : 0.1;
                rate = (double)step_drop / drop_dt;
                accel_reject = (s->small_drop_count > 0 && rate > s->last_drop_rate * 1.45 + 3.0);
                if ((fresh_after_rest || z_dt <= 0.85) &&
                    step_drop >= 0.125f &&
                    step_drop <= 2.5f &&
                    rate <= 18.0 &&
                    !accel_reject) {
                    int eq_steps = (int)(drop_dt / 0.1 + 0.25);
                    if (eq_steps < 1)
                        eq_steps = 1;
                    if (eq_steps > 4)
                        eq_steps = 4;
                    if (s->small_drop_count == 0)
                        s->sink_base_z = s->last_z;
                    s->small_drop_count += (step_drop >= 0.25f * (float)eq_steps) ? eq_steps : 1;
                    s->small_drop_time += drop_dt;
                    s->last_drop_rate = rate;
                    if (s->small_drop_count >= 2 && s->small_drop_time >= 0.15) {
                        s->sinking = 1;
                        s->sink_base_z = render_z;
                    }
                } else {
                    s->small_drop_count = 0;
                    s->small_drop_time = 0.0;
                    s->last_drop_rate = 0.0;
                    s->start_z = origin[2];
                }
                s->last_z_time = t->now;
                s->last_z_tick = t->server_tick;
            } else if (origin[2] > s->last_z + 0.1f) {
                s->small_drop_count = 0;
                s->small_drop_time = 0.0;
                s->last_drop_rate = 0.0;
                s->last_z_time = t->now;
                s->last_z_tick = t->server_tick;
            }
            s->last_z = origin[2];
        }
        if (s->sinking) {
            double dz = (double)render_z - (double)s->sink_base_z;
            if (dz > 0.0)
                dz = 0.0;
            rd_runtime_set_visual_z_offset(r, &s->key, dz, 1);
        }
    }

    if (s->has_actor) {
        if (s->is_player && just_died)
            memcpy(s->death_origin, origin, sizeof s->death_origin);
        if (just_died) {
            memcpy(s->motion_origin, origin, sizeof s->motion_origin);
            if (!s->impact_valid || vec3_dist(origin, s->prev_origin) >= 256.0f) {
                /* Keep snapshot_velocity consistent with clamped launch_velocity when no impact matched. */
                for (i = 0; i < 3; ++i)
                    s->motion_prev_origin[i] = origin[i] - s->launch_velocity[i] * (float)tick_sec;
            } else {
                float scale_tick = (float)(tick_sec / obs_dt);
                for (i = 0; i < 3; ++i)
                    s->motion_prev_origin[i] = origin[i] - (origin[i] - s->prev_origin[i]) * scale_tick;
            }
            memcpy(s->motion_angles, angles, sizeof s->motion_angles);
            /* player_die() zeroes pitch/roll and snaps yaw via LookAtKiller() in 1 tick;
             * never turn that camera/facing snap into fake 31 rad/s initial limb spin. */
            memcpy(s->motion_prev_angles, angles, sizeof s->motion_prev_angles);
        } else {
            memcpy(s->motion_origin, s->locked_origin, sizeof s->motion_origin);
            memcpy(s->motion_prev_origin, s->locked_origin, sizeof s->motion_prev_origin);
            memcpy(s->motion_angles, s->locked_angles, sizeof s->motion_angles);
            memcpy(s->motion_prev_angles, s->locked_angles, sizeof s->motion_prev_angles);
            if (s->anim_tick == 0u ||
                (asset && clip && (!rd_runtime_clip_pose(asset, clip, s->anim_frame) ||
                                   !rd_runtime_clip_pose(asset, clip, s->anim_prev_frame)))) {
                s->anim_tick = (t->server_tick > 0u) ? t->server_tick : 1u;
                s->anim_frame = frame;
                s->anim_prev_frame = frame;
                s->anim_frame_time = t->now;
                s->anim_last_dt = 0.1;
                s->anim_period = 0.1;
                s->anim_avail_time = t->now;
                s->anim_end_time = t->now;
            } else if (frame != s->anim_frame) {
                double frame_dt = t->now - s->anim_frame_time;
                double period = 0.1;
                double start_t = t->now;
                if (tick_sec >= 0.095) {
                    period = tick_sec;
                } else if (frame_dt >= 0.01 && frame_dt < 0.09 &&
                           s->anim_last_dt >= 0.01 && s->anim_last_dt < 0.09) {
                    period = frame_dt;
                } else {
                    period = 0.1;
                }
                if (period < 0.01)
                    period = 0.01;
                if (period > 0.25)
                    period = 0.25;
                if (s->anim_end_time > start_t && (s->anim_end_time - start_t) <= 0.035 &&
                    fabs(period - s->anim_period) <= 0.02) {
                    start_t = s->anim_end_time;
                }
                s->anim_prev_frame = s->anim_frame;
                s->anim_frame = frame;
                s->anim_tick++;
                if (s->anim_tick == 0u)
                    s->anim_tick = 1u;
                s->anim_last_dt = (frame_dt > 0.001 && frame_dt < 2.0) ? frame_dt : 0.1;
                s->anim_frame_time = t->now;
                s->anim_period = period;
                s->anim_avail_time = t->now;
                s->anim_end_time = start_t + period;
            }
        }
        if (out_has_ragdoll)
            *out_has_ragdoll = 1;
        if (out_binding) {
            out_binding->key = s->key;
            out_binding->part = 0;
            out_binding->motion.valid = 1u;
            out_binding->motion.tick = (s->anim_tick > 0u) ? s->anim_tick : 1u;
            out_binding->motion.previous_tick = out_binding->motion.tick - 1u;
            out_binding->motion.frame = s->anim_frame;
            out_binding->motion.previous_frame = s->anim_prev_frame;
            memcpy(out_binding->motion.origin, s->motion_origin, sizeof out_binding->motion.origin);
            memcpy(out_binding->motion.previous_origin, s->motion_prev_origin, sizeof out_binding->motion.previous_origin);
            memcpy(out_binding->motion.angles, s->motion_angles, sizeof out_binding->motion.angles);
            memcpy(out_binding->motion.previous_angles, s->motion_prev_angles, sizeof out_binding->motion.previous_angles);
            out_binding->motion.scale = scale;
            out_binding->motion.previous_scale = scale;
        }
        if (out_event) {
            out_event->version = RD_BRIDGE_VERSION;
            out_event->bytes = sizeof *out_event;
            out_event->kind = RD_EVENT_DEATH;
            out_event->key = s->key;
            out_event->rig = s->rig;
            out_event->clip = s->clip;
            out_event->server_tick = s->impact_valid ? s->impact_death_tick : ((s->anim_tick > 0u) ? s->anim_tick : 1u);
            out_event->sequence = s->death_sequence ? s->death_sequence : 1u;
            for (i = 0; i < 3; ++i) {
                out_event->invisible_objects[i] = s->invisible_objects[i];
                out_event->origin[i] = s->motion_origin[i];
                out_event->angles[i] = s->motion_angles[i];
                out_event->velocity[i] = s->launch_velocity[i];
            }
            out_event->scale = scale;
            if (s->impact_valid) {
                out_event->impact_valid = 1u;
                memcpy(out_event->impact_point, s->impact_point, sizeof out_event->impact_point);
                memcpy(out_event->impact_direction, s->impact_direction, sizeof out_event->impact_direction);
                out_event->impact_kick = s->impact_kick;
                out_event->impact_delta_valid = (uint32_t)s->impact_delta_valid;
                memcpy(out_event->impact_delta, s->impact_delta, sizeof out_event->impact_delta);
                out_event->impact_kickscale_valid = (uint32_t)s->impact_kickscale_valid;
                out_event->impact_kickscale = s->impact_kickscale;
                out_event->impact_verticalscale_valid = (uint32_t)s->impact_verticalscale_valid;
                out_event->impact_verticalscale = s->impact_verticalscale;
                out_event->impact_radial = s->impact_radial;
            }
        }
    }

    if (!s->has_actor) {
        memset(s->client_invisible, 0, sizeof s->client_invisible);
        memset(s->limb_damage, 0, sizeof s->limb_damage);
    }

    s->prev_tick = t->server_tick;
    return 1;
}

void rd_mp_record_muzzle_ex(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3],
    int weapon, int silenced, int origin_is_eye, int is_melee, double now)
{
    rd_mp_muzzle *m;
    if (!t || !origin || !angles)
        return;
    m = &t->muzzles[t->muzzle_cursor % RD_MP_MUZZLE_CAP];
    t->muzzle_cursor++;
    m->valid = 1;
    m->entnum = entnum;
    m->weapon = weapon;
    m->silenced = silenced;
    m->origin_is_eye = origin_is_eye;
    m->is_melee = is_melee;
    m->melee_consumed = 0;
    m->packet_seq = t->packet_seq;
    memcpy(m->origin, origin, sizeof m->origin);
    if (!origin_is_eye)
        m->origin[2] += 22.0f;
    angle_forward(angles, m->dir);
    m->time = now;
}

void rd_mp_record_muzzle(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3],
    int weapon, int silenced, double now)
{
    rd_mp_record_muzzle_ex(t, entnum, origin, angles, weapon, silenced, 0, 0, now);
}

void rd_mp_refresh_muzzle(rd_mp_tracker *t, int entnum, const float origin[3], const float angles[3])
{
    uint32_t i;
    if (!t || !origin || !angles)
        return;
    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        rd_mp_muzzle *m = &t->muzzles[i];
        if (!m->valid || m->entnum != entnum || m->packet_seq != t->packet_seq)
            continue;
        memcpy(m->origin, origin, sizeof m->origin);
        if (!m->origin_is_eye)
            m->origin[2] += 22.0f;
        angle_forward(angles, m->dir);
    }
}

void rd_mp_refresh_muzzle_origin(rd_mp_tracker *t, int entnum, const float origin[3])
{
    uint32_t i;
    if (!t || !origin)
        return;
    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        rd_mp_muzzle *m = &t->muzzles[i];
        if (!m->valid || m->entnum != entnum || m->packet_seq != t->packet_seq)
            continue;
        memcpy(m->origin, origin, sizeof m->origin);
        if (!m->origin_is_eye)
            m->origin[2] += 22.0f;
    }
}

void rd_mp_invalidate_muzzle(rd_mp_tracker *t, int entnum)
{
    uint32_t i;
    if (!t)
        return;
    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        rd_mp_muzzle *m = &t->muzzles[i];
        if (m->valid && m->entnum == entnum && m->packet_seq == t->packet_seq)
            m->valid = 0;
    }
}

static int find_live_hit_slot(const rd_mp_tracker *t, const float pos[3], double now)
{
    uint32_t i;
    int best_slot = -1;
    float best_d = 1e30f, second_d = 1e30f;

    if (!t || !t->slots || !pos)
        return -1;

    for (i = 1u; i < t->slot_capacity; ++i) {
        const rd_mp_slot_state *s = &t->slots[i];
        float dt, d, cand;
        float vcenter[3], eorg[3], evcenter[3], norg[3], nvcenter[3];
        float next_dt = (float)rd_mp_tick_interval(t);
        if (!s->active || s->has_actor || fabs(now - s->last_seen_time) > 0.35)
            continue;
        dt = (float)(now - s->last_seen_time);
        if (dt < 0.0f) dt = 0.0f;
        if (dt > 0.15f) dt = 0.15f;
        vcenter[0] = s->origin[0];
        vcenter[1] = s->origin[1];
        vcenter[2] = s->origin[2] + 18.0f;
        eorg[0] = s->origin[0] + s->velocity[0] * dt;
        eorg[1] = s->origin[1] + s->velocity[1] * dt;
        eorg[2] = s->origin[2] + s->velocity[2] * dt;
        evcenter[0] = eorg[0];
        evcenter[1] = eorg[1];
        evcenter[2] = eorg[2] + 18.0f;
        norg[0] = s->origin[0] + s->velocity[0] * next_dt;
        norg[1] = s->origin[1] + s->velocity[1] * next_dt;
        norg[2] = s->origin[2] + s->velocity[2] * next_dt;
        nvcenter[0] = norg[0];
        nvcenter[1] = norg[1];
        nvcenter[2] = norg[2] + 18.0f;

        d = vec3_dist(pos, s->origin);
        cand = vec3_dist(pos, vcenter); if (cand < d) d = cand;
        cand = vec3_dist(pos, eorg); if (cand < d) d = cand;
        cand = vec3_dist(pos, evcenter); if (cand < d) d = cand;
        cand = vec3_dist(pos, norg); if (cand < d) d = cand;
        cand = vec3_dist(pos, nvcenter); if (cand < d) d = cand;

        if (d < best_d) {
            second_d = best_d;
            best_d = d;
            best_slot = (int)i;
        } else if (d < second_d) {
            second_d = d;
        }
    }

    if (best_slot > 0 && best_d <= 40.0f && (second_d > 40.0f || best_d + 16.0f <= second_d))
        return best_slot;
    return -1;
}

static void compute_muzzle_ray_dir(const rd_mp_muzzle *m, const float pos[3], float ray_dir[3])
{
    float dx = pos[0] - m->origin[0];
    float dy = pos[1] - m->origin[1];
    float dz = pos[2] - m->origin[2];
    float len = sqrtf(dx * dx + dy * dy + dz * dz);
    float along = dx * m->dir[0] + dy * m->dir[1] + dz * m->dir[2];

    if (len > 1.0f && along >= 12.0f) {
        float dot, min_dot = (along >= 24.0f) ? 0.65f : 0.75f;
        ray_dir[0] = dx / len;
        ray_dir[1] = dy / len;
        ray_dir[2] = dz / len;
        dot = ray_dir[0] * m->dir[0] + ray_dir[1] * m->dir[1] + ray_dir[2] * m->dir[2];
        if (dot < min_dot)
            memcpy(ray_dir, m->dir, 3u * sizeof(float));
    } else {
        memcpy(ray_dir, m->dir, 3u * sizeof(float));
    }

    if ((m->origin_is_eye || m->weapon > RD_MP_WEAPON_NPC_BASE) && ray_dir[2] > m->dir[2]) {
        float h2 = ray_dir[0] * ray_dir[0] + ray_dir[1] * ray_dir[1];
        float target_z = m->dir[2];
        float target_h = (target_z * target_z < 1.0f) ? sqrtf(1.0f - target_z * target_z) : 0.0f;
        if (h2 > 1e-8f) {
            float hscale = target_h / sqrtf(h2);
            ray_dir[0] *= hscale;
            ray_dir[1] *= hscale;
            ray_dir[2] = target_z;
        } else {
            memcpy(ray_dir, m->dir, 3u * sizeof(float));
        }
    }
}

static const rd_mp_muzzle *match_muzzle_for_impact_ex(const rd_mp_tracker *t, const float pos[3],
    const float *impact_normal, uint32_t packet_seq, int has_packet_seq, double now, int exclude_entnum)
{
    const rd_mp_muzzle *best_same = NULL, *best_any = NULL, *best_overshoot = NULL, *best_wide = NULL;
    double best_same_err = 1e30, best_any_err = 1e30, best_over_err = 1e30, best_wide_err = 1e30;
    float nlen = 0.0f;
    uint32_t i;

    if (impact_normal)
        nlen = sqrtf(impact_normal[0] * impact_normal[0] + impact_normal[1] * impact_normal[1] + impact_normal[2] * impact_normal[2]);

    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        const rd_mp_muzzle *m = &t->muzzles[i];
        double dx, dy, dz, dist2, along, perp2, perp, max_perp, err, min_along;
        int is_overshoot = 0;
        if (!m->valid || fabs(now - m->time) > 0.22)
            continue;
        if (exclude_entnum > 0 && m->entnum == exclude_entnum)
            continue;
        /* A front-facing impact surface/blood normal opposes the incoming bullet direction;
         * reject a shooter behind the struck face firing in the same direction as the outward normal. */
        if (nlen > 0.5f && !m->is_melee) {
            double ndot = ((double)m->dir[0] * impact_normal[0] +
                           (double)m->dir[1] * impact_normal[1] +
                           (double)m->dir[2] * impact_normal[2]) / (double)nlen;
            if (ndot > 0.45)
                continue;
        }
        dx = (double)pos[0] - m->origin[0];
        dy = (double)pos[1] - m->origin[1];
        dz = (double)pos[2] - m->origin[2];
        dist2 = dx * dx + dy * dy + dz * dz;
        along = dx * m->dir[0] + dy * m->dir[1] + dz * m->dir[2];
        min_along = m->is_melee ? 4.0 : 12.0;
        if (along < min_along) {
            /* Only local client predicted-eye muzzles can overshoot slightly past a point-blank target. */
            if (!m->origin_is_eye || m->is_melee || along < -16.0)
                continue;
            is_overshoot = 1;
        }
        perp2 = dist2 - along * along;
        if (perp2 < 0.0)
            perp2 = 0.0;
        perp = sqrt(perp2);
        if (is_overshoot) {
            if (perp > 20.0)
                continue;
            err = perp / 32.0;
            if (!best_overshoot || err < best_over_err) {
                best_over_err = err;
                best_overshoot = m;
            }
            continue;
        }
        /* Reject a shoulder-to-shoulder teammate firing forward past an adjacent victim (off-axis at <20u). */
        if (!m->is_melee && along < 20.0 && perp > 6.0 && (perp / along) > 0.55)
            continue;
        err = perp / (along + 32.0);
        max_perp = 40.0 + 0.28 * along;
        if (perp <= max_perp) {
            if (has_packet_seq && m->packet_seq == packet_seq) {
                if (!best_same || err < best_same_err) {
                    best_same_err = err;
                    best_same = m;
                }
            }
            if (!best_any || err < best_any_err) {
                best_any_err = err;
                best_any = m;
            }
        } else if (has_packet_seq && m->packet_seq == packet_seq && !m->is_melee) {
            double wide_perp = 72.0 + 0.45 * along;
            if (dist2 <= 96.0 * 96.0 || perp <= wide_perp) {
                if (!best_wide || err < best_wide_err) {
                    best_wide_err = err;
                    best_wide = m;
                }
            }
        }
    }
    if (best_same)
        return best_same;
    if (best_any)
        return best_any;
    if (best_overshoot)
        return best_overshoot;
    return best_wide;
}

static rd_mp_slot_state *find_slot_by_key(rd_mp_tracker *t, const rd_entity_key *key)
{
    uint32_t i;
    if (!t || !key || !t->slots)
        return NULL;
    for (i = 0u; i < t->slot_capacity; ++i) {
        if (t->slots[i].active && t->slots[i].has_actor && rd_key_equal(&t->slots[i].key, key))
            return &t->slots[i];
    }
    return NULL;
}

static rd_mp_ext_corpse *find_ext_corpse_by_key(rd_mp_tracker *t, const rd_entity_key *key)
{
    int i;
    if (!t || !key)
        return NULL;
    for (i = 0; i < RD_MP_EXT_CAP; ++i) {
        if (t->ext_corpses[i].active && rd_key_equal(&t->ext_corpses[i].key, key))
            return &t->ext_corpses[i];
    }
    return NULL;
}

int rd_mp_bullet_dismember_geometry(
    rd_mp_tracker *t,
    rd_runtime *r,
    const rd_entity_key *key,
    const rd_corpse_geometry *geom,
    unsigned int cap_idx,
    const float hit_point[3],
    const float ray_dir[3],
    int weapon_class,
    uint32_t io_client_invisible[3],
    float io_limb_damage[5])
{
    const rd_corpse_capsule *c;
    int group;
    float dmg = 15.0f;
    uint32_t part = 0u, mask = 0u;

    if (!t || !r || !key || !geom || !hit_point || !io_client_invisible || !io_limb_damage || cap_idx >= geom->count)
        return 0;
    c = geom->capsules + cap_idx;
    group = capsule_to_group(c);
    if (group < 0 || group >= 5)
        return 0;

    switch (weapon_class) {
    case RD_MP_WCLASS_SNIPER: dmg = 40.0f; break;
    case RD_MP_WCLASS_HMG: dmg = 35.0f; break;
    case RD_MP_WCLASS_SHOTGUN: dmg = 18.0f; break;
    case RD_MP_WCLASS_TOMMYGUN: dmg = 16.0f; break;
    case RD_MP_WCLASS_PISTOL: dmg = 15.0f; break;
    case RD_MP_WCLASS_MELEE:
    case RD_MP_WCLASS_FLAME:
        dmg = 0.0f;
        break;
    default: dmg = 16.0f; break;
    }
    if (dmg <= 0.0f)
        return 0;

    io_limb_damage[group] += dmg;
    if (io_limb_damage[group] < 30.0f)
        return 0;

    geom_group_to_part_mask(geom, group, &part, &mask);
    if (mask == 0u || (io_client_invisible[part] & mask) == mask)
        return 0;
    io_client_invisible[part] |= mask;
    {
        rd_mp_slot_state *slot = find_slot_by_key(t, key);
        uint32_t eff[3];
        int k;
        for (k = 0; k < 3; ++k) {
            if (slot)
                slot->invisible_objects[k] |= io_client_invisible[k];
            eff[k] = (slot ? slot->invisible_objects[k] : 0u) | io_client_invisible[k];
        }
        rd_runtime_visibility(r, key, eff);
    }
    if (t->gib_fn) {
        float gdir[3] = {0.0f, 0.0f, 1.0f};
        if (ray_dir) {
            gdir[0] = -ray_dir[0];
            gdir[1] = -ray_dir[1];
            gdir[2] = -ray_dir[2] + 0.35f;
        }
        t->gib_fn(t->gib_ctx, hit_point, gdir, 4);
    }
    return 1;
}

static void maybe_bullet_dismember_actor(rd_mp_tracker *t, rd_runtime *r, const rd_entity_key *key,
    const rd_corpse_geometry *geom, unsigned int cap_idx, const float hit_point[3],
    const float ray_dir[3], int weapon_class)
{
    rd_mp_slot_state *s;
    rd_mp_ext_corpse *ec;
    if (!t || !t->client_dismember_enabled || !r || !key || !geom)
        return;
    s = find_slot_by_key(t, key);
    if (s) {
        rd_mp_bullet_dismember_geometry(t, r, key, geom, cap_idx, hit_point, ray_dir, weapon_class,
            s->client_invisible, s->limb_damage);
        return;
    }
    ec = find_ext_corpse_by_key(t, key);
    if (ec) {
        rd_mp_bullet_dismember_geometry(t, r, key, geom, cap_idx, hit_point, ray_dir, weapon_class,
            ec->invisible_objects, ec->limb_damage);
    }
}

int rd_mp_bullet_impact_ex(rd_mp_tracker *t, rd_runtime *r, int te_type, const float pos[3], const float dir[3],
    int has_dir, double fallback_kick, uint32_t packet_seq, int has_packet_seq, double now)
{
    rd_entity_key keys[256];
    uint32_t count, i, best_slot = UINT32_MAX;
    unsigned int best_cap = 0u;
    rd_corpse_geometry best_geom;
    float ray_start[3], ray_end[3], ray_dir[3] = {0, 0, 1};
    float best_frac = 2.0f, hit_point[3] = {0};
    rd_mp_muzzle *best_muzzle;
    rd_mp_weapon_kick wk;
    double horiz_kick, vert_kick;
    int dir_valid = 0;
    int victim_hint;

    if (!t || !r || !pos || fallback_kick < 0.0)
        return 0;
    memset(&best_geom, 0, sizeof best_geom);

    /* Only exclude the nearest live player as victim_hint for flesh impacts (TE_BLOOD=2, TE_BLOOD_POOL=43,
     * or directionless blood hits). For wall/floor bullet impacts (TE_GUNSHOT/TE_GUNSHOT_VISIBLE/TE_SHOTGUN/
     * TE_BLUEHYPERBLASTER), a player standing right over a fallen corpse shooting it IS the closest live slot
     * to the floor impact point and must NEVER exclude their own muzzle! */
    victim_hint = (te_type == 2 || te_type == 43 || !has_dir) ? find_live_hit_slot(t, pos, now) : -1;
    best_muzzle = (rd_mp_muzzle *)match_muzzle_for_impact_ex(t, pos,
        (has_dir && dir && te_type != 52) ? dir : NULL,
        packet_seq, has_packet_seq, now, victim_hint);
    if (best_muzzle) {
        float dx = pos[0] - best_muzzle->origin[0];
        float dy = pos[1] - best_muzzle->origin[1];
        float dz = pos[2] - best_muzzle->origin[2];
        float along = dx * best_muzzle->dir[0] + dy * best_muzzle->dir[1] + dz * best_muzzle->dir[2];
        compute_muzzle_ray_dir(best_muzzle, pos, ray_dir);
        dir_valid = 1;
        if (along >= 24.0f) {
            for (i = 0; i < 3; ++i) {
                ray_start[i] = best_muzzle->origin[i];
                ray_end[i] = pos[i] + ray_dir[i] * 16.0f;
            }
        } else {
            for (i = 0; i < 3; ++i) {
                ray_start[i] = pos[i] - ray_dir[i] * 32.0f;
                ray_end[i] = pos[i] + ray_dir[i] * 24.0f;
            }
        }
    }
    if (!best_muzzle) {
        float dlen = 0.0f;
        /* Only TE_IMPACT_CONCUSSION (52, melee / Crash kick without MZ) carries an authoritative outward normal;
         * unmatched TE_GUNSHOT/TE_BLOOD_POOL/TE_BLOOD must never kick corpses along wall normals or fake +X rays. */
        if (te_type == 52 && has_dir && dir)
            dlen = sqrtf(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        if (dlen > 0.01f) {
            dir_valid = 1;
            for (i = 0; i < 3; ++i) {
                ray_dir[i] = -dir[i] / dlen;
                ray_start[i] = pos[i] - ray_dir[i] * 128.0f;
                ray_end[i] = pos[i] + ray_dir[i] * 16.0f;
            }
        } else {
            dir_valid = 0;
            ray_dir[0] = 0.0f; ray_dir[1] = 0.0f; ray_dir[2] = 0.0f;
        }
    }

    resolve_weapon_kick(t,
        best_muzzle ? best_muzzle->weapon : RD_MP_WEAPON_NONE,
        best_muzzle ? best_muzzle->silenced : 0,
        te_type, fallback_kick, &wk);
    if (wk.base_kick <= 0.0)
        return 0;

    if (best_muzzle && best_muzzle->is_melee)
        best_muzzle->melee_consumed = 1;

    {
        rd_mp_recent_hit *rh = &t->recent_hits[t->hit_cursor++ % RD_MP_RECENT_HIT_CAP];
        rh->valid = 1;
        memcpy(rh->point, pos, sizeof rh->point);
        memcpy(rh->dir, ray_dir, sizeof rh->dir);
        rh->kick = wk.base_kick;
        rh->kickscale = wk.kickscale;
        rh->verticalscale = wk.verticalscale;
        rh->radius = 0.0f;
        rh->radial = 0u;
        rh->weapon = best_muzzle ? best_muzzle->weapon : RD_MP_WEAPON_NONE;
        rh->weapon_class = wk.weapon_class;
        rh->is_shotgun = wk.is_shotgun;
        rh->is_flesh = wk.is_flesh || !has_dir;
        rh->shooter_dist = best_muzzle ? vec3_dist(pos, best_muzzle->origin) : -1.0f;
        rh->packet_seq = packet_seq;
        rh->time = now;
        rh->shooter_entnum = best_muzzle ? best_muzzle->entnum : -1;
        rh->shooter_origin_valid = best_muzzle ? 1 : 0;
        if (best_muzzle)
            memcpy(rh->shooter_origin, best_muzzle->origin, sizeof rh->shooter_origin);
        else
            memset(rh->shooter_origin, 0, sizeof rh->shooter_origin);
        rh->dir_valid = dir_valid;
        rh->te_type = te_type;
        rh->fallback_kick = fallback_kick;
    }

    horiz_kick = wk.base_kick * (double)wk.kickscale;
    vert_kick = wk.base_kick * (double)wk.verticalscale;
    if (!dir_valid || !(horiz_kick > 0.0 || vert_kick != 0.0))
        return 0;

    count = rd_runtime_keys(r, keys, 256);
    for (i = 0; i < count; ++i) {
        rd_corpse_geometry geom;
        float f, normal[3];
        unsigned int cap_idx;
        if (!rd_runtime_corpse_geometry(r, &keys[i], &geom))
            continue;
        if (rd_corpse_trace(&geom, ray_start, ray_end, 0, &cap_idx, &f, normal) && f < best_frac) {
            best_frac = f;
            best_slot = i;
            best_cap = cap_idx;
            best_geom = geom;
        }
    }

    if (best_slot == UINT32_MAX && !has_dir && best_muzzle) {
        float ray_end2[3];
        for (i = 0; i < 3; ++i)
            ray_end2[i] = pos[i] + ray_dir[i] * 96.0f;
        for (i = 0; i < count; ++i) {
            rd_corpse_geometry geom;
            float f, normal[3];
            unsigned int cap_idx;
            if (!rd_runtime_corpse_geometry(r, &keys[i], &geom))
                continue;
            if (rd_corpse_trace(&geom, ray_start, ray_end2, 0, &cap_idx, &f, normal) && f < best_frac) {
                best_frac = f;
                best_slot = i;
                best_cap = cap_idx;
                best_geom = geom;
            }
        }
        if (best_slot != UINT32_MAX) {
            for (i = 0; i < 3; ++i)
                hit_point[i] = ray_start[i] + best_frac * (ray_end2[i] - ray_start[i]);
            maybe_bullet_dismember_actor(t, r, &keys[best_slot], &best_geom, best_cap, hit_point, ray_dir, wk.weapon_class);
            return rd_runtime_weapon_hit(r, &keys[best_slot], hit_point, ray_dir, horiz_kick, vert_kick, 0);
        }
    }

    if (best_slot == UINT32_MAX && !best_muzzle && dir_valid) {
        float best_center = 48.0f;
        for (i = 0; i < count; ++i) {
            rd_corpse_geometry geom;
            float d;
            if (!rd_runtime_corpse_geometry(r, &keys[i], &geom))
                continue;
            d = vec3_dist(pos, geom.center);
            if (d < best_center) {
                best_center = d;
                best_slot = i;
            }
        }
        if (best_slot != UINT32_MAX) {
            return rd_runtime_weapon_hit(r, &keys[best_slot], pos, ray_dir, horiz_kick, vert_kick, 0);
        }
        return 0;
    }

    if (best_slot == UINT32_MAX)
        return 0;

    for (i = 0; i < 3; ++i)
        hit_point[i] = ray_start[i] + best_frac * (ray_end[i] - ray_start[i]);
    maybe_bullet_dismember_actor(t, r, &keys[best_slot], &best_geom, best_cap, hit_point, ray_dir, wk.weapon_class);
    return rd_runtime_weapon_hit(r, &keys[best_slot], hit_point, ray_dir, horiz_kick, vert_kick, 0);
}

int rd_mp_bullet_impact(rd_mp_tracker *t, rd_runtime *r, const float pos[3], const float dir[3],
    int has_dir, double kick, double now)
{
    return rd_mp_bullet_impact_ex(t, r, 0, pos, dir, has_dir, kick, t ? t->packet_seq : 0u, 0, now);
}

void rd_mp_queue_bullet_impact(rd_mp_tracker *t, int te_type, const float pos[3], const float dir[3],
    int has_dir, double fallback_kick, double now)
{
    rd_mp_pending_impact *p;
    if (!t || !pos)
        return;
    if (t->pending_impact_count >= RD_MP_PENDING_IMPACT_CAP)
        return;
    p = &t->pending_impacts[t->pending_impact_count++];
    p->te_type = te_type;
    memcpy(p->pos, pos, sizeof p->pos);
    if (has_dir && dir)
        memcpy(p->dir, dir, sizeof p->dir);
    else
        memset(p->dir, 0, sizeof p->dir);
    p->has_dir = has_dir;
    p->fallback_kick = fallback_kick;
    p->time = now;
    p->packet_seq = t->packet_seq;
}

int rd_mp_flush_impacts(rd_mp_tracker *t, rd_runtime *r, double now)
{
    uint32_t i, cur_seq;
    int hits = 0;
    if (!t || !r)
        return 0;
    cur_seq = t->packet_seq;
    for (i = 0; i < t->pending_impact_count; ++i) {
        const rd_mp_pending_impact *p = &t->pending_impacts[i];
        hits += rd_mp_bullet_impact_ex(t, r, p->te_type, p->pos, p->dir, p->has_dir,
            p->fallback_kick, p->packet_seq, 1, p->time > 0.0 ? p->time : now);
    }
    t->pending_impact_count = 0;

    /* Melee corpse swing: blackjack/crowbar swings against moved ragdoll corpses may miss the server's stale entity bbox and emit no TE_IMPACT_CONCUSSION. */
    for (i = 0; i < RD_MP_MUZZLE_CAP; ++i) {
        rd_mp_muzzle *m = &t->muzzles[i];
        rd_entity_key keys[256];
        uint32_t count, j, best_slot = UINT32_MAX;
        float ray_end[3], best_frac = 2.0f, hit_point[3] = {0};
        rd_mp_weapon_kick wk;
        double horiz_kick, vert_kick;
        if (!m->valid || !m->is_melee || m->melee_consumed || m->packet_seq != cur_seq)
            continue;
        m->melee_consumed = 1;
        resolve_weapon_kick(t, m->weapon, m->silenced, 0, 2.0, &wk);
        horiz_kick = wk.base_kick * (double)wk.kickscale;
        vert_kick = wk.base_kick * (double)wk.verticalscale;
        if (!(horiz_kick > 0.0 || vert_kick != 0.0))
            continue;
        for (j = 0; j < 3; ++j)
            ray_end[j] = m->origin[j] + m->dir[j] * 56.0f;
        count = rd_runtime_keys(r, keys, 256);
        for (j = 0; j < count; ++j) {
            rd_corpse_geometry geom;
            float f, normal[3];
            unsigned int cap_idx;
            if (!rd_runtime_corpse_geometry(r, &keys[j], &geom))
                continue;
            if (rd_corpse_trace(&geom, m->origin, ray_end, 0, &cap_idx, &f, normal) && f < best_frac) {
                best_frac = f;
                best_slot = j;
            }
        }
        if (best_slot != UINT32_MAX) {
            for (j = 0; j < 3; ++j)
                hit_point[j] = m->origin[j] + best_frac * (ray_end[j] - m->origin[j]);
            if (rd_runtime_weapon_hit(r, &keys[best_slot], hit_point, m->dir, horiz_kick, vert_kick, 0))
                ++hits;
        }
    }

    t->packet_seq++;
    if (t->packet_seq == 0u)
        t->packet_seq = 1u;
    return hits;
}

int rd_mp_explosion_ex(rd_mp_tracker *t, rd_runtime *r, int weapon, const float pos[3], float radius,
    double base_kick, rd_mp_los_fn los_fn, void *los_ctx, double now)
{
    rd_entity_key keys[256];
    uint32_t count, i;
    int hits = 0;
    rd_mp_weapon_kick wk;

    if (!t || !r || !pos || radius <= 0.0f || base_kick <= 0.0)
        return 0;

    resolve_weapon_kick(t, weapon, 0, 0, base_kick, &wk);
    if (wk.base_kick <= 0.0)
        return 0;

    count = rd_runtime_keys(r, keys, 256);
    {
        float radii[2] = {0.0f, 0.0f};
        int have_radii = 0;
        if (t->client_dismember_enabled && t->blast_radii_fn) {
            t->blast_radii_fn(t->blast_radii_ctx, weapon, radii);
            have_radii = (radii[0] > 0.0f || radii[1] > 0.0f);
        }
        for (i = 0; i < count; ++i) {
            rd_corpse_geometry geom;
            float dir[3], dist;
            double falloff, points, horiz_kick, vert_kick;
            if (!rd_runtime_corpse_geometry(r, &keys[i], &geom))
                continue;
            dist = vec3_dist(geom.center, pos);
            if (dist > radius)
                continue;
            if (los_fn && !los_fn(los_ctx, pos, geom.center))
                continue;
            if (have_radii) {
                rd_mp_slot_state *s = find_slot_by_key(t, &keys[i]);
                rd_mp_ext_corpse *ec = s ? NULL : find_ext_corpse_by_key(t, &keys[i]);
                uint32_t *target_inv = s ? s->client_invisible : (ec ? ec->invisible_objects : NULL);
                if (target_inv && (!s || !s->sinking)) {
                    uint32_t cur_inv[3], new_inv[3];
                    float gpts[5][3], gdirs[5][3];
                    int rmask = 0, nrem, k;
                    for (k = 0; k < 3; ++k)
                        cur_inv[k] = (s ? s->invisible_objects[k] : 0u) | target_inv[k];
                    nrem = rd_mp_compute_blast_dismember(&geom, pos, radii[0], radii[1], los_fn, los_ctx,
                        cur_inv, new_inv, &rmask, gpts, gdirs);
                    if (nrem > 0) {
                        uint32_t eff[3];
                        for (k = 0; k < 3; ++k) {
                            target_inv[k] |= (new_inv[k] & ~cur_inv[k]);
                            if (s)
                                s->invisible_objects[k] |= target_inv[k];
                            eff[k] = (s ? s->invisible_objects[k] : 0u) | target_inv[k];
                        }
                        rd_runtime_visibility(r, &keys[i], eff);
                        if (t->gib_fn) {
                            for (k = 0; k < 5; ++k) {
                                if (rmask & (1 << k))
                                    t->gib_fn(t->gib_ctx, gpts[k], gdirs[k], 3);
                            }
                        }
                    }
                }
            }
            rd_mp_compute_blast_dir(geom.center, NULL, pos, dir);
            falloff = (dist < 36.0f) ? 1.0 : (1.0 - (double)dist / (double)radius);
            if (falloff < 0.1)
                falloff = 0.1;
            points = wk.base_kick * falloff;
            horiz_kick = points * (double)wk.kickscale;
            vert_kick = points * (double)wk.verticalscale;
            if ((horiz_kick > 0.0 || vert_kick != 0.0) &&
                rd_runtime_weapon_hit(r, &keys[i], geom.center, dir, horiz_kick, vert_kick, 1))
                ++hits;
        }
    }

    {
        rd_mp_recent_hit *rh = &t->recent_hits[t->hit_cursor++ % RD_MP_RECENT_HIT_CAP];
        rh->valid = 1;
        memcpy(rh->point, pos, sizeof rh->point);
        rh->dir[0] = 0.0f; rh->dir[1] = 0.0f; rh->dir[2] = 1.0f;
        rh->kick = wk.base_kick;
        rh->kickscale = wk.kickscale;
        rh->verticalscale = wk.verticalscale;
        rh->radius = radius;
        rh->radial = 1u;
        rh->weapon = weapon;
        rh->weapon_class = wk.weapon_class;
        rh->is_shotgun = 0;
        rh->is_flesh = 1;
        rh->shooter_dist = -1.0f;
        rh->packet_seq = t->packet_seq;
        rh->time = now;
        rh->shooter_entnum = -1;
        rh->dir_valid = 1;
        rh->te_type = 0;
        rh->fallback_kick = wk.base_kick;
    }
    return hits;
}

int rd_mp_explosion(rd_mp_tracker *t, rd_runtime *r, const float pos[3], float radius,
    double kick, rd_mp_los_fn los_fn, void *los_ctx, double now)
{
    return rd_mp_explosion_ex(t, r, RD_MP_WEAPON_NONE, pos, radius, kick, los_fn, los_ctx, now);
}
