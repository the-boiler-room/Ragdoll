/* Test profiles only. Record the original and final draw vertices in the same
 * entity-local space. The paired rows share the renderer's actual lerp and
 * entity transform, including the original MDX root interpolation. */
#ifndef KP_RD_SEATED_MOTION_PROBE_H
#define KP_RD_SEATED_MOTION_PROBE_H

typedef struct {
    uint32_t scene, slot, clip, part, vertices, replaced;
    int32_t frame, old_frame;
    float time, fraction, origin[3], angles[3], scale, root_offset[3];
} rd_seated_draw_header;

typedef char rd_seated_draw_header_size[(sizeof(rd_seated_draw_header) == 80) ? 1 : -1];

static int draw_probe_finished;
static uint32_t draw_probe_scenes[3];
static unsigned int draw_probe_rows[3];
static float draw_probe_original[RD_RUNTIME_MAX_VERTICES][3];

static int draw_probe_begin(const rd_scene_binding *binding, const rd_runtime_sample *sample,
    const rd_death_event *event, const char *const names[3], const char *name,
    uint32_t count, float (*points)[4])
{
    unsigned int i;
#if defined(KP_RAGDOLL_PUNK_MOTION_PROBE)
    const char prefix[] = "models/actors/punk/";
    int first = 426, last = 438;
    int selected_clip = event->rig == RD_RIG_THUG && event->clip == 4;
    (void)names;
#elif defined(KP_RAGDOLL_WHORE_MOTION_PROBE)
    const char prefix[] = "models/actors/whore/";
    const rd_runtime_asset *asset = rd_runtime_find_model_tuple(runtime,&binding->key,event->rig,names);
    const rd_runtime_clip *clip = asset ? rd_runtime_asset_clip(asset,event->clip) : NULL;
    int selected_clip = event->rig == RD_RIG_FEMALE && clip;
    int first = clip ? (int)clip->first_frame : 0;
    int last = clip ? (int)clip->last_frame : 0;
#else
    const char prefix[] = "models/actors/bum_sit/";
    int first = event->clip == 1 ? 205 : 221;
    int last = event->clip == 1 ? 220 : 237;
    int selected_clip = event->clip == 1 || event->clip == 3;
    (void)names;
#endif
    if (draw_probe_finished || strncmp(name, prefix, sizeof prefix - 1) ||
        !selected_clip || binding->part >= 3 ||
        !count || count > RD_RUNTIME_MAX_VERTICES ||
        sample->frame < first || sample->frame > last ||
        draw_probe_scenes[binding->part] == scene_serial || draw_probe_rows[binding->part] >= 160)
        return 0;
    for (i = 0; i < count; ++i)
        memcpy(draw_probe_original[i], points[i], sizeof draw_probe_original[i]);
    return 1;
}

static void draw_probe_write(const rd_scene_binding *binding, const rd_runtime_sample *sample,
    const rd_death_event *event, uint32_t count, float (*points)[4], int replaced)
{
    rd_seated_draw_header header;
    unsigned int i;
#if defined(KP_RAGDOLL_PUNK_MOTION_PROBE)
    FILE *file = fopen("rd-punk-motion.bin", "ab");
#elif defined(KP_RAGDOLL_WHORE_MOTION_PROBE)
    FILE *file = fopen("rd-whore-motion.bin", "ab");
#else
    FILE *file = fopen("rd-seated-motion.bin", "ab");
#endif
    int written;
    if (!file) {
        draw_probe_finished = 1;
        kp_engine_printf("RD_DRAW_PROBE_WRITE_FAILED\n");
        return;
    }
    memset(&header, 0, sizeof header);
    header.scene = scene_serial;
    header.slot = binding->key.slot;
    header.clip = event->clip;
    header.part = binding->part;
    header.vertices = count;
    header.replaced = replaced != 0;
    header.frame = sample->frame;
    header.old_frame = sample->old_frame;
    header.time = (float)scene_time;
    header.fraction = (float)sample->fraction;
    header.scale = (float)sample->transform.scale;
    for (i = 0; i < 3; ++i) {
        header.origin[i] = (float)sample->transform.origin[i];
        header.angles[i] = (float)sample->transform.angles[i];
        header.root_offset[i] = (float)sample->pose_origin_offset[i];
    }
    written = fwrite(&header, sizeof header, 1, file) == 1 &&
        fwrite(draw_probe_original, sizeof draw_probe_original[0], count, file) == count;
    for (i = 0; written && i < count; ++i)
        written = fwrite(points[i], sizeof draw_probe_original[0], 1, file) == 1;
    if (fclose(file) != 0) written = 0;
    if (!written) {
        draw_probe_finished = 1;
        kp_engine_printf("RD_DRAW_PROBE_WRITE_FAILED\n");
        return;
    }
    draw_probe_scenes[binding->part] = scene_serial;
    ++draw_probe_rows[binding->part];
}
#endif
