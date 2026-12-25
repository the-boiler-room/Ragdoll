/* Enumerate loaded CM halfspaces per model via cmodel.c without fixed limits. */
#include "rd_engine_world.h"
#include "rd_numeric.h"
#include <stdint.h>
#include <float.h>
#include <stdlib.h>
#include <string.h>

static rd_world_enum_brushes_fn g_world_enum_brushes;

void rd_engine_world_set_enum(rd_world_enum_brushes_fn fn)
{
    g_world_enum_brushes = fn;
}

typedef struct {
    int count_only;
    uint32_t mask;
    double scale;
    const rd_brush_proxy_options *options;
    rd_convex *storage;
    uint32_t capacity;
    uint32_t count;
    rd_engine_world_stats *stats;
} rd_world_enum_ctx_t;

static int rd_world_brush_cb(int contents, const double *planes, unsigned int side_count, void *user)
{
    rd_world_enum_ctx_t *ctx = (rd_world_enum_ctx_t *)user;
    rd_convex *shape;
    rd_brush_proxy_stats proxy;
    uint32_t j;

    if (!((uint32_t)contents & ctx->mask))
        return 1;
    if (ctx->count_only) {
        ++ctx->count;
        return 1;
    }
    if (ctx->count >= ctx->capacity)
        return 0;
    shape = ctx->storage + ctx->count;
    if (!rd_brush_proxy(planes, side_count, 1e-6 / ctx->scale, ctx->options, shape, &proxy)) {
        memset(shape, 0, sizeof *shape);
        return 1;
    }
    ctx->stats->input_planes += proxy.input_planes;
    ctx->stats->collision_planes += shape->plane_count;
    if (proxy.input_planes > ctx->stats->max_input_planes)
        ctx->stats->max_input_planes = proxy.input_planes;
    if (proxy.selected_planes < proxy.input_planes)
        ++ctx->stats->reduced_brushes;
    if (proxy.error_bound > 1e-6 / ctx->scale)
        ++ctx->stats->approximated_brushes;
    ctx->stats->budget_limited += proxy.budget_limited;
    if (proxy.error_bound > ctx->stats->max_error_units)
        ctx->stats->max_error_units = proxy.error_bound;
    for (j = 0; j < 3; ++j)
        shape->origin[j] *= ctx->scale;
    for (j = 0; j < shape->point_count * 3; ++j)
        shape->points[j] *= ctx->scale;
    for (j = 0; j < shape->plane_count; ++j)
        shape->planes[4 * j + 3] *= ctx->scale;
    ++ctx->count;
    return 1;
}

static int model_shapes(unsigned int model, double scale, int clip_brushes, const rd_brush_proxy_options *options,
    rd_convex **storage, uint32_t *count, rd_engine_world_stats *stats)
{
    rd_world_enum_ctx_t ctx;

    if (stats)
        memset(stats, 0, sizeof *stats);
    if (!options || !stats || !storage || !count || *storage || !(scale > 0 && scale <= DBL_MAX))
        return 0;
    *count = 0;

    memset(&ctx, 0, sizeof ctx);
    ctx.count_only = 1;
    ctx.mask = 3u | (clip_brushes ? 0x30000u : 0u);
    ctx.scale = scale;
    ctx.options = options;
    ctx.stats = stats;

    if (!g_world_enum_brushes || !g_world_enum_brushes(model, rd_world_brush_cb, &ctx))
        return 0;
    if (!ctx.count)
        return 1;

    *storage = (rd_convex *)calloc(ctx.count, sizeof **storage);
    if (!*storage)
        return 0;

    ctx.count_only = 0;
    ctx.storage = *storage;
    ctx.capacity = ctx.count;
    ctx.count = 0;
    if (!g_world_enum_brushes || !g_world_enum_brushes(model, rd_world_brush_cb, &ctx))
        return 0;

    *count = ctx.count;
    return 1;
}

int rd_engine_model_shapes(unsigned int model, double scale, int clip_brushes, const rd_brush_proxy_options *options,
    rd_convex **storage, uint32_t *count, rd_engine_world_stats *stats)
{
    unsigned int saved = rd_numeric_begin();
    int result = model_shapes(model, scale, clip_brushes, options, storage, count, stats);
    rd_numeric_end(saved);
    return result;
}

int rd_engine_world_build(rd_runtime *runtime, double scale, int clip_brushes, rd_convex **storage, uint32_t *count)
{
    const rd_brush_proxy_options options = {32, 1};
    rd_engine_world_stats stats;
    return rd_engine_world_build_proxy(runtime, scale, clip_brushes, &options, storage, count, &stats);
}

int rd_engine_world_build_proxy(rd_runtime *runtime, double scale, int clip_brushes,
    const rd_brush_proxy_options *options, rd_convex **storage, uint32_t *count, rd_engine_world_stats *stats)
{
    unsigned int saved = rd_numeric_begin();
    uint32_t i;
    int result;

    result = runtime && model_shapes(0, scale, clip_brushes, options, storage, count, stats) && *count > 0;
    if (result) {
        for (i = 0; i < *count; ++i) {
            if (!rd_runtime_add_convex(runtime, *storage + i)) {
                result = 0;
                break;
            }
        }
    }
    rd_numeric_end(saved);
    return result;
}
