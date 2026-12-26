#ifndef KP_RD_ENGINE_WORLD_H
#define KP_RD_ENGINE_WORLD_H
#include "rd_runtime.h"

typedef int (*rd_world_enum_brushes_fn)(unsigned int model,
    int (*cb)(int contents, const double *planes4, unsigned int side_count, void *user),
    void *user);
void rd_engine_world_set_enum(rd_world_enum_brushes_fn fn);
/* Caller destroys the runtime before freeing the returned convex storage,
 * including on failure after a partially constructed world. */
/* Both PLAYERCLIP (0x10000) and MONSTERCLIP (0x20000) are optional. Solid
 * and window contents always collide, including brushes with mixed contents. */
int rd_engine_world_build(rd_runtime *,double metres_per_unit,int clip_brushes,rd_convex **storage,uint32_t *count);
typedef struct {
    uint32_t reduced_brushes,approximated_brushes,budget_limited,max_input_planes;
    uint64_t input_planes,collision_planes;
    double max_error_units;
} rd_engine_world_stats;
int rd_engine_world_build_proxy(rd_runtime *,double metres_per_unit,int clip_brushes,
    const rd_brush_proxy_options *,rd_convex **storage,uint32_t *count,rd_engine_world_stats *);
/* Model-local geometry, including inline models. Empty filtered models are
 * valid and return zero shapes. The caller owns storage and keeps it alive
 * while any physics geometry borrows it. No incoming plane limit is added. */
int rd_engine_model_shapes(unsigned int model,double metres_per_unit,int clip_brushes,
    const rd_brush_proxy_options *,rd_convex **storage,uint32_t *count,rd_engine_world_stats *);
/* Fast deterministic 64-bit FNV-1a fingerprint of model 0 collision brushes
 * (without building convex hulls). Returns 0 if the world is unavailable. */
uint64_t rd_engine_world_fingerprint(int clip_brushes);
#endif
