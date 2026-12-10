#ifndef KP_RD_RENDERER_BRIDGE_H
#define KP_RD_RENDERER_BRIDGE_H
#include "rd_bridge.h"

enum {
    RD_LIGHT_ORIGIN_NONE=0,
    RD_LIGHT_ORIGIN_MOVED=1,
    RD_LIGHT_ORIGIN_STOCK=2
};
/* The base prefix remains compatible with existing version 9 providers. */
typedef struct {
    rd_render_services base;
    int (*LightingOrigin)(const rd_scene_binding *,const void *entity,float origin[3]);
} rd_render_lighting_services;

/* Local renderer helper. No pointer is retained by the caller. */
int rd_renderer_binding(const void *entity,rd_scene_binding *out);
void rd_renderer_begin_alias(void);
int rd_renderer_capture_pending(const void *entity,const char *name);
void rd_renderer_capture_culled_mdx(void *entity,const char *name,const void *mdx,float back_lerp);
int rd_renderer_process_mesh(const void *entity,const char *name,const void *mdx,
    uint32_t bytes,uint32_t vertices,float (*points)[4]);
const float (*rd_renderer_normals(const void *entity))[3];
int rd_renderer_world_bounds(const void *entity,float bounds[8][3]);
/* Shared actor lighting sample across all three mesh parts. Returns RD_LIGHT_ORIGIN_*. */
int rd_renderer_lighting_origin(const void *entity,float origin[3]);
int rd_renderer_light_sources(const void *entity,const float origin[3],rd_light_sources *);
int rd_renderer_normal(unsigned int vertex,float normal[3]);
float rd_renderer_shadedot(unsigned int vertex,const float normals[162][3],const float *dots,float fallback);
float rd_renderer_shadedot_vector(unsigned int vertex,const float shade_vector[3],float fallback);
const rd_renderer_api *KP_RagdollRendererAPI(uint32_t version,uint32_t bytes);
#endif
