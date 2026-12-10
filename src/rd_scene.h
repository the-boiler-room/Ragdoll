#ifndef KP_RD_SCENE_H
#define KP_RD_SCENE_H
#include "rd_bridge.h"
#include <stddef.h>

/* Enabled-path stable sort; moves the complete legacy bytes with their key.
 * The disabled engine path keeps its original CRT qsort call. */
int rd_scene_sort(void *entities,size_t count,size_t stride,rd_scene_binding *bindings,
    int (*compare)(const void *,const void *));
#endif
