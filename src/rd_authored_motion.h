#ifndef KP_RD_AUTHORED_MOTION_H
#define KP_RD_AUTHORED_MOTION_H
#include <stdint.h>

/* Borrowed SDK ai_move commands. Entries and distance arrays must remain alive
 * for the engine/runtime lifetime. Generated original-derived data stays local. */
typedef struct rd_authored_clip_s {
    uint32_t rig,clip,frames;
    const double *distances;
} rd_authored_clip;

extern const rd_authored_clip rd_canonical_authored_clips[];
extern const uint32_t rd_canonical_authored_clip_count;
#endif
