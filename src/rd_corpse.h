#ifndef KP_RD_CORPSE_H
#define KP_RD_CORPSE_H
#define RD_CORPSE_MAX_BODIES 32
/* Game units. Surviving physical bodies only; the game owns damage rules. */
typedef struct {
    float first[3],last[3],radius;
    unsigned int body,part,subobject;
} rd_corpse_capsule;
typedef struct {
    unsigned int count;
    rd_corpse_capsule capsules[RD_CORPSE_MAX_BODIES];
    float minimum[3],maximum[3],center[3];
} rd_corpse_geometry;
/* Finite ray segment; fraction in [0,1], with a world-space normal. */
int rd_corpse_trace(const rd_corpse_geometry *,const float start[3],const float end[3],
    float expansion,unsigned int *capsule,float *fraction,float normal[3]);
float rd_corpse_distance(const rd_corpse_geometry *,const float point[3],float closest[3]);
#endif
