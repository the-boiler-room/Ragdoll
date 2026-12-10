/* Optional collision adapter: closed convex brush planes to ODE-style data. */
#ifndef KP_RD_BRUSH_H
#define KP_RD_BRUSH_H

#define RD_BRUSH_MAX_PLANES 64
#define RD_BRUSH_MAX_POINTS 128
#define RD_BRUSH_POLYGON_WORDS 512

typedef struct rd_convex_s {
    double origin[3];
    double planes[RD_BRUSH_MAX_PLANES*4];
    double points[RD_BRUSH_MAX_POINTS*3];
    unsigned int polygons[RD_BRUSH_POLYGON_WORDS];
    unsigned int plane_count,point_count,polygon_words;
} rd_convex;

/* Input halfspaces are normal dot point <= distance, four doubles per plane.
 * Input coordinates and tolerance use the same units. The output is centered
 * at origin; caller places the convex geometry there. Data remains caller-owned.
 * Rejects open, empty, degenerate, nonfinite, and over-capacity results. Returns
 * zero and clears out on failure. This does not change original BSP storage. */
int rd_brush_convex(const double *planes,unsigned int count,double tolerance,rd_convex *out);

typedef struct {
    unsigned int max_planes; /* Generated shape budget, not a map-input limit. */
    double max_error;        /* Requested conservative error in input units. */
} rd_brush_proxy_options;
typedef struct {
    unsigned int input_planes,selected_planes,budget_limited;
    double plane_error,error_bound;
} rd_brush_proxy_stats;

/* Consider every original halfspace, choosing a conservative outer proxy when
 * necessary. Each output constraint is an unchanged input constraint. A valid
 * interior point and a radial distance bound are required. The budget may make
 * max_error unattainable; return that measured error and budget_limited rather
 * than claiming the target was achieved. Incoming count has no private cap. */
int rd_brush_proxy(const double *planes,unsigned int count,double tolerance,
    const rd_brush_proxy_options *,rd_convex *,rd_brush_proxy_stats *);

#endif
