#include "rd_runtime.h"
#include "rd_renderer_bridge.h"
#include <float.h>
#include <math.h>
#include <limits.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

#ifdef RD_TRACKING_DIAGNOSTICS
static int diagnostic_hierarchical_reference;
static int diagnostic_scaled_stops;
static unsigned long diagnostic_scaled_stop_bodies;
static double diagnostic_stop_multiplier=1;
int rd_runtime_diagnostic_scaled_stops(int enabled)
{
    if(enabled!=0&&enabled!=1)return 0;diagnostic_scaled_stops=enabled;
    diagnostic_scaled_stop_bodies=0;diagnostic_stop_multiplier=1;return 1;
}
int rd_runtime_diagnostic_scaled_stop_stats(unsigned long *bodies,double *multiplier)
{
    if(!bodies||!multiplier)return 0;
    *bodies=diagnostic_scaled_stop_bodies;*multiplier=diagnostic_stop_multiplier;return 1;
}
static void diagnostic_scale_stop_rig(rd_physics_rig *rig,double scale)
{
    unsigned int i;if(!diagnostic_scaled_stops)return;
    diagnostic_stop_multiplier=scale*scale;
    for(i=1;i<rig->body_count;++i){
        rig->bodies[i].joint.limit_stiffness*=diagnostic_stop_multiplier;
        ++diagnostic_scaled_stop_bodies;
    }
}
static unsigned long diagnostic_hierarchy_calls;
static double diagnostic_hierarchy_gap;
int rd_runtime_diagnostic_reference_path(int enabled)
{
    if(enabled!=0&&enabled!=1)return 0;
    diagnostic_hierarchical_reference=enabled;
    diagnostic_hierarchy_calls=0;diagnostic_hierarchy_gap=0;return 1;
}
int rd_runtime_diagnostic_reference_stats(unsigned long *calls,double *gap)
{
    if(!calls||!gap)return 0;
    *calls=diagnostic_hierarchy_calls;*gap=diagnostic_hierarchy_gap;return 1;
}
#endif

enum { RD_MOTION_QUEUE_CAPACITY=32, RD_ALT_HEAD_MAX_VERTICES=768 }; /* More than the snapshots in a catch-up even at 40+ Hz. */
typedef struct {
    rd_snapshot_motion motion;
    double end, duration, available;
} rd_scheduled_motion;

typedef struct rd_runtime_actor_s {
    rd_entity_key key;
    const rd_runtime_asset *asset;
    uint32_t parts,scene,birth_scene,cache_scene,death_sequence,retained,hidden[3];
    rd_runtime_sample sample;
    const void *models[3];
    rd_physics_actor *body;
    int frozen;
    uint32_t fault;
    rd_physics_body_stats frozen_stats[RD_SKIN_MAX_BODIES];
    rd_physics_initial initial[RD_SKIN_MAX_BODIES];
    rd_skin_pose bind[RD_SKIN_MAX_BODIES],previous[RD_SKIN_MAX_BODIES],current[RD_SKIN_MAX_BODIES];
    rd_skin_pose removed_relative[RD_SKIN_MAX_BODIES];
    unsigned int removed_parent[RD_SKIN_MAX_BODIES];
    double bind_vertices[RD_RUNTIME_MAX_VERTICES][3];
    double vertices[RD_RUNTIME_MAX_VERTICES][3],normals[RD_RUNTIME_MAX_VERTICES][3];
    rd_snapshot_motion motion,previous_motion;
    rd_scheduled_motion motion_queue[RD_MOTION_QUEUE_CAPACITY];
    unsigned int motion_queue_head,motion_queue_count;
    rd_snapshot_motion dormant_motion;double dormant_motion_end,dormant_motion_duration;int dormant_motion_valid,frozen_tracking;
    double motion_end,motion_duration,previous_motion_end,previous_motion_duration,held_time,impact_offset[3],impact_velocity[3];
    uint32_t snapped_motion_tick;
    int motion_valid,previous_motion_valid,birth_from_living_pose,birth_published;
    const double *authored_distances;
    int carrier_only;
    double authored_scale,authored_origin[2],birth_root_velocity[2];
#ifdef RD_TRACKING_DIAGNOSTICS
    unsigned int authored_gaps;
#endif
    rd_physics_dormant *dormant;
    rd_physics_tuning gravity;
    uint32_t clip;
    double animation_age,death_age,frozen_at,wake_until;
    int waking,pending_wake,free_vertical,free_horizontal,free_ragdoll,rigid_sleep_synced;
    int cached_anim_valid;
    double cached_anim_time,cached_anim_fraction,cached_anim_impact[3];
    rd_skin_pose cached_anim_poses[RD_SKIN_MAX_BODIES];
    rd_model_transform cached_anim_transform;
    const rd_snapshot_motion *cached_anim_motion;
    int alt_head,alt_head_weights_ready;
    char alt_head_name[128];
    uint32_t alt_head_vertices,alt_head_bytes,alt_head_frame_size,alt_head_frames_offset;
    double alt_head_bind[RD_ALT_HEAD_MAX_VERTICES][3];
    double alt_head_verts[RD_ALT_HEAD_MAX_VERTICES][3],alt_head_norms[RD_ALT_HEAD_MAX_VERTICES][3];
    double alt_head_weights[RD_ALT_HEAD_MAX_VERTICES][RD_SKIN_MAX_BODIES];
    double visual_z_offset;
    int sinking;
} rd_runtime_actor;
struct rd_runtime_mover_s {
    struct rd_runtime_mover_s *next;
    rd_physics_mover *body;
    rd_skin_pose first,last;
    double first_time,last_time;
    rd_skin_pose previous_first,previous_last;
    double previous_first_time,previous_last_time;
    int previous_valid;
};
enum { RD_FADE_INLINE_CAPACITY=128 };
typedef struct rd_runtime_fade_s {
    struct rd_runtime_fade_s *next;
    char model[64];unsigned int first,last;
    double start,duration,impulse_away,impulse_vertical;
    int has_fade,has_impulse;
} rd_runtime_fade;
typedef struct rd_owned_asset_s {
    struct rd_owned_asset_s *next;
    rd_runtime_asset asset;
    rd_skin_pose *poses;
    double *weights;
    uint32_t *faces;
    uint32_t *normal_groups;
    uint32_t *vertex_objects;
    uint32_t *face_parts;
    uint32_t *face_objects;
    rd_runtime_region *regions;
    rd_runtime_damage_region *damage_regions;
} rd_owned_asset;
struct rd_runtime_s {
    const rd_runtime_asset *asset;
    struct {uint32_t rig;const rd_runtime_asset *asset;} assets[RD_RUNTIME_MAX_ASSETS];
    unsigned int asset_count;
    rd_owned_asset *owned_assets;
    rd_physics_world *world;
    rd_clock clock;
    double fraction;
    uint32_t scene;
    int failed;
    rd_physics_tuning tuning;
    rd_runtime_fade fades[RD_FADE_INLINE_CAPACITY];
    unsigned int fade_count;
    rd_runtime_fade *extra_fades;
    double impulse_gain,impulse_maximum,rolling_friction,impact_scale,bullet_impact_scale,blast_impact_scale,blast_z_to_xy;
    double impulse_vertical,wake_time,wake_speed,tick_seconds;
    uint32_t epoch,last_shot,shot_count;
    struct {rd_shot_event event;uint32_t scene;} shots[RD_SHOT_CAPACITY];
    rd_runtime_impulse_stats impulses;
    rd_runtime_fault_stats faults;
    rd_runtime_actor *actors[RD_RUNTIME_MAX_ACTORS];
    rd_runtime_mover *movers;
    unsigned int last_frame_steps;
    unsigned int last_frame_substeps;
    int last_frame_skipped;
};
static int finite_value(double v){return v==v && v>=-DBL_MAX && v<=DBL_MAX;}
static int animation_sample(const rd_runtime *,rd_runtime_actor *,double,rd_skin_pose *,rd_model_transform *,double *,const rd_snapshot_motion **);
static int authored_advance(rd_runtime_actor *,const rd_snapshot_motion *,double,const rd_snapshot_motion *,double);
static int wake_dormant(rd_runtime *,rd_runtime_actor *);
static rd_physics_rig actor_rig(const rd_runtime *,const rd_runtime_actor *);
static int dormant_proxy(rd_runtime *,rd_runtime_actor *,const rd_physics_initial *);
static double actor_rolling(const rd_runtime *,const rd_runtime_actor *);
static double make_impulse(const rd_runtime *,const rd_runtime_actor *,double,double,const double *,int,double *,double *);
static rd_runtime_actor *lookup(const rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a;if(!r||!rd_key_valid(key))return NULL;
    a=r->actors[key->slot];return a&&rd_key_equal(&a->key,key)?a:NULL;
}
static rd_runtime_actor *find(const rd_runtime *r,const rd_entity_key *key)
{rd_runtime_actor *a=lookup(r,key);return a&&!a->fault?a:NULL;}
static const rd_runtime_part *part_for(const rd_runtime_asset *asset,uint32_t slot)
{
    unsigned int i;for(i=0;i<3;++i)if(asset->parts[i].slot==slot)return asset->parts+i;
    return NULL;
}
static uint32_t all_bodies(const rd_runtime_asset *asset)
{return asset->bodies==32?UINT32_MAX:(UINT32_C(1)<<asset->bodies)-1;}
static int visible_vertex(const rd_runtime_asset *asset,const uint32_t hidden[3],unsigned int vertex)
{
    unsigned int i;for(i=0;i<3;++i){const rd_runtime_part *p=asset->parts+i;
        if(vertex>=p->first_vertex&&vertex-p->first_vertex<p->vertices)
            return (asset->vertex_objects[vertex]&~hidden[p->slot])!=0;
    }
    return 0;
}
static int visibility_state(const rd_runtime_asset *asset,const uint32_t hidden[3],uint32_t *retained,uint32_t *needed)
{
    unsigned int i,j;uint32_t mask=all_bodies(asset),parts=0;
    if(!hidden)return 0;
    for(i=0;i<3;++i)if(hidden[i]>255)return 0;
    for(i=0;i<asset->region_count;++i){const rd_runtime_region *region=asset->regions+i;
        if((hidden[region->slot]&region->hidden_objects)==region->hidden_objects)mask&=~region->body_mask;
    }
    for(i=0;i<3;++i){const rd_runtime_part *p=asset->parts+i;
        for(j=0;j<p->vertices;++j)if(visible_vertex(asset,hidden,p->first_vertex+j)){parts|=1u<<p->slot;break;}
    }
    if(!parts)return 0;*retained=mask;*needed=parts;return 1;
}
const rd_runtime_clip *rd_runtime_asset_clip(const rd_runtime_asset *asset,uint32_t id)
{
    unsigned int i;if(!asset||!asset->clips||!asset->clip_count||asset->clip_count>asset->frames)return NULL;
    for(i=0;i<asset->clip_count;++i)if(asset->clips[i].id==id)return asset->clips+i;return NULL;
}
const rd_skin_pose *rd_runtime_asset_pose(const rd_runtime_asset *asset,int frame)
{
    uint32_t index;if(!asset||!asset->poses||frame<0||(unsigned int)frame>=asset->frames)return NULL;
    index=asset->pose_indices?asset->pose_indices[frame]:(uint32_t)frame;
    if(asset->pose_indices&&index>=asset->pose_count)return NULL;
    return asset->poses+index*asset->bodies;
}
const rd_skin_pose *rd_runtime_clip_pose(const rd_runtime_asset *asset,const rd_runtime_clip *clip,int frame)
{
    const rd_skin_pose *base=rd_runtime_asset_pose(asset,frame);
    unsigned int i;
    if(!base||!clip||!clip->pose_overrides)return base;
    for(i=0;i<clip->pose_override_count&&clip->pose_overrides[i].frame<=(unsigned int)frame;++i)
        if(clip->pose_overrides[i].frame==(unsigned int)frame)return clip->pose_overrides[i].poses;
    return base;
}
const rd_runtime_clip *rd_runtime_capture_clip(const rd_runtime_asset *asset,const rd_death_event *event,
    const rd_snapshot_motion *motion,int frame)
{
    const rd_runtime_clip *clip=event?rd_runtime_asset_clip(asset,event->clip):NULL;
    if(!clip)return NULL;
    if(frame>=(int)clip->first_frame&&frame<=(int)clip->last_frame)return clip;
    /* The death event can arrive while the SDK is still displaying a living
     * frame. Only the matching death-tick snapshot can start from that pose. */
    if(motion&&motion->valid&&motion->tick==event->server_tick&&motion->frame==frame&&
       rd_runtime_clip_pose(asset,clip,frame))return clip;
    return NULL;
}
static int valid_asset(const rd_runtime_asset *asset)
{
    unsigned int i,j,covered=0,slots=0;uint32_t region_bodies=0,region_objects[3]={0,0,0};
    if(!asset || !asset->vertices || asset->vertices>RD_RUNTIME_MAX_VERTICES ||
       !asset->bodies || asset->bodies>RD_SKIN_MAX_BODIES || !asset->rig ||
       asset->rig->body_count!=asset->bodies || !asset->poses || !asset->weights ||
       !asset->faces || !asset->normal_groups || !finite_value(asset->metres_per_unit) ||
       asset->metres_per_unit<=0 || !asset->frames || asset->frames>4096 ||
       !asset->triangles || asset->triangles>4096||
       !asset->clips||!asset->clip_count||asset->clip_count>asset->frames||
       !asset->regions||!asset->region_count||asset->region_count>asset->bodies||
       !asset->vertex_objects||!asset->face_parts||!asset->face_objects||
       (asset->pose_indices&&(!asset->pose_count||asset->pose_count>asset->frames))||
       (!asset->pose_indices&&asset->pose_count))return 0;
    if(asset->pose_indices)for(i=0;i<asset->frames;++i)
        if(asset->pose_indices[i]!=UINT32_MAX&&asset->pose_indices[i]>=asset->pose_count)return 0;
    for(i=0;i<asset->clip_count;++i){const rd_runtime_clip *clip=asset->clips+i;
        if(!clip->id||clip->first_frame>clip->last_frame||clip->last_frame>=asset->frames||
           clip->track.frames!=clip->last_frame-clip->first_frame+1||clip->track.bodies!=asset->bodies||
           !clip->track.rotations||!finite_value(clip->track.seconds_per_frame)||clip->track.seconds_per_frame<=0||
           clip->pose_override_count>asset->frames||(!clip->pose_override_count)!=(!clip->pose_overrides))return 0;
        for(j=0;j<i;++j)if(asset->clips[j].id==clip->id)return 0;
        for(j=clip->first_frame;j<=clip->last_frame;++j)if(!rd_runtime_asset_pose(asset,(int)j))return 0;
        if(clip->authored_distances)for(j=0;j<clip->track.frames;++j)
            if(!finite_value(clip->authored_distances[j]))return 0;
        for(j=0;j<clip->pose_override_count;++j){
            const rd_runtime_pose_override *row=clip->pose_overrides+j;
            unsigned int body;rd_skin_pose checked;
            if(!row->poses||row->frame>=asset->frames||!rd_runtime_asset_pose(asset,(int)row->frame)||
               (j&&row->frame<=clip->pose_overrides[j-1].frame))return 0;
            for(body=0;body<asset->bodies;++body)
                if(!rd_pose_interpolate(row->poses+body,row->poses+body,0,&checked))return 0;
        }
    }
    for(i=0;i<3;++i){const rd_runtime_part *p=asset->parts+i;
        if(!p->name||p->slot>=3||(slots&(1u<<p->slot))||!p->vertices||
           p->first_vertex>=asset->vertices||p->vertices>asset->vertices-p->first_vertex)return 0;
        for(j=0;j<i;++j)if(p->first_vertex<asset->parts[j].first_vertex+asset->parts[j].vertices&&
            asset->parts[j].first_vertex<p->first_vertex+p->vertices)return 0;
        covered+=p->vertices;slots|=1u<<p->slot;
    }
    if(covered!=asset->vertices||slots!=7)return 0;
    if(asset->damage_regions)for(i=0;i<asset->bodies;++i){
        const rd_runtime_damage_region *d=asset->damage_regions+i;const rd_runtime_part *p=part_for(asset,d->slot);
        uint32_t objects=0;if(!p||d->subobject>=8)return 0;
        for(j=0;j<p->vertices;++j)objects|=asset->vertex_objects[p->first_vertex+j];
        if(!(objects&(1u<<d->subobject)))return 0;
    }
    for(i=0;i<asset->region_count;++i){const rd_runtime_region *region=asset->regions+i;
        if(region->slot>=3||!region->hidden_objects||region->hidden_objects>255||
           !region->body_mask||(region->body_mask&1)||(region->body_mask&~all_bodies(asset))||
           (region->body_mask&region_bodies)||(region->hidden_objects&region_objects[region->slot]))return 0;
        for(j=1;j<asset->bodies;++j){int parent=asset->rig->bodies[j].parent;
            if(parent<0||parent>=(int)j||((region->body_mask&(UINT32_C(1)<<parent))&&
               !(region->body_mask&(UINT32_C(1)<<j))))return 0;
        }
        region_bodies|=region->body_mask;region_objects[region->slot]|=region->hidden_objects;
    }
    for(i=0;i<asset->triangles*3;++i)if(asset->faces[i]>=asset->vertices)return 0;
    for(i=0;i<asset->triangles;++i){const rd_runtime_part *p=part_for(asset,asset->face_parts[i]);
        uint32_t objects=asset->face_objects[i];
        if(!p||!objects||objects>255||(objects&(objects-1)))return 0;
        for(j=0;j<3;++j){uint32_t v=asset->faces[3*i+j];
            if(v<p->first_vertex||v-p->first_vertex>=p->vertices||!(asset->vertex_objects[v]&objects))return 0;}
    }
    for(i=0;i<asset->vertices;++i){double sum=0;
        if(asset->normal_groups[i]>=asset->vertices||!asset->vertex_objects[i]||asset->vertex_objects[i]>255)return 0;
        for(j=0;j<asset->bodies;++j){double w=asset->weights[i*asset->bodies+j];if(!finite_value(w)||w<0||w>1)return 0;sum+=w;}
        if(fabs(sum-1)>1e-6)return 0;
    }
    return 1;
}
rd_runtime *rd_runtime_create(const rd_runtime_asset *asset,const rd_physics_config *config,double now)
{
    rd_runtime *r;if(!finite_value(now)||!valid_asset(asset))return NULL;
    r=(rd_runtime *)calloc(1,sizeof *r);if(!r)return NULL;
    r->world=rd_physics_create(config);if(!r->world){free(r);return NULL;}
    rd_physics_tuning_defaults(&r->tuning);r->asset=asset;r->clock.origin=now;r->impact_scale=1;r->bullet_impact_scale=1;r->blast_impact_scale=1;r->blast_z_to_xy=0.55;r->impulse_gain=.5;r->impulse_maximum=5;r->rolling_friction=.002;r->tick_seconds=0.1;
    r->assets[0].rig=RD_RIG_THUG;r->assets[0].asset=asset;r->asset_count=1;return r;
}
const rd_runtime_asset *rd_runtime_find_asset(const rd_runtime *r,uint32_t rig)
{
    unsigned int i;if(!r||!rig)return NULL;
    for(i=0;i<r->asset_count;++i)if(r->assets[i].rig==rig)return r->assets[i].asset;
    return NULL;
}
int rd_runtime_register_asset(rd_runtime *r,uint32_t rig,const rd_runtime_asset *asset)
{
    const rd_runtime_asset *existing;if(!r||r->failed||!rig||!asset)return 0;
    existing=rd_runtime_find_asset(r,rig);if(existing)return existing==asset;
    if(r->asset_count==RD_RUNTIME_MAX_ASSETS||asset->metres_per_unit!=r->asset->metres_per_unit||
       !asset->damage_regions||!valid_asset(asset))return 0;
    r->assets[r->asset_count].rig=rig;r->assets[r->asset_count].asset=asset;++r->asset_count;return 1;
}
int rd_runtime_register_variant(rd_runtime *r,uint32_t rig,const rd_runtime_asset *asset)
{
    const rd_runtime_asset *base;unsigned int i,j;
    if(!r||r->failed||!asset)return 0;
    base=rd_runtime_find_asset(r,rig);if(!base)return 0;
    for(i=0;i<r->asset_count;++i)if(r->assets[i].rig==rig&&r->assets[i].asset==asset)return 1;
    if(r->asset_count==RD_RUNTIME_MAX_ASSETS||asset->rig!=base->rig||
       asset->metres_per_unit!=base->metres_per_unit||(!asset->damage_regions&&base->damage_regions)||!valid_asset(asset))return 0;
    for(i=0;i<r->asset_count;++i)if(r->assets[i].rig==rig){
        unsigned int same=0;
        for(j=0;j<3;++j)if(!strcmp(part_for(asset,j)->name,part_for(r->assets[i].asset,j)->name))++same;
        if(same==3)return 0;
    }
    r->assets[r->asset_count].rig=rig;r->assets[r->asset_count].asset=asset;++r->asset_count;return 1;
}
const rd_runtime_asset *rd_runtime_find_model_asset(const rd_runtime *r,const rd_entity_key *key,
    uint32_t rig,uint32_t slot,const char *name)
{
    const rd_runtime_asset *found=NULL;rd_runtime_actor *actor;unsigned int i;
    if(!r||!rig||slot>=3||!name||(key&&!rd_key_valid(key)))return NULL;
    actor=key?find(r,key):NULL;
    for(i=0;i<r->asset_count;++i)if(r->assets[i].rig==rig){
        const rd_runtime_asset *asset=r->assets[i].asset;const rd_runtime_part *part;
        if(actor&&actor->asset!=asset)continue;
        part=part_for(asset,slot);if(!part||strcmp(part->name,name))continue;
        if(found&&found!=asset)return NULL;found=asset;
    }
    return found;
}
static int path_split_dir(const char *path,size_t *dir_len,const char **base)
{
    const char *last=NULL,*p;
    if(!path)return 0;
    for(p=path;*p;++p)if(*p=='/'||*p=='\\')last=p;
    if(!last)return 0;
    *dir_len=(size_t)(last-path);
    *base=last+1;
    return 1;
}
static int same_directory(const char *a,const char *b)
{
    size_t da=0,db=0;const char *ba=NULL,*bb=NULL;
    if(!path_split_dir(a,&da,&ba)||!path_split_dir(b,&db,&bb)||da!=db)return 0;
    return !memcmp(a,b,da);
}
static int has_head_basename(const char *path)
{
    size_t dir_len=0,len;const char *base=NULL;
    if(!path_split_dir(path,&dir_len,&base))return 0;
    len=strlen(base);
    return len>=8&&strstr(base,"head")!=NULL&&!strcmp(base+len-4,".mdx");
}
static int mdx_is_hd_frame(uint32_t frame_size,uint32_t vertex_count)
{
    return vertex_count>0u&&frame_size==40u+7u*vertex_count;
}
static void decode_mdx_frame_vert(const unsigned char *frame_ptr,const float frame_xf[6],
    uint32_t vertex_index,uint32_t vertex_count,int is_hd,double out[3])
{
    const unsigned char *v4=frame_ptr+40u+(size_t)vertex_index*4u;
    const signed char *v3=is_hd
        ?(const signed char *)(frame_ptr+40u+(size_t)vertex_count*4u+(size_t)vertex_index*3u)
        :NULL;
    unsigned int k;
    for(k=0;k<3u;++k){
        double p=(double)v4[k];
        if(v3){
            p+=(double)v3[k]/256.0;
            if(p<0.0)p=0.0;
            else if(p>255.0)p=255.0;
        }
        out[k]=p*(double)frame_xf[k]+(double)frame_xf[3u+k];
    }
}
static int alt_head_matches(const rd_runtime_asset *asset,const rd_runtime_part *p,const char *name,
    const void *raw,uint32_t bytes,uint32_t count,uint32_t *out_frame_size,uint32_t *out_frames_offset)
{
    int32_t h[23];
    if(!p||p->slot!=0||!name||strlen(name)>=sizeof(((rd_runtime_actor *)0)->alt_head_name)||
       !strcmp(name,p->name)||!same_directory(name,p->name)||!has_head_basename(name)||
       !raw||!count||count>RD_ALT_HEAD_MAX_VERTICES||bytes<sizeof h)return 0;
    memcpy(h,raw,sizeof h);
    if(h[0]!=0x58504449||h[1]!=4||h[6]!=(int32_t)count||h[9]!=(int32_t)asset->frames||h[22]!=(int32_t)bytes||
       (h[4]!=40+4*(int32_t)count&&h[4]!=40+7*(int32_t)count)||h[15]<(int32_t)sizeof h||
       (uint64_t)(uint32_t)h[15]+(uint64_t)asset->frames*(uint64_t)(uint32_t)h[4]>bytes)return 0;
    *out_frame_size=(uint32_t)h[4];
    *out_frames_offset=(uint32_t)h[15];
    return 1;
}
static int compute_alt_head_weights(rd_runtime_actor *a)
{
    const rd_runtime_part *body_part;double scale,thresh2;unsigned int v,b,head_body,k;
    if(!a||!a->alt_head)return 0;
    if(a->alt_head_weights_ready)return 1;
    if(!(a->parts&1u)||!(a->parts&4u))return 0;
    body_part=part_for(a->asset,2);if(!body_part)return 0;
    scale=a->asset->metres_per_unit*(1.0+a->sample.transform.scale);
    thresh2=(0.35*scale)*(0.35*scale);
    head_body=a->asset->bodies>2?2:0;
    for(v=0;v<a->alt_head_vertices;++v){
        double best_d2=DBL_MAX;unsigned int best_bv=0;int found=0;
        memset(a->alt_head_weights[v],0,sizeof a->alt_head_weights[v]);
        for(b=body_part->first_vertex;b<body_part->first_vertex+body_part->vertices;++b){
            double dx=a->alt_head_bind[v][0]-a->bind_vertices[b][0];
            double dy=a->alt_head_bind[v][1]-a->bind_vertices[b][1];
            double dz=a->alt_head_bind[v][2]-a->bind_vertices[b][2];
            double d2=dx*dx+dy*dy+dz*dz;
            if(!found||d2<best_d2){best_d2=d2;best_bv=b;found=1;}
        }
        if(found&&best_d2<=thresh2){
            for(k=0;k<a->asset->bodies;++k)a->alt_head_weights[v][k]=a->asset->weights[best_bv*a->asset->bodies+k];
        }else{
            a->alt_head_weights[v][head_body]=1.0;
        }
    }
    a->alt_head_weights_ready=1;
    return 1;
}
const rd_runtime_asset *rd_runtime_find_model_tuple(const rd_runtime *r,const rd_entity_key *key,
    uint32_t rig,const char *const names[3])
{
    const rd_runtime_actor *actor;
    unsigned int i;
    if(!r||!rig||!names||!names[0]||!names[1]||!names[2]||(key&&!rd_key_valid(key)))return NULL;
    actor=key?lookup(r,key):NULL;
    for(i=0;i<r->asset_count;++i){
        const rd_runtime_asset *asset=r->assets[i].asset;
        if(r->assets[i].rig==rig&&(!actor||(!actor->fault&&actor->asset==asset))&&
           !strcmp(part_for(asset,0)->name,names[0])&&!strcmp(part_for(asset,1)->name,names[1])&&
           !strcmp(part_for(asset,2)->name,names[2]))return asset;
    }
    if(same_directory(names[0],names[2])&&has_head_basename(names[0])){
        for(i=0;i<r->asset_count;++i){
            const rd_runtime_asset *asset=r->assets[i].asset;
            if(r->assets[i].rig==rig&&(!actor||(!actor->fault&&actor->asset==asset))&&
               same_directory(names[0],part_for(asset,0)->name)&&
               !strcmp(part_for(asset,1)->name,names[1])&&
               !strcmp(part_for(asset,2)->name,names[2]))return asset;
        }
    }
    return NULL;
}
void rd_runtime_remove(rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a=lookup(r,key);if(!a)return;
    if(a->body)rd_physics_remove_actor(r->world,a->body);
    if(a->dormant)rd_physics_remove_dormant(r->world,a->dormant);
    rd_physics_forget_contact_owner(r->world,a);
    r->actors[key->slot]=NULL;free(a);
}
static void retire_fault(rd_runtime *r,rd_runtime_actor *a,uint32_t reason)
{
    if(!a||a->fault)return;
    if(a->body)rd_physics_remove_actor(r->world,a->body);
    if(a->dormant)rd_physics_remove_dormant(r->world,a->dormant);
    rd_physics_forget_contact_owner(r->world,a);
    a->body=NULL;a->dormant=NULL;a->frozen=0;
    a->pending_wake=a->waking=0;a->cache_scene=0;a->parts=0;
    /* Keep the key as a tombstone: a later draw of this same corpse must not
     * allocate it again. Explicit retirement or a newer generation frees it. */
    a->fault=reason;++r->faults.count;r->faults.reason=reason;r->faults.key=a->key;
}
static int retire_physics_fault(void *context,rd_physics_actor *body,rd_physics_dormant *dormant)
{
    rd_runtime *r=context;
    uint32_t slot;
    for(slot=0;slot<RD_RUNTIME_MAX_ACTORS;++slot){
        rd_runtime_actor *actor=r->actors[slot];
        if(actor&&((body&&actor->body==body)||(dormant&&actor->dormant==dormant))){
            retire_fault(r,actor,RD_RUNTIME_FAULT_PHYSICS);
            return 1;
        }
    }
    return 0;
}
void rd_runtime_read_faults(const rd_runtime *r,rd_runtime_fault_stats *out)
{if(out){memset(out,0,sizeof *out);if(r)*out=r->faults;}}
uint32_t rd_runtime_actor_fault(const rd_runtime *r,const rd_entity_key *key)
{rd_runtime_actor *a=lookup(r,key);return a?a->fault:0;}
static void free_owned_asset(rd_owned_asset *o)
{
    if(!o)return;
    free(o->poses);free(o->weights);free(o->faces);free(o->normal_groups);
    free(o->vertex_objects);free(o->face_parts);free(o->face_objects);
    free(o->regions);free(o->damage_regions);free(o);
}
void rd_runtime_destroy(rd_runtime *r)
{
    unsigned int i;if(!r)return;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i])rd_runtime_remove(r,&r->actors[i]->key);
    while(r->movers)rd_runtime_remove_mover(r,r->movers);
    while(r->extra_fades){rd_runtime_fade *next=r->extra_fades->next;free(r->extra_fades);r->extra_fades=next;}
    rd_physics_destroy(r->world);
    while(r->owned_assets){rd_owned_asset *next=r->owned_assets->next;free_owned_asset(r->owned_assets);r->owned_assets=next;}
    free(r);
}
void rd_runtime_reset_session(rd_runtime *r,double now,double gravity_z)
{
    unsigned int i;
    if(!r)return;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i])rd_runtime_remove(r,&r->actors[i]->key);
    while(r->movers)rd_runtime_remove_mover(r,r->movers);
    rd_physics_reset_session(r->world,gravity_z);
    r->clock.origin=finite_value(now)?now:0.0;
    r->clock.ticks=0;
    r->fraction=0.0;
    r->scene=0;
    r->epoch=0;
    r->failed=0;
    r->shot_count=0;
    r->last_shot=0;
    r->last_frame_steps=0;
    r->last_frame_substeps=0;
    r->last_frame_skipped=0;
    memset(&r->impulses,0,sizeof r->impulses);
    memset(&r->faults,0,sizeof r->faults);
}
void rd_runtime_rebase_empty(rd_runtime *r,double now)
{
    unsigned int i;
    if(!r||r->failed||r->scene!=0||r->movers||!finite_value(now))return;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i])return;
    r->clock.origin=now;
    r->clock.ticks=0;
    r->fraction=0.0;
}
int rd_runtime_clear_actors(rd_runtime *r,double now)
{
    unsigned int i;
    if(!r||r->failed)return 0;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i])rd_runtime_remove(r,&r->actors[i]->key);
    while(r->movers)rd_runtime_remove_mover(r,r->movers);
    rd_physics_reset_session(r->world,HUGE_VAL);
    r->clock.origin=finite_value(now)?now:0.0;
    r->clock.ticks=0;
    r->fraction=0.0;
    r->scene=0;
    r->epoch=0;
    r->last_shot=0;
    r->shot_count=0;
    r->last_frame_steps=0;
    r->last_frame_substeps=0;
    r->last_frame_skipped=0;
    memset(&r->impulses,0,sizeof r->impulses);
    memset(&r->faults,0,sizeof r->faults);
    return 1;
}
void rd_runtime_detach_models(rd_runtime *r)
{
    unsigned int i;
    if(!r)return;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i){
        rd_runtime_actor *a=r->actors[i];
        if(!a)continue;
        a->models[0]=NULL;
        a->models[1]=NULL;
        a->models[2]=NULL;
        a->cache_scene=0;
    }
}
int rd_runtime_set_tick_seconds(rd_runtime *r,double seconds)
{
    if(!r||!finite_value(seconds)||seconds<0.005||seconds>0.25)return 0;
    r->tick_seconds=seconds;
    return 1;
}
int rd_runtime_add_convex(rd_runtime *r,const rd_convex *shape)
{return r&&!r->failed&&rd_physics_add_convex(r->world,shape);}
int rd_runtime_prepare_world(rd_runtime *r)
{return r&&!r->failed&&rd_physics_prepare(r->world);}
void rd_runtime_set_water_query(rd_runtime *r,rd_physics_water_fn fn,void *context)
{
    if(r&&r->world)rd_physics_set_water_query(r->world,fn,context);
}
static int runtime_mover_owned(const rd_runtime *r,const rd_runtime_mover *value)
{
    const rd_runtime_mover *at;if(!r||!value)return 0;
    for(at=r->movers;at;at=at->next)if(at==value)return 1;return 0;
}
static int mover_track(rd_runtime_mover *m,const rd_skin_pose *first,const rd_skin_pose *last,double a,double b)
{
    rd_skin_pose start,end;
    if(!finite_value(a)||!finite_value(b)||b<a||!rd_pose_interpolate(first,last,0,&start)||
       !rd_pose_interpolate(first,last,1,&end))return 0;
    m->first=start;m->last=end;m->first_time=a;m->last_time=b;return 1;
}
static int mover_sample(const rd_runtime_mover *m,double now,rd_skin_pose *pose)
{
    const rd_skin_pose *first=&m->first,*last=&m->last;double a=m->first_time,b=m->last_time,fraction;
    /* A render frame can receive the next snapshot before advancing the
     * remaining ticks in the preceding window. Keep that old segment so
     * catch-up steps do not jump straight to the new window's first pose. */
    if(now<a&&m->previous_valid){first=&m->previous_first;last=&m->previous_last;
        a=m->previous_first_time;b=m->previous_last_time;}
    fraction=b>a?(now-a)/(b-a):1;
    if(fraction<0)fraction=0;if(fraction>1)fraction=1;
    return rd_pose_interpolate(first,last,fraction,pose);
}
rd_runtime_mover *rd_runtime_add_mover(rd_runtime *r,const rd_convex *shapes,unsigned int count,
    const rd_skin_pose *first,const rd_skin_pose *last,double a,double b)
{
    rd_runtime_mover *m;rd_skin_pose pose;
    if(!r||r->failed)return NULL;
    m=(rd_runtime_mover *)calloc(1,sizeof *m);if(!m)return NULL;
    if(!mover_track(m,first,last,a,b)||!mover_sample(m,r->clock.origin+r->clock.ticks*RD_STEP_SECONDS,&pose)){
        free(m);return NULL;
    }
    m->body=rd_physics_add_mover(r->world,shapes,count,&pose);if(!m->body){free(m);return NULL;}
    m->next=r->movers;r->movers=m;return m;
}
int rd_runtime_mover_motion(rd_runtime *r,rd_runtime_mover *m,const rd_skin_pose *first,const rd_skin_pose *last,
    double a,double b,int discontinuity)
{
    rd_runtime_mover candidate;
    if(!runtime_mover_owned(r,m)||r->failed||!mover_track(&candidate,first,last,a,b))return 0;
    if(discontinuity){
        if(!rd_physics_mover_snap(r->world,m->body,&candidate.last))return 0;
        candidate.first=candidate.last;m->previous_valid=0;
    }else if(b>m->last_time){
        m->previous_first=m->first;m->previous_last=m->last;
        m->previous_first_time=m->first_time;m->previous_last_time=m->last_time;m->previous_valid=1;
    }
    m->first=candidate.first;m->last=candidate.last;m->first_time=a;m->last_time=b;return 1;
}
void rd_runtime_remove_mover(rd_runtime *r,rd_runtime_mover *m)
{
    rd_runtime_mover **at;if(!runtime_mover_owned(r,m))return;
    for(at=&r->movers;*at!=m;at=&(*at)->next){}
    *at=m->next;rd_physics_remove_mover(r->world,m->body);free(m);
}
unsigned int rd_runtime_movers(const rd_runtime *r)
{
    const rd_runtime_mover *m;unsigned int count=0;if(r)for(m=r->movers;m;m=m->next)++count;return count;
}
int rd_runtime_read_mover(const rd_runtime *r,const rd_runtime_mover *m,rd_skin_pose *pose,double *linear,double *angular)
{return runtime_mover_owned(r,m)&&rd_physics_read_mover(r->world,m->body,pose,linear,angular);}
unsigned int rd_runtime_mover_poses(const rd_runtime *r,rd_skin_pose *poses,unsigned int capacity)
{
    const rd_runtime_mover *m;unsigned int count=0;if(!r||!poses)return 0;
    for(m=r->movers;m&&count<capacity;m=m->next){
        if(!rd_physics_read_mover(r->world,m->body,poses+count,NULL,NULL))break;++count;
    }
    return count;
}
static int movers_at(rd_runtime *r,double now,int snap)
{
    rd_runtime_mover *m;
    for(m=r->movers;m;m=m->next){rd_skin_pose pose;
        if(!mover_sample(m,now,&pose)||!(snap?rd_physics_mover_snap(r->world,m->body,&pose):
           rd_physics_mover_target(r->world,m->body,&pose)))return 0;
    }
    return 1;
}
int rd_runtime_set_impactscale(rd_runtime *r,double value)
{if(!r||!finite_value(value)||value<0)return 0;r->impact_scale=value;return 1;}
int rd_runtime_set_bullet_impactscale(rd_runtime *r,double value)
{if(!r||!finite_value(value)||value<0)return 0;r->bullet_impact_scale=value;return 1;}
int rd_runtime_set_blast_impactscale(rd_runtime *r,double value)
{if(!r||!finite_value(value)||value<0)return 0;r->blast_impact_scale=value;return 1;}
static double effective_impact_scale(const rd_runtime *r,int radial)
{return r->impact_scale*(radial?r->blast_impact_scale:r->bullet_impact_scale);}
int rd_runtime_set_blast_z_to_xy(rd_runtime *r,double value)
{if(!r||!finite_value(value)||value<0||value>1)return 0;r->blast_z_to_xy=value;return 1;}
static void redirect_radial_z(double v[3],double z_to_xy)
{
    if(z_to_xy>0&&v[2]>0){
        double h=hypot(v[0],v[1]),transferred=v[2]*z_to_xy,new_z=v[2]*(1-z_to_xy);
        if(h>1e-6){double scale=(h+transferred)/h;v[0]*=scale;v[1]*=scale;}
        v[2]=new_z;
    }
}
static int fade_matches(const rd_runtime_fade *f,const rd_runtime_actor *a)
{
    const rd_runtime_clip *clip=rd_runtime_asset_clip(a->asset,a->clip);char prefix1[96],prefix2[96];unsigned int i;
    if(!clip||clip->first_frame!=f->first||clip->last_frame!=f->last)return 0;
    if(!strcmp(f->model,"male_vip")||!strcmp(f->model,"male_vip_gman")){
        const rd_runtime_part *bp=part_for(a->asset,2);
        int want_hd=!strcmp(f->model,"male_vip_gman");
        if(!bp||strncmp(bp->name,"players/male_vip/",17))return 0;
        return mdx_is_hd_frame(bp->frame_size,bp->vertices)==want_hd;
    }
    if(strchr(f->model,'/'))snprintf(prefix1,sizeof prefix1,"%s/",f->model);
    else{snprintf(prefix1,sizeof prefix1,"models/actors/%s/",f->model);snprintf(prefix2,sizeof prefix2,"players/%s/",f->model);}
    for(i=0;i<3;++i)if(a->asset->parts[i].slot==1)
        return !strncmp(a->asset->parts[i].name,prefix1,strlen(prefix1))||
            (!strchr(f->model,'/')&&!strncmp(a->asset->parts[i].name,prefix2,strlen(prefix2)));
    return 0;
}
static unsigned int count_lost_limbs(const rd_runtime_asset *asset,const uint32_t hidden[3])
{
    unsigned int i,n=0;
    if(!hidden)return 0;
    if(asset&&asset->regions&&asset->region_count){
        for(i=0;i<asset->region_count;++i){
            const rd_runtime_region *reg=asset->regions+i;
            if(reg->slot<3u&&(hidden[reg->slot]&reg->hidden_objects)==reg->hidden_objects)++n;
        }
        return n;
    }
    if(hidden[0]&0x03u)++n;
    if(hidden[1]&0x0eu)++n;
    if(hidden[1]&0x70u)++n;
    if(hidden[2]&0x0eu)++n;
    if(hidden[2]&0x70u)++n;
    return n;
}
static rd_physics_tuning actor_tuning(const rd_runtime *r,const rd_runtime_actor *a)
{
    unsigned int idx;
    rd_physics_tuning t=r->tuning;const rd_runtime_fade *f;
    if(a->free_ragdoll){t.animation=0;t.animation_tracking=0;return t;}
#ifdef RD_PUNK_DEATH4_PROJECTED_DRIVE
    const rd_runtime_fade punk_death4={.model="punk",.first=426,.last=438};
    t.punk_death4_drive=a->clip==4&&fade_matches(&punk_death4,a);
    if(t.punk_death4_drive)t.effort*=4;
#endif
    for(idx=0;idx<r->fade_count;++idx)if(r->fades[idx].has_fade&&fade_matches(r->fades+idx,a)){
        t.animation_window=1;t.fade_start=r->fades[idx].start;t.fade_duration=r->fades[idx].duration;return t;}
    for(f=r->extra_fades;f;f=f->next)if(f->has_fade&&fade_matches(f,a)){
        t.animation_window=1;t.fade_start=f->start;t.fade_duration=f->duration;break;}
    return t;
}
static int apply_actor_tuning(rd_runtime *r,rd_runtime_actor *a)
{
    rd_physics_tuning effective=actor_tuning(r,a);
    if(a->waking){double death_age,remaining=a->wake_until-r->clock.ticks*RD_STEP_SECONDS;
        rd_physics_actor_ages(a->body,NULL,&death_age);effective.freeze_time=death_age+(remaining>0?remaining:1e-9);}
    return rd_physics_actor_tuning(a->body,&effective);
}
static rd_runtime_fade *find_or_alloc_fade(rd_runtime *r,const char *model,unsigned int first,unsigned int last,int create)
{
    unsigned int idx;rd_runtime_fade *f;
    for(idx=0;idx<r->fade_count;++idx){
        f=r->fades+idx;
        if(!strcmp(f->model,model)&&f->first==first&&f->last==last)return f;
    }
    for(f=r->extra_fades;f;f=f->next)
        if(!strcmp(f->model,model)&&f->first==first&&f->last==last)return f;
    if(!create)return NULL;
    if(r->fade_count<RD_FADE_INLINE_CAPACITY){
        f=r->fades+r->fade_count++;memset(f,0,sizeof *f);
        memcpy(f->model,model,strlen(model)+1);f->first=first;f->last=last;
        return f;
    }
    f=(rd_runtime_fade *)calloc(1,sizeof *f);if(!f)return NULL;
    memcpy(f->model,model,strlen(model)+1);f->first=first;f->last=last;
    f->next=r->extra_fades;r->extra_fades=f;
    return f;
}
int rd_runtime_set_clip_fade(rd_runtime *r,const char *model,unsigned int first,
    unsigned int last,double start,double duration)
{
    rd_runtime_fade *f;unsigned int i;
    if(!r||!model||!model[0]||strlen(model)>=64||first>last||
       !finite_value(start)||start<0||!finite_value(duration)||duration<0)return 0;
    f=find_or_alloc_fade(r,model,first,last,1);if(!f)return 0;
    if(f->has_fade&&f->start==start&&f->duration==duration)return 1;
    f->has_fade=1;f->start=start;f->duration=duration;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&r->actors[i]->body&&fade_matches(f,r->actors[i])&&
        !apply_actor_tuning(r,r->actors[i]))return 0;
    return 1;
}
int rd_runtime_set_clip_impulse(rd_runtime *r,const char *model,unsigned int first,
    unsigned int last,int enabled,double away,double vertical)
{
    rd_runtime_fade *f;
    if(!r||!model||!model[0]||strlen(model)>=64||first>last||(enabled!=0&&enabled!=1)||
       !finite_value(away)||away<0||!finite_value(vertical))return 0;
    f=find_or_alloc_fade(r,model,first,last,enabled);
    if(!f)return enabled?0:1;
    f->has_impulse=enabled;f->impulse_away=away;f->impulse_vertical=vertical;return 1;
}
int rd_runtime_set_tuning(rd_runtime *r,const rd_physics_tuning *t)
{
    unsigned int i;if(!r||!rd_physics_tuning_valid(t))return 0;
    if(!memcmp(&r->tuning,t,sizeof *t))return 1;r->tuning=*t;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&r->actors[i]->body){
        if(!apply_actor_tuning(r,r->actors[i]))return 0;
    }
    return 1;
}
static int valid_animation_motion(const rd_runtime_actor *a,const rd_snapshot_motion *motion,double end)
{
    unsigned int i;
    if(!a||!motion||!motion->valid||!finite_value(end)||motion->tick!=motion->previous_tick+1||
       motion->previous_frame<0||motion->frame<0||(unsigned int)motion->frame>=a->asset->frames||
       (unsigned int)motion->previous_frame>=a->asset->frames)return 0;
    for(i=0;i<3;++i)if(!finite_value(motion->origin[i])||!finite_value(motion->previous_origin[i])||
        !finite_value(motion->angles[i])||!finite_value(motion->previous_angles[i]))return 0;
    if(!finite_value(motion->scale)||motion->scale<=-1||motion->scale!=motion->previous_scale)return 0;
    return rd_runtime_asset_pose(a->asset,motion->previous_frame)&&rd_runtime_asset_pose(a->asset,motion->frame);
}

static double sanitize_motion_duration(double duration)
{
    return (finite_value(duration)&&duration>=0.005&&duration<=1.0)?duration:0.1;
}

static int apply_animation_motion(rd_runtime_actor *a,const rd_snapshot_motion *motion,double end,double duration)
{
    rd_snapshot_motion reference=*motion;
    double dur=sanitize_motion_duration(duration);
    if(a->motion_valid&&motion->tick<a->motion.tick)return 0;
    if(a->birth_from_living_pose){
        /* When physics takes over before the first death frame, keep the
         * clip oriented to the pose that was actually handed off. The SDK
         * can keep steering its actor afterward. The clip's local turns
         * and the solver's angular response still apply. */
        reference.angles[1]=reference.previous_angles[1]=(float)a->sample.transform.angles[1];
    }
    if(a->frozen){
        if(a->dormant_motion_valid&&motion->tick<a->dormant_motion.tick)return 0;
        a->dormant_motion=reference;a->dormant_motion_end=end;a->dormant_motion_duration=dur;a->dormant_motion_valid=1;return 1;
    }
    if(a->motion_valid&&motion->tick>a->motion.tick){
#ifdef RD_TRACKING_DIAGNOSTICS
        if(a->authored_distances&&a->motion.frame!=motion->previous_frame)++a->authored_gaps;
#endif
        a->previous_motion=a->motion;a->previous_motion_end=a->motion_end;
        a->previous_motion_duration=sanitize_motion_duration(a->motion_duration);a->previous_motion_valid=1;
    }
    a->motion=reference;
    if(motion->tick==a->snapped_motion_tick&&motion->frame==a->sample.frame)
        a->motion.previous_frame=motion->frame;
    a->motion_end=end;a->motion_duration=dur;a->motion_valid=1;a->cached_anim_valid=0;return 1;
}

static int follow_removed(const rd_runtime *r,const rd_runtime_actor *a,rd_skin_pose *poses);
static void lock_sinking_actor(rd_runtime *r,rd_runtime_actor *a)
{
    rd_skin_pose poses[RD_SKIN_MAX_BODIES];
    unsigned int i;
    int have_poses=1;
    for(i=0;i<a->asset->bodies;++i)if(!rd_pose_interpolate(a->previous+i,a->current+i,r->fraction,poses+i)){have_poses=0;break;}
    if(have_poses){
        for(i=0;i<a->asset->bodies;++i){a->previous[i]=poses[i];a->current[i]=poses[i];}
        follow_removed(r,a,a->previous);
        follow_removed(r,a,a->current);
    }else memcpy(a->previous,a->current,a->asset->bodies*sizeof(rd_skin_pose));
    if(!a->frozen){
        a->held_time=r->clock.origin+(r->clock.ticks?r->clock.ticks-1+r->fraction:0)*RD_STEP_SECONDS;
        a->frozen_tracking=r->tuning.animation_tracking&&r->tuning.animation>0&&!a->free_ragdoll&&a->motion_valid;
        a->frozen_at=(r->clock.ticks+1)*RD_STEP_SECONDS;
        memset(a->frozen_stats,0,sizeof a->frozen_stats);
        if(a->body)for(i=0;i<a->asset->bodies;++i)if(a->retained&(UINT32_C(1)<<i))
            rd_physics_read_body_stats(a->body,i,a->frozen_stats+i);
    }
    if(a->body){rd_physics_remove_actor(r->world,a->body);a->body=NULL;}
    if(a->dormant){rd_physics_remove_dormant(r->world,a->dormant);a->dormant=NULL;}
    a->frozen=1;a->sinking=1;a->pending_wake=0;a->waking=0;a->wake_until=0;
    a->motion_queue_head=0;a->motion_queue_count=0;
    a->dormant_motion_valid=0;a->cache_scene=0;
}
int rd_runtime_animation_motion(rd_runtime *r,const rd_entity_key *key,const rd_snapshot_motion *motion,double end)
{
    rd_runtime_actor *a=find(r,key);
    double dur=(r&&finite_value(r->tick_seconds)&&r->tick_seconds>=0.005&&r->tick_seconds<=0.25)?r->tick_seconds:0.1;
    if(!a||a->sinking)return 0;
    return valid_animation_motion(a,motion,end)&&apply_animation_motion(a,motion,end,dur);
}

int rd_runtime_schedule_animation_motion_span(rd_runtime *r,const rd_entity_key *key,
    const rd_snapshot_motion *motion,double end,double duration,double available)
{
    rd_runtime_actor *a=find(r,key);
    unsigned int tail;
    uint32_t latest=0;
    if(!r||r->failed||!a||a->sinking||(!a->body&&!a->dormant)||!motion||!motion->valid||
       !finite_value(end)||!finite_value(duration)||duration<0.005||duration>1.0||!finite_value(available))return 0;
    tail=(a->motion_queue_head+a->motion_queue_count)%RD_MOTION_QUEUE_CAPACITY;
    if(a->motion_queue_count){
        const rd_scheduled_motion *last=a->motion_queue+(tail+RD_MOTION_QUEUE_CAPACITY-1)%RD_MOTION_QUEUE_CAPACITY;
        latest=last->motion.tick;
        if(available<last->available)available=last->available;
    }else if(a->frozen&&a->dormant_motion_valid)latest=a->dormant_motion.tick;
    else if(a->motion_valid)latest=a->motion.tick;
    if(latest&&motion->tick<=latest)return motion->tick==latest;
    if(a->motion_queue_count==RD_MOTION_QUEUE_CAPACITY||!valid_animation_motion(a,motion,end))return 0;
    a->motion_queue[tail].motion=*motion;
    a->motion_queue[tail].end=end;
    a->motion_queue[tail].duration=duration;
    a->motion_queue[tail].available=available;
    ++a->motion_queue_count;
    return 1;
}

int rd_runtime_schedule_animation_motion(rd_runtime *r,const rd_entity_key *key,
    const rd_snapshot_motion *motion,double end,double available)
{
    double dur=(r&&finite_value(r->tick_seconds)&&r->tick_seconds>=0.005&&r->tick_seconds<=0.25)?r->tick_seconds:0.1;
    return rd_runtime_schedule_animation_motion_span(r,key,motion,end,dur,available);
}

static void advance_animation_motion(rd_runtime_actor *a,double now)
{
    while(a->motion_queue_count){
        const rd_scheduled_motion *pending=a->motion_queue+a->motion_queue_head;
        if(pending->available>now+1e-9)break;
        apply_animation_motion(a,&pending->motion,pending->end,pending->duration);
        a->motion_queue_head=(a->motion_queue_head+1)%RD_MOTION_QUEUE_CAPACITY;
        --a->motion_queue_count;
    }
}
int rd_runtime_set_impulses(rd_runtime *r,double gain,double maximum)
{return rd_runtime_set_impulse_vector(r,gain,0,maximum);}
int rd_runtime_set_impulse_vector(rd_runtime *r,double gain,double vertical,double maximum)
{
    if(!r||!finite_value(gain)||!finite_value(vertical)||!finite_value(maximum)||gain<0||maximum<0)return 0;
    r->impulse_gain=gain;r->impulse_vertical=vertical;r->impulse_maximum=maximum;return 1;
}
int rd_runtime_set_wake(rd_runtime *r,double seconds,double speed)
{
    unsigned int i;if(!r||!finite_value(seconds)||seconds<0||!finite_value(speed)||speed<0)return 0;
    if(r->wake_time==seconds&&r->wake_speed==speed)return 1;r->wake_time=seconds;r->wake_speed=speed;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&r->actors[i]->dormant)
        if(!rd_physics_rigid_settings(r->actors[i]->dormant,seconds>0?speed:DBL_MAX,actor_rolling(r,r->actors[i])))return 0;
    return 1;
}
static void scale_rig_params(rd_physics_rig *rig,double scale)
{
    double mass_scale,torque_scale;
    unsigned int i,j;
    mass_scale=scale*scale*scale;
    torque_scale=mass_scale*scale*scale;
    for(i=0;i<rig->body_count;++i){
        double m=rig->bodies[i].mass*mass_scale;
        if(m<0.1)m=0.1;if(m>900.0)m=900.0;
        rig->bodies[i].mass=m;
        rig->bodies[i].radius*=scale;rig->bodies[i].shaft_length*=scale;
        rig->bodies[i].collider.radius*=scale;rig->bodies[i].collider.shaft_length*=scale;
        for(j=0;j<3;++j){
            rig->bodies[i].parent_anchor[j]*=scale;rig->bodies[i].child_anchor[j]*=scale;
            rig->bodies[i].collider.position[j]*=scale;
            if(i){
                rig->bodies[i].joint.stiffness[j]*=torque_scale;
                rig->bodies[i].joint.damping[j]*=torque_scale;
                rig->bodies[i].joint.motor_effort[j]*=torque_scale;
            }
        }
        if(i){
            double ls=rig->bodies[i].joint.limit_stiffness*torque_scale;
            if(ls>1e6)ls=1e6;
            rig->bodies[i].joint.limit_stiffness=ls;
            rig->bodies[i].joint.total_effort*=torque_scale;
        }
    }
}
static rd_physics_rig actor_rig(const rd_runtime *r,const rd_runtime_actor *a)
{
    rd_physics_rig rig=*a->asset->rig;double scale=1+a->sample.transform.scale;(void)r;
    scale_rig_params(&rig,scale);
#ifdef RD_TRACKING_DIAGNOSTICS
    diagnostic_scale_stop_rig(&rig,scale);
#endif
    return rig;
}
static int dormant_proxy(rd_runtime *r,rd_runtime_actor *a,const rd_physics_initial *source)
{
    rd_physics_rig rig=actor_rig(r,a);rd_physics_initial state[RD_SKIN_MAX_BODIES];
    rd_physics_dormant *next;double age=a->death_age;unsigned int i;
    if(!source){
        if(a->dormant){if(!rd_physics_read_rigid(a->dormant,state,a->asset->bodies))return 0;age=rd_physics_rigid_age(a->dormant);}
        else{memset(state,0,sizeof state);for(i=0;i<a->asset->bodies;++i)state[i].pose=a->current[i];
            if(r->clock.ticks*RD_STEP_SECONDS>a->frozen_at)age+=r->clock.ticks*RD_STEP_SECONDS-a->frozen_at;}
        source=state;
    }
    next=rd_physics_add_rigid(r->world,&rig,source,a->retained,&a->gravity,age,r->wake_time>0?r->wake_speed:DBL_MAX);
    if(!next)return 0;
    rd_physics_rigid_contact_owner(next,a);
    if(!rd_physics_rigid_settings(next,r->wake_time>0?r->wake_speed:DBL_MAX,actor_rolling(r,a))){rd_physics_remove_dormant(r->world,next);return 0;}
    if(a->dormant)rd_physics_remove_dormant(r->world,a->dormant);a->dormant=next;return 1;
}
static int wake_dormant(rd_runtime *r,rd_runtime_actor *a)
{
    rd_physics_initial initial[RD_SKIN_MAX_BODIES];rd_physics_rig rig;rd_physics_tuning tuning=actor_tuning(r,a);
    const rd_runtime_clip *clip;double elapsed=r->clock.ticks*RD_STEP_SECONDS-a->frozen_at,death_age;unsigned int i;
    if(a->sinking)return 0;
    if(!a->frozen)return a->body!=NULL;if(r->wake_time<=0)return 0;
    if(elapsed<0)elapsed=0;clip=rd_runtime_asset_clip(a->asset,a->clip);if(!clip)return 0;
    if(!a->dormant&&!dormant_proxy(r,a,NULL))return 0;
    if(!rd_physics_read_rigid(a->dormant,initial,a->asset->bodies))return 0;
    death_age=rd_physics_rigid_age(a->dormant);
    rig=actor_rig(r,a);a->body=rd_physics_add_actor_at_age(r->world,&rig,initial,&clip->track,a->animation_age+elapsed);
    if(!a->body)return 0;
    rd_physics_actor_contact_owner(a->body,a);
    tuning.freeze_time=death_age+r->wake_time;
    if(!rd_physics_actor_tuning(a->body,&tuning)||!rd_physics_actor_gravity(a->body,&a->gravity,death_age)||
        !rd_physics_keep_bodies(a->body,a->retained)){rd_physics_remove_actor(r->world,a->body);a->body=NULL;return 0;}
    rd_physics_set_rolling_friction(a->body,actor_rolling(r,a));
    if(a->authored_distances||a->carrier_only){const rd_snapshot_motion *m=a->dormant_motion_valid?&a->dormant_motion:&a->motion;
        double velocity[2]={0,0},mass=0,speed=0,yaw=m->previous_angles[1]*3.14159265358979323846/180;
        double phase=(a->animation_age+elapsed)/clip->track.seconds_per_frame;
        for(i=0;i<a->asset->bodies;++i)if(a->retained&(1u<<i)){double part_mass=rig.bodies[i].mass;mass+=part_mass;
            velocity[0]+=part_mass*initial[i].linear_velocity[0];velocity[1]+=part_mass*initial[i].linear_velocity[1];}
        if(a->authored_distances&&phase<clip->track.frames-1)speed=a->authored_distances[(unsigned int)phase+1]*a->authored_scale*
            a->asset->metres_per_unit/clip->track.seconds_per_frame;
        velocity[0]=velocity[0]/mass-speed*cos(yaw);velocity[1]=velocity[1]/mass-speed*sin(yaw);
        if(!(a->carrier_only?rd_physics_actor_horizontal_carrier_pure(a->body,velocity):
            rd_physics_actor_horizontal_carrier(a->body,velocity))){rd_physics_remove_actor(r->world,a->body);a->body=NULL;return 0;}}
    if(a->free_vertical)rd_physics_actor_release_vertical(a->body);
    if(a->free_horizontal)rd_physics_actor_release_horizontal(a->body);
    a->frozen=0;
    if(a->dormant_motion_valid&&(!valid_animation_motion(a,&a->dormant_motion,a->dormant_motion_end)||
        !apply_animation_motion(a,&a->dormant_motion,a->dormant_motion_end,a->dormant_motion_duration))){
        a->frozen=1;rd_physics_remove_actor(r->world,a->body);a->body=NULL;return 0;}
    a->dormant_motion_valid=0;
    if(a->dormant)rd_physics_remove_dormant(r->world,a->dormant);a->dormant=NULL;
    a->frozen=0;a->pending_wake=0;a->waking=1;a->wake_until=r->clock.ticks*RD_STEP_SECONDS+r->wake_time;a->cache_scene=0;return 1;
}
static double actor_rolling(const rd_runtime *r,const rd_runtime_actor *a)
{
    double length=r->rolling_friction*(1+a->sample.transform.scale);
    if(a->retained==all_bodies(a->asset))length*=0.25;
    return length>1?1:length;
}
int rd_runtime_set_rolling_friction(rd_runtime *r,double length)
{
    unsigned int i;if(!r||!finite_value(length)||length<0||length>1)return 0;
    if(r->rolling_friction==length)return 1;r->rolling_friction=length;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&r->actors[i]->body)
        if(!rd_physics_set_rolling_friction(r->actors[i]->body,actor_rolling(r,r->actors[i])))return 0;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&r->actors[i]->dormant)
        if(!rd_physics_rigid_settings(r->actors[i]->dormant,r->wake_time>0?r->wake_speed:DBL_MAX,actor_rolling(r,r->actors[i])))return 0;
    return 1;
}
static void quaternion_product(const double *a,const double *b,double *out)
{
    out[0]=a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3];
    out[1]=a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2];
    out[2]=a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1];
    out[3]=a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0];
}
static void rotate_vector(const double *q,const double *v,double *out)
{
    double cross[3]={q[2]*v[2]-q[3]*v[1],q[3]*v[0]-q[1]*v[2],q[1]*v[1]-q[2]*v[0]};
    out[0]=v[0]+2*(q[0]*cross[0]+q[2]*cross[2]-q[3]*cross[1]);
    out[1]=v[1]+2*(q[0]*cross[1]+q[3]*cross[0]-q[1]*cross[2]);
    out[2]=v[2]+2*(q[0]*cross[2]+q[1]*cross[1]-q[2]*cross[0]);
}
static int relative_pose(const rd_skin_pose *parent,const rd_skin_pose *child,rd_skin_pose *out)
{
    rd_skin_pose p,c,result;double inverse[4],offset[3];unsigned int i;
    if(!rd_pose_interpolate(parent,parent,0,&p)||!rd_pose_interpolate(child,child,0,&c))return 0;
    inverse[0]=p.rotation[0];for(i=1;i<4;++i)inverse[i]=-p.rotation[i];
    for(i=0;i<3;++i)offset[i]=c.position[i]-p.position[i];
    rotate_vector(inverse,offset,result.position);quaternion_product(inverse,c.rotation,result.rotation);
    return rd_pose_interpolate(&result,&result,0,out);
}
static int hierarchical_reference_enabled(void)
{
#if defined(RD_TRACKING_DIAGNOSTICS) && !defined(KP_RAGDOLL_MOTION_CANDIDATE)
    return diagnostic_hierarchical_reference;
#else
    return 1;
#endif
}
static int hierarchical_reference(const rd_runtime_asset *asset,const rd_skin_pose *first,
    const rd_skin_pose *last,double fraction,rd_skin_pose *out)
{
    unsigned int i,j;
    if(!first||!last||!out||!asset->rig||asset->bodies!=asset->rig->body_count||
       !asset->bodies||asset->bodies>RD_SKIN_MAX_BODIES||
       !finite_value(asset->metres_per_unit)||asset->metres_per_unit<=0||
       !rd_pose_interpolate(first,last,fraction,out))return 0;
    for(i=1;i<asset->bodies;++i){
        const rd_physics_body *body=asset->rig->bodies+i;
        rd_skin_pose a,b,relative,result;double parent_anchor[3],child_anchor[3];
        if(body->parent<0||body->parent>=(int)i)return 0;
        if(fraction==0||fraction==1){
            if(!rd_pose_interpolate(first+i,last+i,fraction,out+i))return 0;
            continue;
        }
        if(!relative_pose(first+body->parent,first+i,&a)||
           !relative_pose(last+body->parent,last+i,&b)||
           !rd_pose_interpolate(&a,&b,fraction,&relative))return 0;
        quaternion_product(out[body->parent].rotation,relative.rotation,result.rotation);
        /* Compose the chain around its existing ball anchors, in asset units.
         * Independent centre interpolation would break the reference anchors. */
        rotate_vector(out[body->parent].rotation,body->parent_anchor,parent_anchor);
        rotate_vector(result.rotation,body->child_anchor,child_anchor);
        for(j=0;j<3;++j)result.position[j]=out[body->parent].position[j]+
            (parent_anchor[j]-child_anchor[j])/asset->metres_per_unit;
        if(!rd_pose_interpolate(&result,&result,0,out+i))return 0;
    }
    for(i=1;i<asset->bodies;++i){
        const rd_physics_body *body=asset->rig->bodies+i;
        double a[3],b[3],squared=0;
        rotate_vector(out[body->parent].rotation,body->parent_anchor,a);
        rotate_vector(out[i].rotation,body->child_anchor,b);
        for(j=0;j<3;++j){double d=(out[body->parent].position[j]-out[i].position[j])*
            asset->metres_per_unit+a[j]-b[j];squared+=d*d;}
        squared=sqrt(squared);if(!finite_value(squared))return 0;
#ifdef RD_TRACKING_DIAGNOSTICS
        if(squared>diagnostic_hierarchy_gap)diagnostic_hierarchy_gap=squared;
#endif
    }

#ifdef RD_TRACKING_DIAGNOSTICS
    ++diagnostic_hierarchy_calls;
#endif
    return 1;
}
int rd_runtime_interpolate_pose(const rd_runtime_asset *asset,const rd_skin_pose *first,
    const rd_skin_pose *last,double fraction,rd_skin_pose *out)
{
    if(!asset||!first||!last||!out)return 0;
    return hierarchical_reference(asset,first,last,fraction,out);
}
static int follow_removed(const rd_runtime *r,const rd_runtime_actor *a,rd_skin_pose *poses)
{
    unsigned int i,j;(void)r;
    for(i=0;i<a->asset->bodies;++i)if(!(a->retained&(UINT32_C(1)<<i))){
        rd_skin_pose result;const rd_skin_pose *parent=poses+a->removed_parent[i],*relative=a->removed_relative+i;
        rotate_vector(parent->rotation,relative->position,result.position);
        for(j=0;j<3;++j)result.position[j]+=parent->position[j];
        quaternion_product(parent->rotation,relative->rotation,result.rotation);
        if(!rd_pose_interpolate(&result,&result,0,poses+i))return 0;
    }
    return 1;
}
static int read_simulated_pose(rd_runtime *r,rd_runtime_actor *a)
{
    unsigned int i;
    if(!rd_physics_read_actor(a->body,a->current,a->asset->bodies)||!follow_removed(r,a,a->current))return 0;
    if(rd_physics_actor_frozen(a->body)){
        rd_physics_initial state[RD_SKIN_MAX_BODIES];
        if(!rd_physics_read_initial(a->body,state,a->asset->bodies))return 0;
        a->held_time=r->clock.origin+(r->clock.ticks+1)*RD_STEP_SECONDS;
        rd_physics_actor_ages(a->body,&a->animation_age,&a->death_age);
        a->free_vertical=rd_physics_actor_vertical_free(a->body);
        a->free_horizontal=rd_physics_actor_horizontal_free(a->body);
        a->frozen_tracking=r->tuning.animation_tracking&&r->tuning.animation>0&&!a->free_ragdoll&&a->motion_valid;
        a->dormant_motion_valid=0;a->waking=0;a->wake_until=0;
        a->frozen_at=(r->clock.ticks+1)*RD_STEP_SECONDS;
        for(i=0;i<a->asset->bodies;++i)if(a->retained&(UINT32_C(1)<<i))
            if(!rd_physics_read_body_stats(a->body,i,a->frozen_stats+i))return 0;
        a->cache_scene=0;a->frozen=1;
        if(!dormant_proxy(r,a,state))return 0;
        rd_physics_remove_actor(r->world,a->body);a->body=NULL;
    }
    return 1;
}
static int read_rigid_pose(rd_runtime *r,rd_runtime_actor *a)
{
    rd_physics_initial state[RD_SKIN_MAX_BODIES];unsigned int i;int sleeping,moved=0;
    sleeping=a->dormant&&rd_physics_rigid_sleeping(a->dormant);
    if(sleeping&&a->rigid_sleep_synced)return 1;
    if(!rd_physics_read_rigid(a->dormant,state,a->asset->bodies))return 0;
    for(i=0;i<a->asset->bodies;++i){rd_physics_body_stats *s=a->frozen_stats+i;
        const double *v=state[i].linear_velocity,*w=state[i].angular_velocity;
        if(memcmp(a->current+i,&state[i].pose,sizeof(rd_skin_pose))){a->cache_scene=0;moved=1;}
        a->current[i]=state[i].pose;if(!(a->retained&(1u<<i)))continue;
        s->current_speed=sqrt(v[0]*v[0]+v[1]*v[1]+v[2]*v[2]);
        s->current_angular_speed=sqrt(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]);
        if(s->current_angular_speed>s->peak_angular_speed){s->peak_angular_speed=s->current_angular_speed;
            s->peak_angular_age=a->animation_age+(r->clock.ticks+1)*RD_STEP_SECONDS-a->frozen_at;}
    }
    if(!follow_removed(r,a,a->current))return 0;
    a->rigid_sleep_synced=sleeping&&!moved;
    return 1;
}
static int asset_suppresses_live_mesh_morph(const rd_runtime_actor *a);

static void snapshot_tracking_bind(const rd_runtime *r,rd_runtime_actor *a)
{
    const rd_runtime_asset *asset=a->asset;
    rd_skin_pose reference[RD_SKIN_MAX_BODIES];
    rd_model_transform animated;
    const rd_snapshot_motion *motion=NULL;
    rd_prepared_transform pt;
    double time,f=0,scale=asset->metres_per_unit;
    unsigned int pi,j,k;
    int was_tracking=!asset_suppresses_live_mesh_morph(a)&&
        (a->frozen?a->frozen_tracking:(r->tuning.animation_tracking&&r->tuning.animation>0&&!a->free_ragdoll&&a->motion_valid));
    if(!was_tracking)return;
    time=a->frozen?a->held_time:r->clock.origin+
        (r->clock.ticks?r->clock.ticks-1+r->fraction:0)*RD_STEP_SECONDS;
    if(!animation_sample(r,a,time,reference,&animated,&f,&motion)||!motion)return;
    if(!rd_transform_prepare(&animated,&pt))return;
    memcpy(a->bind,reference,asset->bodies*sizeof *reference);
    a->sample.transform=animated;
    a->sample.old_frame=motion->previous_frame;
    a->sample.frame=motion->frame;
    a->sample.fraction=f;
    for(pi=0;pi<3;++pi){
        const rd_runtime_part *p=asset->parts+pi;
        const unsigned char *raw=(const unsigned char *)a->models[p->slot],*old,*next;
        float old_frame[6],next_frame[6];
        if(!(a->parts&(1u<<p->slot))||!raw)continue;
        if(p->slot==0&&a->alt_head){
            int alt_hd=mdx_is_hd_frame(a->alt_head_frame_size,a->alt_head_vertices);
            old=raw+a->alt_head_frames_offset+(size_t)motion->previous_frame*a->alt_head_frame_size;
            next=raw+a->alt_head_frames_offset+(size_t)motion->frame*a->alt_head_frame_size;
            memcpy(old_frame,old,sizeof old_frame);memcpy(next_frame,next,sizeof next_frame);
            for(j=0;j<a->alt_head_vertices;++j){
                double vo[3],vn[3],local[3],world[3];
                decode_mdx_frame_vert(old,old_frame,j,a->alt_head_vertices,alt_hd,vo);
                decode_mdx_frame_vert(next,next_frame,j,a->alt_head_vertices,alt_hd,vn);
                for(k=0;k<3;++k)local[k]=(1-f)*vo[k]+f*vn[k];
                if(rd_prepared_model_to_world(&pt,local,world))
                    for(k=0;k<3;++k)a->alt_head_bind[j][k]=world[k]*scale;
            }
            continue;
        }
        {
            int part_hd=mdx_is_hd_frame(p->frame_size,p->vertices);
            unsigned int vi;
            old=raw+p->frames_offset+(size_t)motion->previous_frame*p->frame_size;
            next=raw+p->frames_offset+(size_t)motion->frame*p->frame_size;
            memcpy(old_frame,old,sizeof old_frame);memcpy(next_frame,next,sizeof next_frame);
            for(vi=0;vi<p->vertices;++vi){
                double vo[3],vn[3],local[3],world[3];
                j=p->first_vertex+vi;
                decode_mdx_frame_vert(old,old_frame,vi,p->vertices,part_hd,vo);
                decode_mdx_frame_vert(next,next_frame,vi,p->vertices,part_hd,vn);
                for(k=0;k<3;++k)local[k]=(1-f)*vo[k]+f*vn[k];
                if(rd_prepared_model_to_world(&pt,local,world))
                    for(k=0;k<3;++k)a->bind_vertices[j][k]=world[k]*scale;
            }
        }
    }
}

int rd_runtime_visibility(rd_runtime *r,const rd_entity_key *key,const uint32_t hidden[3])
{
    rd_runtime_actor *a;rd_skin_pose relative[RD_SKIN_MAX_BODIES];unsigned int parents[RD_SKIN_MAX_BODIES],i;
    uint32_t retained,needed,newly_removed=0;
    if(!r||r->failed||!key)return 0;
    if((a=find(r,key))==NULL||(!a->body&&!a->frozen))return 0;
    if(!visibility_state(a->asset,hidden,&retained,&needed))return -1;
    if((retained&~a->retained)||(needed&~a->parts))return -1;
    if(retained==a->retained&&!memcmp(hidden,a->hidden,sizeof a->hidden))return 1;
    /* Preserve the exact boundary poses. Removed skin influences subsequently
     * follow their closest surviving ancestor, without a collider or motor.
     * Recompute all removed relatives when another ancestor disappears. */
    if(retained!=a->retained){
        newly_removed=a->retained&~retained;
        for(i=0;i<a->asset->bodies;++i)if(!(retained&(UINT32_C(1)<<i))){
            int parent=a->asset->rig->bodies[i].parent;
            while(parent>=0&&!(retained&(UINT32_C(1)<<parent)))parent=a->asset->rig->bodies[parent].parent;
            if(parent<0||!relative_pose(a->current+parent,a->current+i,relative+i))return -1;
            parents[i]=(unsigned int)parent;
        }
        if(a->body&&!rd_physics_keep_bodies(a->body,retained))return -1;
        for(i=0;i<a->asset->bodies;++i)if(!(retained&(UINT32_C(1)<<i))){
            a->removed_relative[i]=relative[i];a->removed_parent[i]=parents[i];
        }
        a->retained=retained;
        if(a->body&&newly_removed){
            /* Subtle momentum-preserving stump recoil at each newly severed joint. */
            for(i=1;i<a->asset->bodies;++i)if((newly_removed&(UINT32_C(1)<<i))){
                int p=a->asset->rig->bodies[i].parent;
                if(p>=0&&(retained&(UINT32_C(1)<<(unsigned int)p))){
                    double dir[3],dlen,anchor_off[3],pt[3],recoil[3];
                    unsigned int k;
                    for(k=0;k<3;++k)dir[k]=a->current[p].position[k]-a->current[i].position[k];
                    dlen=sqrt(dir[0]*dir[0]+dir[1]*dir[1]+dir[2]*dir[2]);
                    if(dlen>1e-5){
                        rotate_vector(a->current[p].rotation,a->asset->rig->bodies[i].parent_anchor,anchor_off);
                        for(k=0;k<3;++k){
                            pt[k]=a->current[p].position[k]+anchor_off[k]*(1+a->sample.transform.scale);
                            recoil[k]=(dir[k]/dlen)*2.5;
                        }
                        rd_physics_impulse(a->body,(unsigned int)p,pt,recoil,1);
                    }
                }
            }
        }
        if(a->frozen&&!a->sinking&&!dormant_proxy(r,a,NULL))return -1;
        if(a->body&&!rd_physics_set_rolling_friction(a->body,actor_rolling(r,a)))return -1;
    }
    memcpy(a->hidden,hidden,sizeof a->hidden);
    if(!a->free_ragdoll&&count_lost_limbs(a->asset,hidden)>=2u){
        snapshot_tracking_bind(r,a);
        a->free_ragdoll=1;
        if(a->body&&!apply_actor_tuning(r,a))return -1;
        if(a->frozen)a->frozen_tracking=0;
    }
    a->cache_scene=0;return 1;
}
uint32_t rd_runtime_body_mask(const rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a;return r&&key&&(a=find(r,key))!=NULL&&(a->body||a->frozen)?a->retained:0;
}
int rd_runtime_actor_free_ragdoll(const rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a;return r&&key&&(a=find(r,key))!=NULL&&(a->body||a->frozen)?a->free_ragdoll:0;
}
int rd_runtime_shot(rd_runtime *r,const rd_shot_event *event)
{
    unsigned int i;double span=0;
    if(!r||r->failed||!event||event->version!=RD_BRIDGE_VERSION||event->bytes!=sizeof *event||
       !event->epoch||(r->epoch&&r->epoch!=event->epoch)||!event->sequence||event->sequence<=r->last_shot||
       !finite_value(event->kick)||event->kick<0||event->vertical_kick_valid>1||
       (event->vertical_kick_valid&&!finite_value(event->vertical_kick))||
       (event->kick==0&&(!event->vertical_kick_valid||event->vertical_kick==0)))return 0;
    for(i=0;i<3;++i){double d=(double)event->end[i]-event->start[i];
        if(!finite_value(event->start[i])||!finite_value(event->end[i]))return 0;span+=d*d;}
    if(!(span>1e-12&&span<=1e12))return 0;
    r->epoch=event->epoch;r->last_shot=event->sequence;
    if(r->shot_count==RD_SHOT_CAPACITY){++r->impulses.dropped;return 0;}
    r->shots[r->shot_count].event=*event;r->shots[r->shot_count].scene=r->scene;
    ++r->shot_count;++r->impulses.queued;return 1;
}
void rd_runtime_impulses(const rd_runtime *r,rd_runtime_impulse_stats *stats)
{if(r&&stats)*stats=r->impulses;}
static double make_impulse(const rd_runtime *r,const rd_runtime_actor *a,double kick,double vertical_kick,const double *direction,int radial,double *impulse,double *vertical)
{
    double length=0,size,scale=1,away=r->impulse_gain,up=r->impulse_vertical;unsigned int i;
    const rd_runtime_fade *f;unsigned int idx;
    if(a){
        for(idx=0;idx<r->fade_count;++idx)if(r->fades[idx].has_impulse&&fade_matches(r->fades+idx,a)){
            away=r->fades[idx].impulse_away;up=r->fades[idx].impulse_vertical;idx=UINT_MAX;break;}
        if(idx!=UINT_MAX)for(f=r->extra_fades;f;f=f->next)if(f->has_impulse&&fade_matches(f,a)){
            away=f->impulse_away;up=f->impulse_vertical;break;}
    }else if(away==0.0&&up==0.0){
        away=0.5;
    }
    for(i=0;i<3;++i)length+=direction[i]*direction[i];length=sqrt(length);
    if(!finite_value(kick)||kick<0||!finite_value(vertical_kick)||!finite_value(length)||length<=1e-12)return 0;
    for(i=0;i<3;++i)impulse[i]=(i==2?vertical_kick:kick)*(away*direction[i]/length+(i==2?up:0));
    size=sqrt(impulse[0]*impulse[0]+impulse[1]*impulse[1]+impulse[2]*impulse[2]);
    if(!finite_value(size)||size<=1e-12)return 0;
    if(size>r->impulse_maximum)scale=r->impulse_maximum/size;scale*=effective_impact_scale(r,radial);
    for(i=0;i<3;++i)impulse[i]*=scale;
    if(vertical)*vertical=vertical_kick*up*scale;return size*scale;
}
static int append_corpse_capsule(rd_corpse_geometry *out,const rd_runtime_asset *asset,
    unsigned int i,const rd_skin_pose *pose,double scale)
{
    rd_physics_body body=asset->rig->bodies[i];
    rd_skin_pose shape;
    rd_corpse_capsule *c=out->capsules+out->count;
    const double axis[3]={0,0,1};
    double world[3],radius,shaft,units=asset->metres_per_unit;
    unsigned int j;
    body.collider.radius*=scale;body.collider.shaft_length*=scale;
    body.radius*=scale;body.shaft_length*=scale;
    for(j=0;j<3;++j)body.collider.position[j]*=scale;
    if(!rd_physics_collider_pose(&body,pose,&shape,&radius,&shaft))return 0;
    rotate_vector(shape.rotation,axis,world);c->radius=(float)(radius/units);c->body=i;
    if(asset->damage_regions){c->part=asset->damage_regions[i].slot;c->subobject=asset->damage_regions[i].subobject;}
    else{c->part=i==2?0:i==1||(i>=3&&i<=8)?2:1;
        c->subobject=i>=3&&i<=5?i-2:i>=6&&i<=8?i-2:i>=9&&i<=11?i-8:i>=12?i-8:0;}
    for(j=0;j<3;++j){float low,high;
        c->first[j]=(float)((shape.position[j]-world[j]*shaft*.5)/units);
        c->last[j]=(float)((shape.position[j]+world[j]*shaft*.5)/units);
        low=(c->first[j]<c->last[j]?c->first[j]:c->last[j])-c->radius;
        high=(c->first[j]>c->last[j]?c->first[j]:c->last[j])+c->radius;
        if(!out->count||low<out->minimum[j])out->minimum[j]=low;
        if(!out->count||high>out->maximum[j])out->maximum[j]=high;
    }
    ++out->count;
    return 1;
}
static int finish_corpse_geometry(rd_corpse_geometry *out)
{
    unsigned int j;
    for(j=0;j<3;++j)out->center[j]=(out->minimum[j]+out->maximum[j])*.5f;
    return out->count>0;
}
static int corpse_geometry(const rd_runtime *r,const rd_entity_key *key,rd_corpse_geometry *out,int at_birth)
{
    rd_runtime_actor *a=find(r,key);unsigned int i;
    if(!out||!a||r->failed||(!a->body&&!a->frozen)||(!at_birth&&a->birth_scene==r->scene))return 0;
    memset(out,0,sizeof *out);
    for(i=0;i<a->asset->bodies;++i)if(a->retained&(1u<<i)){
        rd_skin_pose pose;
        if(at_birth)pose=a->bind[i];
        else if(!rd_pose_interpolate(a->previous+i,a->current+i,r->fraction,&pose))return 0;
        if(!append_corpse_capsule(out,a->asset,i,&pose,1+a->sample.transform.scale))return 0;
    }
    return finish_corpse_geometry(out);
}
int rd_runtime_corpse_geometry(const rd_runtime *r,const rd_entity_key *key,rd_corpse_geometry *out)
{return corpse_geometry(r,key,out,0);}
int rd_runtime_birth_geometry(const rd_runtime *r,const rd_entity_key *key,rd_corpse_geometry *out)
{return corpse_geometry(r,key,out,1);}
int rd_runtime_opening_geometry(const rd_runtime *r,const rd_death_event *event,
    const char *const names[3],int frame,rd_corpse_geometry *out)
{
    const rd_runtime_asset *asset=rd_runtime_find_model_tuple(r,&event->key,event->rig,names);
    const rd_runtime_clip *clip=rd_runtime_asset_clip(asset,event->clip);
    const rd_skin_pose *local;
    rd_model_transform transform;
    unsigned int i,j;
    if(!out||!clip||r->failed)return 0;
    /* Use the lethal tick's pose when fitted. Some variants only fit a
     * subset of incoming living frames, so use their first death pose then. */
    local=rd_runtime_clip_pose(asset,clip,frame);
    if(!local)local=rd_runtime_clip_pose(asset,clip,(int)clip->first_frame);
    if(!local)return 0;
    memset(out,0,sizeof *out);
    transform.scale=event->scale;
    for(j=0;j<3;++j){
        transform.origin[j]=event->origin[j];
        transform.angles[j]=event->angles[j];
    }
    for(i=0;i<asset->bodies;++i){
        rd_skin_pose pose;
        if(!rd_model_pose_world(&transform,local+i,&pose))return 0;
        for(j=0;j<3;++j)pose.position[j]*=asset->metres_per_unit;
        if(!append_corpse_capsule(out,asset,i,&pose,1+transform.scale))return 0;
    }
    return finish_corpse_geometry(out);
}
static int point_hit(rd_runtime *r,rd_runtime_actor *a,const float *point,const float *direction,double kick,double vertical_kick,int queued,int radial)
{
    double p[3],d[3],impulse[3],closest[3],size,total=0;unsigned int i,body;
    if(!a||a->sinking||!point||!direction)return 0;
    for(i=0;i<3;++i){p[i]=point[i]*a->asset->metres_per_unit;d[i]=direction[i];
        if(!finite_value(p[i])||!finite_value(d[i]))return 0;}
    if(queued)++r->impulses.queued;size=make_impulse(r,NULL,kick,vertical_kick,d,radial,impulse,NULL);
    if(radial)redirect_radial_z(impulse,r->blast_z_to_xy);
    if(!(size>0))return 1;
    for(i=0;i<a->asset->bodies;++i)if(a->retained&(1u<<i))total+=a->asset->rig->bodies[i].mass;
    if(a->frozen){
        if(!a->dormant&&!dormant_proxy(r,a,NULL))return 0;
        if(r->wake_time>0&&total>0&&size/total>r->wake_speed){a->pending_wake=1;wake_dormant(r,a);}
    }
    if(a->frozen){
        double best=DBL_MAX;body=0;memcpy(closest,p,sizeof closest);
        for(i=0;i<a->asset->bodies;++i)if(a->retained&(1u<<i)){double distance=0;unsigned int j;
            for(j=0;j<3;++j){double delta=p[j]-a->current[i].position[j];distance+=delta*delta;}
            if(distance<best){best=distance;body=i;}}
        if(!rd_physics_rigid_impulse(a->dormant,p,impulse,radial))return 0;
    }else if(!a->body)return 0;
    else if(radial){
        if(!rd_physics_uniform_impulse(a->body,impulse))return 0;
        body=0;memcpy(closest,a->current[0].position,sizeof closest);
    }else if(!rd_physics_nearest_body(a->body,p,&body,closest)||!rd_physics_impulse(a->body,body,closest,impulse,0))return 0;
    if(impulse[2]!=0){a->free_vertical=1;if(a->body)rd_physics_actor_release_vertical(a->body);}
    if(radial&&(impulse[0]!=0||impulse[1]!=0)){a->free_horizontal=1;if(a->body)rd_physics_actor_release_horizontal(a->body);}
    if(a->body&&a->waking){double age;rd_physics_tuning t=actor_tuning(r,a);rd_physics_actor_ages(a->body,NULL,&age);
        a->wake_until=r->clock.ticks*RD_STEP_SECONDS+r->wake_time;t.freeze_time=age+r->wake_time;
        rd_physics_actor_tuning(a->body,&t);}
    if(total>0)for(i=0;i<3;++i)a->impact_velocity[i]+=impulse[i]/total;
    ++r->impulses.applied;r->impulses.last_key=a->key;r->impulses.last_body=body;
    r->impulses.last_impulse=size;memcpy(r->impulses.last_point,closest,sizeof closest);return 1;
}
int rd_runtime_hit(rd_runtime *r,const rd_entity_key *key,const float *point,const float *direction,double kick)
{return r&&!r->failed?point_hit(r,find(r,key),point,direction,kick,kick,1,0):0;}
int rd_runtime_blast_hit(rd_runtime *r,const rd_entity_key *key,const float *point,const float *direction,double kick)
{return r&&!r->failed?point_hit(r,find(r,key),point,direction,kick,kick,1,1):0;}
int rd_runtime_weapon_hit(rd_runtime *r,const rd_entity_key *key,const float *point,const float *direction,
    double kick,double vertical_kick,uint32_t radial)
{return r&&!r->failed&&radial<=1?point_hit(r,find(r,key),point,direction,kick,vertical_kick,1,(int)radial):0;}

typedef struct {rd_runtime *runtime;uint32_t limit;} rd_shot_filter;
static int shot_accept(const rd_physics_actor *body,void *context)
{
    rd_shot_filter *filter=(rd_shot_filter *)context;unsigned int i;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i){rd_runtime_actor *a=filter->runtime->actors[i];
        if(a&&a->body==body)return !a->sinking&&a->death_sequence&&a->death_sequence<=filter->limit;
    }
    return 0;
}
static void pending_wakes(rd_runtime *r)
{
    unsigned int i;for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]){
        rd_runtime_actor *a=r->actors[i];unsigned int body;double point[3],impulse[3];
        if(a->sinking){a->pending_wake=0;continue;}
        if(a->dormant&&rd_physics_dormant_hit(a->dormant,&body,point,impulse)&&r->wake_time>0)a->pending_wake=1;
        if(r->wake_time<=0)a->pending_wake=0;
        /* Rigid contact and queued shot impulses already changed its velocity.
         * Retry only articulation allocation; transfer that velocity once. */
        if(a->pending_wake)wake_dormant(r,a);
    }
}
static void apply_shots(rd_runtime *r,uint32_t scene)
{
    unsigned int i,j,count=0;
    for(i=0;i<r->shot_count;++i){
        const rd_shot_event *e=&r->shots[i].event;double start[3],end[3],impulse[3],span=0,size;
        rd_physics_ray_hit hit;rd_shot_filter filter;rd_runtime_actor *target=NULL;
        memset(&hit,0,sizeof hit);
        /* One complete scene must have offered the newly dead model parts
         * for capture. A killing ray excludes that death's sequence; later
         * shotgun pellets can include it without replaying the root kick. */
        if(scene<=r->shots[i].scene||scene-r->shots[i].scene<=1){r->shots[count++]=r->shots[i];continue;}
        for(j=0;j<3;++j){start[j]=e->start[j]*r->asset->metres_per_unit;
            end[j]=e->end[j]*r->asset->metres_per_unit;impulse[j]=end[j]-start[j];span+=impulse[j]*impulse[j];}
        span=sqrt(span);filter.runtime=r;filter.limit=e->death_sequence_limit;
        {int active_hit=span>1e-12&&rd_physics_trace_bodies_filtered(r->world,start,end,shot_accept,&filter,&hit);
         rd_runtime_actor *dormant=NULL;float best=active_hit?(float)(hit.distance/span):2,point[3],normal[3];
         for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&r->actors[j]->frozen&&!r->actors[j]->sinking&&
            r->actors[j]->death_sequence<=e->death_sequence_limit){
            rd_corpse_geometry geometry;float f;unsigned int index;
            if(rd_runtime_corpse_geometry(r,&r->actors[j]->key,&geometry)&&
                rd_corpse_trace(&geometry,e->start,e->end,0,&index,&f,normal)&&f<best){best=f;dormant=r->actors[j];}
         }
         if(dormant){float direction[3];for(j=0;j<3;++j){point[j]=e->start[j]+best*(e->end[j]-e->start[j]);direction[j]=e->end[j]-e->start[j];}
             if(!point_hit(r,dormant,point,direction,e->kick,e->vertical_kick_valid?e->vertical_kick:e->kick,0,0))++r->impulses.dropped;continue;}
         if(!active_hit){++r->impulses.missed;continue;}
        }
        for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&r->actors[j]->body==hit.actor){target=r->actors[j];break;}
        if(!target){++r->impulses.dropped;continue;}
        {double direction[3];for(j=0;j<3;++j)direction[j]=impulse[j];size=make_impulse(r,NULL,e->kick,e->vertical_kick_valid?e->vertical_kick:e->kick,direction,0,impulse,NULL);}
        if(size<=0){++r->impulses.missed;continue;}
        if(!rd_physics_impulse(hit.actor,hit.body,hit.point,impulse,0)){++r->impulses.dropped;continue;}
        if(target->waking){double age;rd_physics_tuning t=actor_tuning(r,target);rd_physics_actor_ages(target->body,NULL,&age);
            target->wake_until=r->clock.ticks*RD_STEP_SECONDS+r->wake_time;t.freeze_time=age+r->wake_time;
            if(!rd_physics_actor_tuning(target->body,&t)){++r->impulses.dropped;continue;}}
        if(impulse[2]!=0)rd_physics_actor_release_vertical(hit.actor);
        ++r->impulses.applied;r->impulses.last_shot=e->sequence;r->impulses.last_body=hit.body;
        r->impulses.last_impulse=size;memcpy(r->impulses.last_point,hit.point,sizeof hit.point);
        for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&r->actors[j]->body==hit.actor){
            r->impulses.last_key=r->actors[j]->key;break;}
    }
    r->shot_count=count;
}
static int all_movers_stationary(const rd_runtime *r,double t0,double t1)
{
    const rd_runtime_mover *m;
    for(m=r->movers;m;m=m->next){
        rd_skin_pose p0,p1,cur;
        double lin[3],ang[3],qdot0=0.0,qdot1=0.0;
        unsigned int k;
        if(!mover_sample(m,t0,&p0)||!mover_sample(m,t1,&p1)||
           !rd_physics_read_mover(r->world,m->body,&cur,lin,ang))return 0;
        for(k=0;k<3;++k){
            if(fabs(p0.position[k]-cur.position[k])>1e-9||
               fabs(p1.position[k]-cur.position[k])>1e-9||
               fabs(lin[k])>1e-9||fabs(ang[k])>1e-9)return 0;
        }
        for(k=0;k<4;++k){
            qdot0+=p0.rotation[k]*cur.rotation[k];
            qdot1+=p1.rotation[k]*cur.rotation[k];
        }
        if(fabs(qdot0)<1.0-1e-9||fabs(qdot1)<1.0-1e-9)return 0;
    }
    return 1;
}

static int evict_settled_actor_to_frozen(rd_runtime *r)
{
    rd_runtime_actor *best=NULL;
    double best_age=-1.0;
    unsigned int i,b;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i){
        rd_runtime_actor *cand=r->actors[i];
        double anim_age=0,death_age=0,max_spd=0;
        if(!cand||!cand->body||cand->frozen||cand->sinking)continue;
        rd_physics_actor_ages(cand->body,&anim_age,&death_age);
        /* Safeguard #1: never early-freeze freshly falling/upright corpses (< 0.6s or unsupported). */
        if(death_age<0.6)continue;
        if(!rd_physics_actor_sleeping(cand->body)&&!rd_physics_actor_supported(cand->body))continue;
        for(b=0;b<cand->asset->bodies;++b)if(cand->retained&(UINT32_C(1)<<b)){
            double lv[3],av[3],spd;
            if(rd_physics_body_motion(cand->body,b,lv,av)){
                spd=sqrt(lv[0]*lv[0]+lv[1]*lv[1]+lv[2]*lv[2]);
                if(spd>max_spd)max_spd=spd;
            }
        }
        if(max_spd>1.0)continue;
        if(death_age>best_age){best_age=death_age;best=cand;}
    }
    if(!best)return 0;
    rd_physics_freeze_actor_now(best->body);
    return read_simulated_pose(r,best);
}

int rd_runtime_frame(rd_runtime *r,double now,uint32_t scene)
{
    unsigned int steps,i,j,bodies=0;double fraction;
    if(!r||r->failed)return 0;
    r->last_frame_steps=0u;
    r->last_frame_substeps=0u;
    r->last_frame_skipped=0;
    if(!scene || (r->scene && scene<=r->scene)){
        r->failed=1;return 0;
    }
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&(r->actors[i]->body||r->actors[i]->dormant)){
        advance_animation_motion(r->actors[i],r->clock.origin+r->clock.ticks*RD_STEP_SECONDS);
        ++bodies;
    }
    if(!rd_clock_due(&r->clock,now,bodies?120:UINT_MAX,&steps,&fraction)){
        double gap=now-r->clock.origin-r->clock.ticks*RD_STEP_SECONDS;
        if(finite_value(now)&&finite_value(gap)&&gap>1){
            /* A menu, debugger, or renderer stall suspends cosmetic bodies.
             * Preserve poses and drive ages, reset interpolation, and report
             * the hold to the caller. Do not fall back or replay old deaths. */
            r->clock.origin=now-r->clock.ticks*RD_STEP_SECONDS;
            for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&(r->actors[i]->body||r->actors[i]->dormant))
                memcpy(r->actors[i]->previous,r->actors[i]->current,r->actors[i]->asset->bodies*sizeof(rd_skin_pose));
            r->impulses.dropped+=r->shot_count;r->shot_count=0;
            if(r->movers&&!movers_at(r,now,1)){r->failed=1;return 0;}
            r->fraction=0;r->scene=scene;return 2;
        }
        r->failed=1;return 0;
    }
    if(!bodies&&steps>120){
        /* A queued wake starts now, after the empty interval, rather than
         * solving a map-load/menu backlog with its newly allocated body. */
        r->clock.ticks+=steps;steps=0;
        if(r->movers&&!movers_at(r,r->clock.origin+r->clock.ticks*RD_STEP_SECONDS,1)){r->failed=1;return 0;}
    }
    if(bodies&&steps>6){
        r->clock.origin+=(steps-6)*RD_STEP_SECONDS;
        steps=6;
    }
    pending_wakes(r);apply_shots(r,scene);
    bodies=0;for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&(r->actors[i]->body||r->actors[i]->dormant))++bodies;
    /* No simulated object exists yet. Advance its empty clock without
     * repeatedly solving an empty world between map load and the first death. */
    if(!bodies){
        r->clock.ticks+=steps;
        if(r->movers&&!movers_at(r,r->clock.origin+r->clock.ticks*RD_STEP_SECONDS,1)){r->failed=1;return 0;}
        r->fraction=fraction;r->scene=scene;return 1;
    }
    if(steps>0&&all_movers_stationary(r,r->clock.origin+r->clock.ticks*RD_STEP_SECONDS,
        r->clock.origin+(r->clock.ticks+steps)*RD_STEP_SECONDS)&&rd_physics_world_sleeping(r->world)){
        int can_skip=1;
        for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&(r->actors[j]->body||r->actors[j]->dormant)){
            rd_runtime_actor *a=r->actors[j];
            if(a->pending_wake||a->waking){can_skip=0;break;}
            if(a->body){
                rd_physics_tuning t=actor_tuning(r,a);
                double anim_age=0,death_age=0;
                rd_physics_actor_ages(a->body,&anim_age,&death_age);
                if(t.freeze_time>0&&death_age+steps*RD_STEP_SECONDS>=t.freeze_time){can_skip=0;break;}
                if(t.animation_tracking&&!a->free_ragdoll&&a->motion_valid&&t.animation>0){
                    double active_end=t.animation_window?(t.fade_start+t.fade_duration):
                        (a->asset->rig->bodies[1].joint.relax_end*t.animation_time);
                    if(anim_age<active_end){can_skip=0;break;}
                }
            }else if(a->dormant){
                if(!((a->gravity.gravity1==1&&a->gravity.gravity2==1)||
                    rd_physics_rigid_age(a->dormant)>=a->gravity.time1+a->gravity.time2)){can_skip=0;break;}
            }
        }
        if(can_skip){
            rd_physics_advance_sleeping_ages(r->world,(double)steps*RD_STEP_SECONDS);
            for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&(r->actors[j]->body||r->actors[j]->dormant))
                memcpy(r->actors[j]->previous,r->actors[j]->current,r->actors[j]->asset->bodies*sizeof(rd_skin_pose));
            r->clock.ticks+=steps;steps=0;
            r->last_frame_skipped=1;
        }
    }
    for(i=0;i<steps;++i){
        if(r->movers&&!movers_at(r,r->clock.origin+(r->clock.ticks+1)*RD_STEP_SECONDS,0)){r->failed=1;return 0;}
        for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&(r->actors[j]->body||r->actors[j]->dormant)){
            rd_runtime_actor *a=r->actors[j];unsigned int axis;
            memcpy(a->previous,a->current,a->asset->bodies*sizeof(rd_skin_pose));
            if(a->body&&r->tuning.animation_tracking&&!a->free_ragdoll&&a->motion_valid){
                rd_skin_pose first[RD_SKIN_MAX_BODIES],last[RD_SKIN_MAX_BODIES];
                const rd_snapshot_motion *m0,*m1;rd_model_transform transform;
                double f0,f1,at=r->clock.origin+r->clock.ticks*RD_STEP_SECONDS;
                if(!animation_sample(r,a,at,first,&transform,&f0,&m0)){
                    retire_fault(r,a,RD_RUNTIME_FAULT_ANIMATION);continue;}
                for(axis=0;axis<3;++axis)if(axis==2?!a->free_vertical:(!a->authored_distances&&!a->carrier_only&&!a->free_horizontal))
                    a->impact_offset[axis]+=a->impact_velocity[axis]*RD_STEP_SECONDS;
                if(!animation_sample(r,a,at+RD_STEP_SECONDS,last,&transform,&f1,&m1)){
                    retire_fault(r,a,RD_RUNTIME_FAULT_ANIMATION);continue;}
                if(a->authored_distances&&(!authored_advance(a,m0,f0,m1,f1)||
                    !animation_sample(r,a,at+RD_STEP_SECONDS,last,&transform,&f1,NULL))){
                    retire_fault(r,a,RD_RUNTIME_FAULT_ANIMATION);continue;}
                if(!rd_physics_actor_reference(a->body,first,last)){
                    retire_fault(r,a,RD_RUNTIME_FAULT_ANIMATION);continue;}
            }
        }
        if(!rd_physics_tick_owned(r->world,retire_physics_fault,r)){r->failed=1;return 0;}
        ++r->last_frame_steps;
        r->last_frame_substeps+=rd_physics_last_substeps(r->world);
        for(j=0;j<RD_RUNTIME_MAX_ACTORS;++j)if(r->actors[j]&&(r->actors[j]->body||r->actors[j]->dormant)){
            rd_runtime_actor *a=r->actors[j];
            if(!(a->body?read_simulated_pose(r,a):read_rigid_pose(r,a)))retire_fault(r,a,RD_RUNTIME_FAULT_POSE);
            else advance_animation_motion(a,r->clock.origin+(r->clock.ticks+1)*RD_STEP_SECONDS);
        }
        ++r->clock.ticks;
        pending_wakes(r);
    }
    r->fraction=fraction;r->scene=scene;return 1;
}
static uint64_t hash_span(uint64_t hash,const unsigned char *data,uint32_t bytes)
{
    uint32_t i;for(i=0;i<bytes;++i){hash^=data[i];hash*=UINT64_C(1099511628211);}return hash;
}
static int model_matches(const rd_runtime_asset *asset,const rd_runtime_part *p,const char *name,const void *raw,uint32_t bytes,uint32_t count)
{
    const unsigned char *data=(const unsigned char *)raw;int32_t h[23];uint64_t hash;
    if(!p||!name||strcmp(p->name,name)||!raw||bytes!=p->bytes||bytes<sizeof h||count!=p->vertices)return 0;
    memcpy(h,raw,sizeof h);
    if(h[0]!=0x58504449||h[1]!=4||h[6]!=(int32_t)p->vertices||h[9]!=(int32_t)asset->frames||h[22]!=(int32_t)bytes||
       h[4]!=(int32_t)p->frame_size||h[15]!=(int32_t)p->frames_offset||
       h[16]!=(int32_t)p->commands_offset||h[8]!=(int32_t)p->command_words||h[17]!=(int32_t)p->metadata_offset||
       (uint64_t)p->frames_offset+asset->frames*(uint64_t)p->frame_size>bytes||
       (uint64_t)p->commands_offset+4*(uint64_t)p->command_words>bytes||
       (uint64_t)p->metadata_offset+4*(uint64_t)p->vertices>bytes)return 0;
    hash=hash_span(UINT64_C(14695981039346656037),data+p->frames_offset,asset->frames*p->frame_size);
    hash=hash_span(hash,data+p->commands_offset,4*p->command_words);
    hash=hash_span(hash,data+p->metadata_offset,4*p->vertices);
    return hash==p->immutable_hash;
}
typedef struct {
    double cost[6][6];
    double best_sum;
    double best_max;
    unsigned int cur[6];
    unsigned int best[6];
    unsigned char used[6];
} rd_perm6_search;
static void perm6_dfs(rd_perm6_search *s,unsigned int depth,double sum,double cur_max)
{
    unsigned int c;
    if(sum>=s->best_sum)return;
    if(depth==6u){
        s->best_sum=sum;s->best_max=cur_max;
        memcpy(s->best,s->cur,sizeof s->best);
        return;
    }
    for(c=0;c<6u;++c){
        double d,nm;
        if(s->used[c])continue;
        d=s->cost[depth][c];
        nm=d>cur_max?d:cur_max;
        s->used[c]=1u;s->cur[depth]=c;
        perm6_dfs(s,depth+1u,sum+d,nm);
        s->used[c]=0u;
    }
}
static int assign_limb_subobjects(const double subobj_cent[6][3],const int subobj_present[6],
    const rd_skin_pose *poses0,unsigned int body_base,unsigned int out_body_to_so[6])
{
    rd_perm6_search s;
    unsigned int bi,si,k;
    for(si=0;si<6u;++si)if(!subobj_present[si])return 0;
    memset(&s,0,sizeof s);
    s.best_sum=DBL_MAX;s.best_max=DBL_MAX;
    for(bi=0;bi<6u;++bi){
        for(si=0;si<6u;++si){
            double d2=0.0;
            for(k=0;k<3u;++k){
                double diff=subobj_cent[si][k]-poses0[body_base+bi].position[k];
                d2+=diff*diff;
            }
            s.cost[bi][si]=sqrt(d2);
        }
    }
    perm6_dfs(&s,0u,0.0,0.0);
    if(s.best_sum>=DBL_MAX||s.best_max>16.0)return 0;
    for(bi=0;bi<6u;++bi)out_body_to_so[bi]=1u+s.best[bi];
    return 1;
}
int rd_runtime_adapt_variant_mdx(rd_runtime *r,uint32_t rig,const rd_runtime_asset *base_variant,
    const float (*stock_rest_vertices)[3],const void *const raw[3],const uint32_t bytes[3])
{
    int32_t hdr[3][23];
    uint32_t vcount[3],fsize[3],fofs[3],cofs[3],cwords[3],mofs[3];
    int is_hd[3];
    unsigned int slot_idx,pi,i,j,k,f,b;
    uint32_t total_verts=0u,total_tris=0u;
    int all_stock=1;
    int asset_slot=-1;
    rd_owned_asset *owned=NULL;
    double (*custom_v0)[3]=NULL;
    double *shifts=NULL;
    const rd_runtime_part *stock_body,*stock_legs,*new_body,*new_legs;
    uint32_t stock_b0[RD_RUNTIME_MAX_VERTICES],stock_l0[RD_RUNTIME_MAX_VERTICES];
    uint32_t custom_b0[RD_RUNTIME_MAX_VERTICES],custom_l0[RD_RUNTIME_MAX_VERTICES];
    uint32_t nb0_s=0u,nl0_s=0u,nb0_c=0u,nl0_c=0u;
    unsigned int arm_so[6],leg_so[6];
    unsigned int body_so_to_body[8],legs_so_to_body[8];
    const rd_skin_pose *poses0;

    if(!r||r->failed||!rig||!base_variant||!raw||!bytes)return 0;
    if(base_variant->bodies!=15u||!base_variant->frames||base_variant->pose_indices)return 0;

    for(i=0;i<r->asset_count;++i){
        if(r->assets[i].rig==rig&&r->assets[i].asset==base_variant){asset_slot=(int)i;break;}
    }
    if(asset_slot<0)return 0;

    for(slot_idx=0;slot_idx<3u;++slot_idx){
        const rd_runtime_part *bp=part_for(base_variant,slot_idx);
        const unsigned char *data=(const unsigned char *)raw[slot_idx];
        uint32_t blen=bytes[slot_idx];
        if(!bp||!data||blen<sizeof hdr[slot_idx])return 0;
        memcpy(hdr[slot_idx],data,sizeof hdr[slot_idx]);
        if(hdr[slot_idx][0]!=0x58504449||hdr[slot_idx][1]!=4||
           hdr[slot_idx][6]<=0||hdr[slot_idx][9]!=(int32_t)base_variant->frames||
           hdr[slot_idx][22]!=(int32_t)blen)return 0;
        vcount[slot_idx]=(uint32_t)hdr[slot_idx][6];
        if(!stock_rest_vertices&&vcount[slot_idx]!=bp->vertices)return 0;
        fsize[slot_idx]=(uint32_t)hdr[slot_idx][4];
        fofs[slot_idx]=(uint32_t)hdr[slot_idx][15];
        cofs[slot_idx]=(uint32_t)hdr[slot_idx][16];
        cwords[slot_idx]=(uint32_t)hdr[slot_idx][8];
        mofs[slot_idx]=(uint32_t)hdr[slot_idx][17];
        if(fsize[slot_idx]!=40u+4u*vcount[slot_idx]&&fsize[slot_idx]!=40u+7u*vcount[slot_idx])return 0;
        is_hd[slot_idx]=mdx_is_hd_frame(fsize[slot_idx],vcount[slot_idx]);
        if((uint64_t)fofs[slot_idx]+(uint64_t)base_variant->frames*(uint64_t)fsize[slot_idx]>blen||
           (uint64_t)cofs[slot_idx]+4u*(uint64_t)cwords[slot_idx]>blen||
           (uint64_t)mofs[slot_idx]+4u*(uint64_t)vcount[slot_idx]>blen)return 0;
        if(!model_matches(base_variant,bp,bp->name,data,blen,vcount[slot_idx]))all_stock=0;
        total_verts+=vcount[slot_idx];
    }
    if(all_stock)return 1;
    if(!total_verts||total_verts>RD_RUNTIME_MAX_VERTICES)return 0;

    /* Pass 1: count emitted triangles across all 3 parts' glcmds. */
    for(pi=0;pi<3u;++pi){
        uint32_t s=base_variant->parts[pi].slot;
        const unsigned char *data=(const unsigned char *)raw[s];
        uint32_t p=cofs[s],end=cofs[s]+cwords[s]*4u;
        while(p+4u<=end){
            int32_t cnt=0,obj=0;uint32_t n;
            memcpy(&cnt,data+p,4);p+=4u;
            if(!cnt)break;
            if(p+4u>end)return 0;
            memcpy(&obj,data+p,4);p+=4u;
            n=(uint32_t)(cnt<0?-cnt:cnt);
            if(obj<0||obj>=8||p+n*12u>end)return 0;
            if(n>=3u)total_tris+=(n-2u);
            p+=n*12u;
        }
    }
    if(!total_tris||total_tris>4096u)return 0;

    owned=(rd_owned_asset *)calloc(1,sizeof *owned);
    custom_v0=(double (*)[3])calloc(total_verts,sizeof *custom_v0);
    shifts=(double *)calloc((size_t)base_variant->frames*3u,sizeof *shifts);
    if(!owned||!custom_v0||!shifts)goto fail;

    owned->poses=(rd_skin_pose *)calloc((size_t)base_variant->frames*base_variant->bodies,sizeof *owned->poses);
    owned->weights=(double *)calloc((size_t)total_verts*base_variant->bodies,sizeof *owned->weights);
    owned->faces=(uint32_t *)calloc((size_t)total_tris*3u,sizeof *owned->faces);
    owned->normal_groups=(uint32_t *)calloc(total_verts,sizeof *owned->normal_groups);
    owned->vertex_objects=(uint32_t *)calloc(total_verts,sizeof *owned->vertex_objects);
    owned->face_parts=(uint32_t *)calloc(total_tris,sizeof *owned->face_parts);
    owned->face_objects=(uint32_t *)calloc(total_tris,sizeof *owned->face_objects);
    owned->regions=(rd_runtime_region *)calloc(5u,sizeof *owned->regions);
    owned->damage_regions=(rd_runtime_damage_region *)calloc(base_variant->bodies,sizeof *owned->damage_regions);
    if(!owned->poses||!owned->weights||!owned->faces||!owned->normal_groups||
       !owned->vertex_objects||!owned->face_parts||!owned->face_objects||
       !owned->regions||!owned->damage_regions)goto fail;

    owned->asset=*base_variant;
    owned->asset.vertices=total_verts;
    owned->asset.triangles=total_tris;
    owned->asset.poses=owned->poses;
    owned->asset.weights=owned->weights;
    owned->asset.faces=owned->faces;
    owned->asset.normal_groups=owned->normal_groups;
    owned->asset.vertex_objects=owned->vertex_objects;
    owned->asset.face_parts=owned->face_parts;
    owned->asset.face_objects=owned->face_objects;
    owned->asset.region_count=5u;
    owned->asset.regions=owned->regions;
    owned->asset.damage_regions=owned->damage_regions;

    /* Pass 2: populate part descriptors, hashes, vertex_objects, faces, and frame-0 verts. */
    {
        uint32_t v_off=0u,t_off=0u;
        for(pi=0;pi<3u;++pi){
            uint32_t s=base_variant->parts[pi].slot;
            const unsigned char *data=(const unsigned char *)raw[s];
            rd_runtime_part *np=&owned->asset.parts[pi];
            uint32_t p=cofs[s],end=cofs[s]+cwords[s]*4u;
            uint64_t hash;
            float f0_xf[6];
            const unsigned char *f0_ptr=data+fofs[s];

            np->name=base_variant->parts[pi].name;
            np->slot=s;
            np->first_vertex=v_off;
            np->vertices=vcount[s];
            np->bytes=bytes[s];
            np->frame_size=fsize[s];
            np->frames_offset=fofs[s];
            np->commands_offset=cofs[s];
            np->command_words=cwords[s];
            np->metadata_offset=mofs[s];
            hash=hash_span(UINT64_C(14695981039346656037),data+fofs[s],base_variant->frames*fsize[s]);
            hash=hash_span(hash,data+cofs[s],4u*cwords[s]);
            hash=hash_span(hash,data+mofs[s],4u*vcount[s]);
            np->immutable_hash=hash;

            while(p+4u<=end){
                int32_t cnt=0,obj=0;uint32_t n,m,prev0=0u,prev1=0u;int fan;
                memcpy(&cnt,data+p,4);p+=4u;
                if(!cnt)break;
                fan=(cnt<0);n=(uint32_t)(fan?-cnt:cnt);
                memcpy(&obj,data+p,4);p+=4u;
                for(m=0;m<n;++m){
                    int32_t vi=0;uint32_t gv;
                    memcpy(&vi,data+p+8u,4);p+=12u;
                    if(vi<0||(uint32_t)vi>=vcount[s])goto fail;
                    gv=v_off+(uint32_t)vi;
                    owned->vertex_objects[gv]|=(1u<<(uint32_t)obj);
                    if(m==0u)prev0=gv;
                    else if(m==1u)prev1=gv;
                    else{
                        if(t_off>=total_tris)goto fail;
                        if(fan){
                            owned->faces[3u*t_off+0u]=prev0;
                            owned->faces[3u*t_off+1u]=prev1;
                            owned->faces[3u*t_off+2u]=gv;
                            prev1=gv;
                        }else{
                            if((m&1u)==0u){
                                owned->faces[3u*t_off+0u]=prev0;
                                owned->faces[3u*t_off+1u]=prev1;
                                owned->faces[3u*t_off+2u]=gv;
                            }else{
                                owned->faces[3u*t_off+0u]=prev1;
                                owned->faces[3u*t_off+1u]=prev0;
                                owned->faces[3u*t_off+2u]=gv;
                            }
                            prev0=prev1;prev1=gv;
                        }
                        owned->face_parts[t_off]=s;
                        owned->face_objects[t_off]=(1u<<(uint32_t)obj);
                        ++t_off;
                    }
                }
            }
            memcpy(f0_xf,f0_ptr,sizeof f0_xf);
            for(i=0;i<vcount[s];++i){
                uint32_t gv=v_off+i;
                owned->normal_groups[gv]=gv;
                if(!owned->vertex_objects[gv]){
                    uint32_t vinfo=0u;
                    memcpy(&vinfo,data+mofs[s]+i*4u,4);
                    owned->vertex_objects[gv]=(vinfo&0xffu)?(vinfo&0xffu):1u;
                }
                decode_mdx_frame_vert(f0_ptr,f0_xf,i,vcount[s],is_hd[s],custom_v0[gv]);
            }
            v_off+=vcount[s];
        }
        if(t_off!=total_tris)goto fail;
    }

    if(!stock_rest_vertices){
        /* Same-vertex-count recompiled MDX variant (e.g. main/players/male_vip vs crash/pak1.pak):
         * preserve calibrated poses, weights, regions, and damage map while adopting VFS MDX hashes & glcmds. */
        memcpy(owned->poses,base_variant->poses,(size_t)base_variant->frames*base_variant->bodies*sizeof *owned->poses);
        memcpy(owned->weights,base_variant->weights,(size_t)total_verts*base_variant->bodies*sizeof *owned->weights);
        if(base_variant->region_count>5u)goto fail;
        owned->asset.region_count=base_variant->region_count;
        memcpy(owned->regions,base_variant->regions,(size_t)base_variant->region_count*sizeof *owned->regions);
        if(base_variant->damage_regions){
            memcpy(owned->damage_regions,base_variant->damage_regions,
                (size_t)base_variant->bodies*sizeof *owned->damage_regions);
        }else{
            free(owned->damage_regions);
            owned->damage_regions=NULL;
            owned->asset.damage_regions=NULL;
        }
        if(!valid_asset(&owned->asset))goto fail;
        owned->next=r->owned_assets;
        r->owned_assets=owned;
        r->assets[asset_slot].asset=&owned->asset;
        free(custom_v0);free(shifts);
        return 2;
    }

    /* Pass 3: collect torso (body so0) and pelvis (legs so0) vertex lists to track per-frame shift. */
    stock_body=part_for(base_variant,2u);
    stock_legs=part_for(base_variant,1u);
    new_body=part_for(&owned->asset,2u);
    new_legs=part_for(&owned->asset,1u);
    if(!stock_body||!stock_legs||!new_body||!new_legs)goto fail;

    for(i=0;i<stock_body->vertices;++i)
        if(base_variant->vertex_objects[stock_body->first_vertex+i]&1u)
            stock_b0[nb0_s++]=stock_body->first_vertex+i;
    for(i=0;i<stock_legs->vertices;++i)
        if(base_variant->vertex_objects[stock_legs->first_vertex+i]&1u)
            stock_l0[nl0_s++]=stock_legs->first_vertex+i;
    for(i=0;i<new_body->vertices;++i)
        if(owned->vertex_objects[new_body->first_vertex+i]&1u)
            custom_b0[nb0_c++]=i;
    for(i=0;i<new_legs->vertices;++i)
        if(owned->vertex_objects[new_legs->first_vertex+i]&1u)
            custom_l0[nl0_c++]=i;
    if(!nb0_s||!nl0_s||!nb0_c||!nl0_c)goto fail;

    poses0=base_variant->poses;
    for(f=0;f<base_variant->frames;++f){
        const rd_skin_pose *pf=base_variant->poses+(size_t)f*base_variant->bodies;
        rd_skin_prepared sp;
        double sb[3]={0,0,0},sl[3]={0,0,0},cb[3]={0,0,0},cl[3]={0,0,0};
        const unsigned char *bf_ptr=(const unsigned char *)raw[2]+fofs[2]+(size_t)f*fsize[2];
        const unsigned char *lf_ptr=(const unsigned char *)raw[1]+fofs[1]+(size_t)f*fsize[1];
        float bf_xf[6],lf_xf[6];
        double sh[3];

        if(!rd_skin_prepare(base_variant->bodies,poses0,pf,&sp))goto fail;
        for(i=0;i<nb0_s;++i){
            double rv[3]={stock_rest_vertices[stock_b0[i]][0],stock_rest_vertices[stock_b0[i]][1],stock_rest_vertices[stock_b0[i]][2]};
            double out[3];
            if(!rd_skin_vertex_prepared(rv,NULL,base_variant->weights+(size_t)stock_b0[i]*base_variant->bodies,
                base_variant->bodies,&sp,out,NULL))goto fail;
            for(k=0;k<3u;++k)sb[k]+=out[k];
        }
        for(i=0;i<nl0_s;++i){
            double rv[3]={stock_rest_vertices[stock_l0[i]][0],stock_rest_vertices[stock_l0[i]][1],stock_rest_vertices[stock_l0[i]][2]};
            double out[3];
            if(!rd_skin_vertex_prepared(rv,NULL,base_variant->weights+(size_t)stock_l0[i]*base_variant->bodies,
                base_variant->bodies,&sp,out,NULL))goto fail;
            for(k=0;k<3u;++k)sl[k]+=out[k];
        }
        memcpy(bf_xf,bf_ptr,sizeof bf_xf);
        memcpy(lf_xf,lf_ptr,sizeof lf_xf);
        for(i=0;i<nb0_c;++i){
            double out[3];
            decode_mdx_frame_vert(bf_ptr,bf_xf,custom_b0[i],vcount[2],is_hd[2],out);
            for(k=0;k<3u;++k)cb[k]+=out[k];
        }
        for(i=0;i<nl0_c;++i){
            double out[3];
            decode_mdx_frame_vert(lf_ptr,lf_xf,custom_l0[i],vcount[1],is_hd[1],out);
            for(k=0;k<3u;++k)cl[k]+=out[k];
        }
        for(k=0;k<3u;++k){
            sh[k]=0.5*((cb[k]/(double)nb0_c-sb[k]/(double)nb0_s)+(cl[k]/(double)nl0_c-sl[k]/(double)nl0_s));
            if(!finite_value(sh[k]))goto fail;
            shifts[f*3u+k]=sh[k];
        }
        for(b=0;b<base_variant->bodies;++b){
            rd_skin_pose *dst=owned->poses+(size_t)f*base_variant->bodies+b;
            *dst=pf[b];
            for(k=0;k<3u;++k)dst->position[k]+=sh[k];
        }
    }

    /* Pass 4: auto-detect subobject -> limb body permutation on frame 0 (shifted to stock frame-0 space). */
    for(slot_idx=1u;slot_idx<=2u;++slot_idx){
        const rd_runtime_part *np=part_for(&owned->asset,slot_idx);
        double cents[6][3];
        int present[6]={0,0,0,0,0,0};
        unsigned int counts[6]={0,0,0,0,0,0};
        unsigned int so;
        memset(cents,0,sizeof cents);
        for(i=0;i<np->vertices;++i){
            uint32_t gv=np->first_vertex+i;
            uint32_t mask=owned->vertex_objects[gv];
            for(so=1u;so<=6u;++so){
                if(mask&(1u<<so)){
                    for(k=0;k<3u;++k)cents[so-1u][k]+=custom_v0[gv][k]-shifts[k];
                    ++counts[so-1u];
                }
            }
        }
        for(so=0;so<6u;++so){
            if(counts[so]>0u){
                for(k=0;k<3u;++k)cents[so][k]/=(double)counts[so];
                present[so]=1;
            }
        }
        if(slot_idx==2u){
            if(!assign_limb_subobjects(cents,present,poses0,3u,arm_so))goto fail;
        }else{
            if(!assign_limb_subobjects(cents,present,poses0,9u,leg_so))goto fail;
        }
    }

    for(i=0;i<8u;++i){body_so_to_body[i]=1u;legs_so_to_body[i]=0u;}
    for(i=0;i<6u;++i){
        body_so_to_body[arm_so[i]]=3u+i;
        legs_so_to_body[leg_so[i]]=9u+i;
    }

    owned->damage_regions[0].slot=1u;owned->damage_regions[0].subobject=0u;
    owned->damage_regions[1].slot=2u;owned->damage_regions[1].subobject=0u;
    owned->damage_regions[2].slot=0u;owned->damage_regions[2].subobject=0u;
    for(i=0;i<6u;++i){
        owned->damage_regions[3u+i].slot=2u;owned->damage_regions[3u+i].subobject=arm_so[i];
        owned->damage_regions[9u+i].slot=1u;owned->damage_regions[9u+i].subobject=leg_so[i];
    }

    owned->regions[0].slot=0u;owned->regions[0].hidden_objects=1u;owned->regions[0].body_mask=UINT32_C(1)<<2;
    owned->regions[1].slot=2u;
    owned->regions[1].hidden_objects=(1u<<arm_so[0])|(1u<<arm_so[1])|(1u<<arm_so[2]);
    owned->regions[1].body_mask=(UINT32_C(1)<<3)|(UINT32_C(1)<<4)|(UINT32_C(1)<<5);
    owned->regions[2].slot=2u;
    owned->regions[2].hidden_objects=(1u<<arm_so[3])|(1u<<arm_so[4])|(1u<<arm_so[5]);
    owned->regions[2].body_mask=(UINT32_C(1)<<6)|(UINT32_C(1)<<7)|(UINT32_C(1)<<8);
    owned->regions[3].slot=1u;
    owned->regions[3].hidden_objects=(1u<<leg_so[0])|(1u<<leg_so[1])|(1u<<leg_so[2]);
    owned->regions[3].body_mask=(UINT32_C(1)<<9)|(UINT32_C(1)<<10)|(UINT32_C(1)<<11);
    owned->regions[4].slot=1u;
    owned->regions[4].hidden_objects=(1u<<leg_so[3])|(1u<<leg_so[4])|(1u<<leg_so[5]);
    owned->regions[4].body_mask=(UINT32_C(1)<<12)|(UINT32_C(1)<<13)|(UINT32_C(1)<<14);

    /* Pass 5: transfer smooth calibrated stock multi-bone weights on frame 0. */
    for(pi=0;pi<3u;++pi){
        const rd_runtime_part *np=&owned->asset.parts[pi];
        const rd_runtime_part *sp=part_for(base_variant,np->slot);
        if(!sp)goto fail;
        for(i=0;i<np->vertices;++i){
            uint32_t gv=np->first_vertex+i;
            double p0[3];
            double best_d2=DBL_MAX;
            uint32_t best_u=sp->first_vertex;
            double *dst_w=owned->weights+(size_t)gv*base_variant->bodies;
            double sum=0.0;
            for(k=0;k<3u;++k)p0[k]=custom_v0[gv][k]-shifts[k];
            for(j=0;j<sp->vertices;++j){
                uint32_t su=sp->first_vertex+j;
                double dx=p0[0]-(double)stock_rest_vertices[su][0];
                double dy=p0[1]-(double)stock_rest_vertices[su][1];
                double dz=p0[2]-(double)stock_rest_vertices[su][2];
                double d2=dx*dx+dy*dy+dz*dz;
                if(d2<best_d2){best_d2=d2;best_u=su;}
            }
            if(best_d2<=16.0){
                for(b=0;b<base_variant->bodies;++b){
                    dst_w[b]=base_variant->weights[(size_t)best_u*base_variant->bodies+b];
                    sum+=dst_w[b];
                }
            }
            if(sum<=1e-6){
                uint32_t mask=owned->vertex_objects[gv];
                unsigned int fallback_b=(np->slot==0u)?2u:((np->slot==2u)?1u:0u);
                unsigned int so;
                for(so=1u;so<=6u;++so){
                    if(mask&(1u<<so)){
                        fallback_b=(np->slot==2u)?body_so_to_body[so]:legs_so_to_body[so];
                        break;
                    }
                }
                for(b=0;b<base_variant->bodies;++b)dst_w[b]=0.0;
                dst_w[fallback_b]=1.0;
            }else{
                for(b=0;b<base_variant->bodies;++b)dst_w[b]/=sum;
            }
        }
    }

    if(!valid_asset(&owned->asset))goto fail;
    owned->next=r->owned_assets;
    r->owned_assets=owned;
    r->assets[asset_slot].asset=&owned->asset;
    free(custom_v0);free(shifts);
    return 2;

fail:
    free(custom_v0);free(shifts);
    free_owned_asset(owned);
    return 0;
}
static int prepare_initial(rd_runtime *r,rd_runtime_actor *a,const rd_runtime_clip *clip,
    const rd_scene_binding *binding,const rd_death_event *event,const rd_runtime_sample *sample,int early)
{
    const rd_snapshot_motion *m=&binding->motion;const rd_runtime_asset *asset=a->asset;
    const rd_skin_pose *motion_old,*motion_new,*sample_old,*sample_new;
    rd_model_transform old,next,visible=sample->transform;rd_skin_pose local;
    unsigned int i,j;double seconds,velocity_delta[3]={0};int snapped;(void)r;
    rd_skin_pose hierarchy[RD_SKIN_MAX_BODIES];
    if(!m->valid||m->tick<=m->previous_tick||m->tick-m->previous_tick!=1||
       m->frame<0||m->previous_frame<0||(unsigned int)m->frame>=asset->frames||
       (unsigned int)m->previous_frame>=asset->frames||sample->frame<0||sample->old_frame<0||
       (unsigned int)sample->frame>=asset->frames||(unsigned int)sample->old_frame>=asset->frames)return 0;
    /* When the renderer cuts to the death pose, the preceding living pose
     * supplies no limb motion. The snapshot transforms still carry entity
     * motion, and the killing impulse is applied separately. */
    snapped=sample->old_frame==sample->frame&&m->frame==sample->frame&&
        ((unsigned int)m->previous_frame<clip->first_frame||(unsigned int)m->previous_frame>clip->last_frame);
    motion_old=rd_runtime_clip_pose(asset,clip,snapped?m->frame:m->previous_frame);
    motion_new=rd_runtime_clip_pose(asset,clip,m->frame);
    sample_old=rd_runtime_clip_pose(asset,clip,sample->old_frame);sample_new=rd_runtime_clip_pose(asset,clip,sample->frame);
    if(!motion_old||!motion_new||!sample_old||!sample_new)return 0;
    for(i=0;i<3;++i){
        if(!finite_value(sample->pose_origin_offset[i]))return 0;
        visible.origin[i]+=sample->pose_origin_offset[i];
        old.origin[i]=m->previous_origin[i];old.angles[i]=m->previous_angles[i];
        next.origin[i]=m->origin[i];next.angles[i]=m->angles[i];}
    old.scale=m->previous_scale;next.scale=m->scale;
    {
        double tick_sec=(r&&finite_value(r->tick_seconds)&&r->tick_seconds>=0.005&&r->tick_seconds<=0.25)?r->tick_seconds:0.1;
        double snap_seconds=(m->tick-m->previous_tick)*tick_sec;
        double pose_seconds=(motion_old!=motion_new&&clip->track.seconds_per_frame>snap_seconds)?clip->track.seconds_per_frame:snap_seconds;
        rd_model_transform old_pose_xf=old;
        seconds=snap_seconds;
        if(pose_seconds>snap_seconds&&snap_seconds>1e-9){
            double ratio=pose_seconds/snap_seconds;
            for(j=0;j<3;++j)old_pose_xf.origin[j]=next.origin[j]-(next.origin[j]-old.origin[j])*ratio;
        }
        for(j=0;j<3;++j){
            double snapshot_velocity=(m->origin[j]-m->previous_origin[j])*asset->metres_per_unit/snap_seconds;
            int use_event_velocity=early||(event->impact_valid&&event->impact_delta_valid&&m->tick>=event->server_tick&&m->tick-event->server_tick<=1u);
            double ev_vel=event->velocity[j];
            double root_velocity;
            if(use_event_velocity&&event->impact_valid&&event->impact_radial&&event->impact_delta_valid&&r->blast_z_to_xy>0){
                double redir[3];
                redir[0]=event->impact_delta[0];redir[1]=event->impact_delta[1];redir[2]=event->impact_delta[2];
                redirect_radial_z(redir,r->blast_z_to_xy);
                ev_vel+=redir[j]-event->impact_delta[j];
            }
            root_velocity=use_event_velocity?ev_vel*asset->metres_per_unit:snapshot_velocity;
            if(!finite_value(root_velocity))return 0;
            velocity_delta[j]=root_velocity-snapshot_velocity;
            if(j<2)a->birth_root_velocity[j]=root_velocity;
        }
        if(hierarchical_reference_enabled()&&!hierarchical_reference(asset,sample_old,
            sample_new,sample->fraction,hierarchy))return 0;
        for(i=0;i<asset->bodies;++i){
            if(!rd_handover_initial(motion_old+i,motion_new+i,&old_pose_xf,&next,&sample->transform,sample->fraction,
                pose_seconds,asset->metres_per_unit,a->initial+i))return 0;
            if(hierarchical_reference_enabled())local=hierarchy[i];else
            if(!rd_pose_interpolate(sample_old+i,sample_new+i,sample->fraction,&local))return 0;
            if(!rd_model_pose_world(&visible,&local,&a->initial[i].pose))return 0;
            for(j=0;j<3;++j){
                a->initial[i].pose.position[j]*=asset->metres_per_unit;
                a->initial[i].linear_velocity[j]+=velocity_delta[j];
            }
            a->bind[i]=a->previous[i]=a->current[i]=a->initial[i].pose;
        }
    }
    a->snapped_motion_tick=snapped?m->tick:0;
    a->birth_from_living_pose=early;
    a->clip=clip->id;a->sample=*sample;a->retained=all_bodies(asset);memcpy(a->hidden,sample->invisible_objects,sizeof a->hidden);return 1;
}
static int same_sample(const rd_runtime_sample *a,const rd_runtime_sample *b)
{
    unsigned int i;if(a->frame!=b->frame||a->old_frame!=b->old_frame||a->fraction!=b->fraction||
        a->transform.scale!=b->transform.scale)return 0;
    for(i=0;i<3;++i)if(a->transform.origin[i]!=b->transform.origin[i]||a->transform.angles[i]!=b->transform.angles[i]||
        a->pose_origin_offset[i]!=b->pose_origin_offset[i]||a->invisible_objects[i]!=b->invisible_objects[i])return 0;
    return 1;
}
static double capture_age(const rd_runtime_clip *clip,const rd_runtime_sample *sample)
{
    int first=(int)clip->first_frame,last=(int)clip->last_frame;
    double old=(double)sample->old_frame-first,next=(double)sample->frame-first,phase;
    if(next<0)next=0;if(next>last-first)next=last-first;
    if(old<0||old>last-first)old=next;
    phase=old+(next-old)*sample->fraction;return phase*clip->track.seconds_per_frame;
}
static double authored_coordinate(const rd_runtime_actor *a,const rd_snapshot_motion *m,double fraction)
{
    const rd_runtime_clip *clip=rd_runtime_asset_clip(a->asset,a->clip);
    rd_runtime_sample sample;double phase,total=0;unsigned int i,index;
    memset(&sample,0,sizeof sample);sample.old_frame=m->previous_frame;sample.frame=m->frame;sample.fraction=fraction;
    phase=capture_age(clip,&sample)/clip->track.seconds_per_frame;index=(unsigned int)phase;
    for(i=1;i<=index;++i)total+=a->authored_distances[i];
    if(index+1<clip->track.frames)total+=(phase-index)*a->authored_distances[index+1];
    return total;
}
static int authored_advance(rd_runtime_actor *a,const rd_snapshot_motion *m0,double f0,const rd_snapshot_motion *m1,double f1)
{
    double from=authored_coordinate(a,m0,f0),to=authored_coordinate(a,m1,f1);
    double split=m0==m1?to:authored_coordinate(a,m0,1),radians=3.14159265358979323846/180;
    double yaw0=m0->previous_angles[1]*radians,yaw1=m1->previous_angles[1]*radians;
    /* Only integrate the two observed intervals. If history does not join,
     * its omitted commands and headings are unknown: do not invent a root
     * jump, reset physical momentum, or fail unrelated actors in the world. */
    double next_from=m0==m1?split:authored_coordinate(a,m1,0);
    a->authored_origin[0]+=a->authored_scale*((split-from)*cos(yaw0)+(to-next_from)*cos(yaw1));
    a->authored_origin[1]+=a->authored_scale*((split-from)*sin(yaw0)+(to-next_from)*sin(yaw1));
    return finite_value(a->authored_origin[0])&&finite_value(a->authored_origin[1]);
}
void rd_runtime_release_horizontal(rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a=find(r,key);
    if(!a)return;
    a->free_horizontal=1;
    a->impact_velocity[0]=a->impact_velocity[1]=0;
    if(a->body)rd_physics_actor_release_horizontal(a->body);
}
void rd_runtime_release_vertical(rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a=find(r,key);
    if(!a)return;
    a->free_vertical=1;
    a->impact_velocity[2]=0;
    if(a->body)rd_physics_actor_release_vertical(a->body);
}
int rd_runtime_actor_authored_motion(rd_runtime *r,const rd_entity_key *key,const double *distances,
    unsigned int frames,double distance_scale,const double external_velocity[2])
{
    rd_runtime_actor *a=find(r,key);const rd_runtime_clip *clip;const rd_snapshot_motion *m;
    double total=0,from,to,yaw,speed,delta[3]={0,0,0};unsigned int i;
    if(!a||!a->body||a->frozen||a->free_horizontal||a->free_ragdoll||a->birth_scene!=r->scene||a->authored_distances||a->carrier_only||!a->motion_valid||
       !distances||!external_velocity||!finite_value(distance_scale)||
       !finite_value(external_velocity[0])||!finite_value(external_velocity[1]))return 0;
    clip=rd_runtime_asset_clip(a->asset,a->clip);if(!clip||frames!=clip->track.frames)return 0;
    for(i=0;i<frames;++i){if(!finite_value(distances[i]))return 0;total+=distances[i];
        if(!finite_value(total*distance_scale))return 0;}
    /* Use a temporary borrowed table for coordinate evaluation. Commit it only
     * after all numeric checks and the uniform physical-velocity adjustment. */
    a->authored_distances=distances;m=&a->motion;
    from=authored_coordinate(a,m,0);to=authored_coordinate(a,m,1);
    a->authored_distances=NULL;yaw=m->previous_angles[1]*3.14159265358979323846/180;
    speed=(to-from)*distance_scale/.1;
    for(i=0;i<2;++i){double direction=i?sin(yaw):cos(yaw);
        delta[i]=external_velocity[i]+speed*direction*a->asset->metres_per_unit-
            a->birth_root_velocity[i]-a->impact_velocity[i];
        if(!finite_value(delta[i]))return 0;}
    if(!rd_physics_add_velocity(a->body,delta)||!rd_physics_actor_horizontal_carrier(a->body,external_velocity))return 0;
    a->authored_distances=distances;a->authored_scale=distance_scale;
    for(i=0;i<2;++i){a->authored_origin[i]=a->sample.transform.origin[i]+a->sample.pose_origin_offset[i];
        a->impact_offset[i]=a->impact_velocity[i]=0;}
    return 1;
}
int rd_runtime_actor_horizontal_carrier(rd_runtime *r,const rd_entity_key *key,const double external_velocity[2])
{
    rd_runtime_actor *a=find(r,key);double delta[3]={0,0,0};unsigned int i;
    if(!a||!a->body||a->frozen||a->free_horizontal||a->free_ragdoll||a->birth_scene!=r->scene||
       a->authored_distances||a->carrier_only||!a->motion_valid||!external_velocity||
       !finite_value(external_velocity[0])||!finite_value(external_velocity[1]))return 0;
    for(i=0;i<2;++i){
        delta[i]=external_velocity[i]-a->birth_root_velocity[i]-a->impact_velocity[i];
        if(!finite_value(delta[i]))return 0;
    }
    if(!rd_physics_add_velocity(a->body,delta)||!rd_physics_actor_horizontal_carrier_pure(a->body,external_velocity))return 0;
    a->carrier_only=1;
    for(i=0;i<2;++i){
        a->authored_origin[i]=a->sample.transform.origin[i]+a->sample.pose_origin_offset[i];
        a->impact_offset[i]=a->impact_velocity[i]=0;
    }
    return 1;
}
static int animation_sample(const rd_runtime *r,rd_runtime_actor *a,double time,rd_skin_pose *poses,
    rd_model_transform *transform,double *fraction,const rd_snapshot_motion **selected_motion)
{
    const rd_snapshot_motion *m=&a->motion;double end=a->motion_end,dur=sanitize_motion_duration(a->motion_duration),f;unsigned int i,j;(void)r;
    const rd_runtime_clip *clip=rd_runtime_asset_clip(a->asset,a->clip);
    const rd_skin_pose *first,*last;rd_prepared_transform pt;
    rd_skin_pose hierarchy[RD_SKIN_MAX_BODIES];
    if(a->cached_anim_valid&&a->cached_anim_time==time&&!a->authored_distances&&
       !memcmp(a->cached_anim_impact,a->impact_offset,sizeof a->cached_anim_impact)){
        memcpy(poses,a->cached_anim_poses,a->asset->bodies*sizeof *poses);
        *transform=a->cached_anim_transform;*fraction=a->cached_anim_fraction;
        if(selected_motion)*selected_motion=a->cached_anim_motion;
        return 1;
    }
    /* A render can deliver the next snapshot before its earlier fixed steps
     * are drained. Keep their reference interval instead of clamping every
     * one of those steps to the newer snapshot's first pose. */
    if(a->previous_motion_valid&&time<end-dur-1e-9){
        m=&a->previous_motion;end=a->previous_motion_end;dur=sanitize_motion_duration(a->previous_motion_duration);}
    f=1+(time-end)/dur;
    first=rd_runtime_clip_pose(a->asset,clip,m->previous_frame);
    last=rd_runtime_clip_pose(a->asset,clip,m->frame);
    if(!a->motion_valid||!first||!last)return 0;if(f<0)f=0;if(f>1)f=1;*fraction=f;
    if(selected_motion)*selected_motion=m;
    for(j=0;j<3;++j){double angle=m->angles[j]-m->previous_angles[j];
        if(angle>180)angle-=360;if(angle<-180)angle+=360;
        transform->angles[j]=m->previous_angles[j]+f*angle;
        /* Match RF_FRAMELERP's root translation inside the scaled MDX draw. */
        transform->origin[j]=m->origin[j]+(m->previous_origin[j]-m->origin[j])*(1-f)*(1+m->scale)+
            a->impact_offset[j]/a->asset->metres_per_unit;
        if((a->authored_distances||a->carrier_only)&&j<2)transform->origin[j]=a->authored_origin[j];
    }
    transform->scale=m->scale;
    if(!rd_transform_prepare(transform,&pt))return 0;
    if(hierarchical_reference_enabled()&&!hierarchical_reference(a->asset,first,last,f,hierarchy))return 0;
    for(i=0;i<a->asset->bodies;++i){rd_skin_pose local;
        if(hierarchical_reference_enabled())local=hierarchy[i];else
        if(!rd_pose_interpolate(first+i,last+i,f,&local))return 0;
        if(!rd_prepared_model_pose_world(&pt,&local,poses+i))return 0;
        for(j=0;j<3;++j)poses[i].position[j]*=a->asset->metres_per_unit;
    }
    if(!a->authored_distances){
        a->cached_anim_valid=1;a->cached_anim_time=time;
        a->cached_anim_fraction=f;a->cached_anim_transform=*transform;
        a->cached_anim_motion=m;
        memcpy(a->cached_anim_impact,a->impact_offset,sizeof a->cached_anim_impact);
        memcpy(a->cached_anim_poses,poses,a->asset->bodies*sizeof *poses);
    }
    return 1;
}
static void lethal_impulse(rd_runtime *r,rd_runtime_actor *a,const rd_scene_binding *binding,const rd_death_event *event)
{
    double point[3],clamped[3]={0,0,0},impulse[3],direction[3],size,vertical=0,total=0;
    double kickscale=event->impact_kickscale_valid?event->impact_kickscale:1;
    double verticalscale=event->impact_verticalscale_valid?event->impact_verticalscale:kickscale;
    double eff_scale=effective_impact_scale(r,event->impact_radial!=0);unsigned int i,body=0;
    double redir_delta[3]={0,0,0};
    if(!event->impact_valid||binding->motion.tick<event->server_tick||binding->motion.tick-event->server_tick>1||
       !finite_value(event->impact_kick)||event->impact_kick<=0||!finite_value(kickscale)||kickscale<0||!finite_value(verticalscale))return;
    for(i=0;i<3;++i)redir_delta[i]=event->impact_delta[i];
    if(event->impact_radial)redirect_radial_z(redir_delta,r->blast_z_to_xy);
    if(event->impact_delta_valid&&(eff_scale*kickscale!=1||eff_scale*verticalscale!=1)){
        double delta[3];for(i=0;i<3;++i)
            delta[i]=redir_delta[i]*a->asset->metres_per_unit*(eff_scale*(i==2?verticalscale:kickscale)-1);
        if(!rd_physics_add_velocity(a->body,delta))return;
        for(i=0;i<3;++i)a->impact_velocity[i]+=delta[i];
    }
    for(i=0;i<3;++i){point[i]=event->impact_point[i]*a->asset->metres_per_unit;
        direction[i]=event->impact_direction[i];}
    if(event->impact_radial)redirect_radial_z(direction,r->blast_z_to_xy);
    memset(impulse,0,sizeof impulse);
    size=make_impulse(r,a,event->impact_kick*kickscale,event->impact_kick*verticalscale,direction,event->impact_radial!=0,impulse,&vertical);
    if(!event->impact_radial&&!rd_physics_nearest_body(a->body,point,&body,clamped))return;
    /* The extra death pop is whole-body translation, not a second localized
     * strike. Feeding it through a small limb's inertia can create extreme
     * angular velocity while the intended lift is already applied below. */
    if(size>0)impulse[2]-=vertical;
    /* Mass-scaled localized limb reactivity: when authored clip/global impulse_away
     * is 0, deliver a subtle momentum-preserving (preserve_linear=1) hit-zone recoil
     * scaled by struck limb mass so head/leg hits react anatomically without violently
     * whipping light hands, feet, or forearms into extreme joint-cone corners. */
    if(!event->impact_radial&&eff_scale>0&&event->impact_kick*kickscale>0){
        double rem=sqrt(impulse[0]*impulse[0]+impulse[1]*impulse[1]+impulse[2]*impulse[2]);
        double dlen=sqrt(direction[0]*direction[0]+direction[1]*direction[1]+direction[2]*direction[2]);
        if(rem<=1e-9&&finite_value(dlen)&&dlen>1e-12){
            double kick_eff=event->impact_kick*kickscale*eff_scale;
            double limb_mass=(body<a->asset->bodies)?a->asset->rig->bodies[body].mass:5.0;
            double mass_factor=limb_mass/5.0,zone_mult=0.75,local_mag,max_mag;
            if(mass_factor<0.12)mass_factor=0.12;
            if(mass_factor>1.0)mass_factor=1.0;
            if(kick_eff>250.0)kick_eff=250.0;
            if(body==2u)zone_mult=1.15;
            else if(a->asset->bodies>=12u&&(body==9u||body==10u||body==12u||body==13u))zone_mult=1.10;
            else if(body==0u)zone_mult=0.50;
            else if(limb_mass<1.6)zone_mult=0.55;
            local_mag=kick_eff*0.085*zone_mult*mass_factor;
            max_mag=limb_mass*2.2;
            if(local_mag>max_mag)local_mag=max_mag;
            for(i=0;i<3;++i)impulse[i]=(direction[i]/dlen)*local_mag;
            size=local_mag;
        }
    }
    if(size<=0&&vertical==0&&!(event->impact_radial&&event->impact_delta_valid))return;
    /* The radial killing velocity is already inherited above. Its uniform
     * shot-direction component has no residual after preserving total linear
     * momentum, so do not turn it into relative limb motion or point torque. */
    if(event->impact_radial){
        a->free_horizontal=1;
        rd_physics_actor_release_horizontal(a->body);
        a->impact_velocity[0]=a->impact_velocity[1]=0;
    }
    if(event->impact_radial||rd_physics_impulse(a->body,body,clamped,impulse,1)){
        /* Only the new vertical component lacks an inherited server kick.
         * Divide by full rig mass so dismembered corpses don't balloon upward pop. */
        double full_mass=0;
        for(i=0;i<a->asset->bodies;++i)full_mass+=a->asset->rig->bodies[i].mass;
        if(event->impact_radial&&vertical>0&&full_mass>0&&r->blast_z_to_xy>0){
            double h=hypot(direction[0],direction[1]),transferred=vertical*r->blast_z_to_xy;
            if(h>1e-6){
                double hdelta[3]={(transferred*direction[0]/h)/full_mass,(transferred*direction[1]/h)/full_mass,0};
                rd_physics_add_velocity(a->body,hdelta);
            }
            vertical*=1-r->blast_z_to_xy;
        }
        if(vertical&&full_mass>0){double delta[3]={0,0,vertical/full_mass};rd_physics_add_velocity(a->body,delta);
            if(event->impact_radial)a->free_vertical=1;
            if(event->impact_radial||fabs(delta[2])>3.5)rd_physics_actor_release_vertical(a->body);
            a->impact_velocity[2]+=delta[2];}
        else if(event->impact_radial&&event->impact_delta_valid&&
                redir_delta[2]*eff_scale*verticalscale>0.0){
            a->free_vertical=1;
            rd_physics_actor_release_vertical(a->body);
        }
        ++r->impulses.lethal;
    }
}
static const float authored_normals[162][3]={
#include "anorms.h"
};

static int asset_suppresses_live_mesh_morph(const rd_runtime_actor *a)
{
    const rd_runtime_part *lp;
    if(!a||!a->asset||a->clip!=2u)return 0;
    lp=part_for(a->asset,1u);
    return lp&&lp->name&&!strcmp(lp->name,"players/male_frosty/legs.mdx");
}
static void lerp_authored_unit_normal(unsigned int old_normal,unsigned int next_normal,double f,double out[3])
{
    double len2=0.0,inv;
    unsigned int k;
    for(k=0;k<3;++k){
        out[k]=(1.0-f)*(double)authored_normals[old_normal][k]+f*(double)authored_normals[next_normal][k];
        len2+=out[k]*out[k];
    }
    if(len2>1e-12){
        inv=1.0/sqrt(len2);
        out[0]*=inv;out[1]*=inv;out[2]*=inv;
        return;
    }
    {
        unsigned int pick=(f<0.5)?old_normal:next_normal;
        len2=0.0;
        for(k=0;k<3;++k){
            out[k]=(double)authored_normals[pick][k];
            len2+=out[k]*out[k];
        }
        if(len2>1e-12){
            inv=1.0/sqrt(len2);
            out[0]*=inv;out[1]*=inv;out[2]*=inv;
        }else{
            out[0]=0.0;out[1]=0.0;out[2]=1.0;
        }
    }
}

static int rebuild(rd_runtime *r,rd_runtime_actor *a)
{
    const rd_runtime_asset *asset=a->asset;
    rd_skin_pose poses[RD_SKIN_MAX_BODIES],reference[RD_SKIN_MAX_BODIES];
    const rd_skin_pose *source_poses=a->bind;
    const rd_model_transform *source_transform=&a->sample.transform;
    rd_model_transform animated;
    const rd_snapshot_motion *motion=NULL;
    rd_prepared_transform pt;
    rd_skin_prepared sp;
    unsigned char seam_eligible[RD_RUNTIME_MAX_VERTICES];
    unsigned int seam_eligible_parts=0u;
    unsigned int i,j,k;
    int old_index=a->sample.old_frame,next_index=a->sample.frame;
    double scale=asset->metres_per_unit,inv_scale=1.0/scale,f=a->sample.fraction;
    int tracking=!asset_suppresses_live_mesh_morph(a)&&
        (a->frozen?a->frozen_tracking:(r->tuning.animation_tracking&&r->tuning.animation>0&&!a->free_ragdoll&&a->motion_valid));
    if(a->cache_scene==r->scene||(a->frozen&&a->cache_scene&&
        !memcmp(a->previous,a->current,asset->bodies*sizeof(rd_skin_pose))))return 1;
    for(i=0;i<asset->bodies;++i)if(!rd_pose_interpolate(a->previous+i,a->current+i,r->fraction,poses+i))return 0;
    if(tracking){
        double time=a->frozen?a->held_time:r->clock.origin+
            (r->clock.ticks?r->clock.ticks-1+r->fraction:0)*RD_STEP_SECONDS;
        if(!animation_sample(r,a,time,reference,&animated,&f,&motion))return 0;
        source_poses=reference;source_transform=&animated;
        old_index=motion->previous_frame;next_index=motion->frame;
    }
    if(!rd_transform_prepare(source_transform,&pt))return 0;
    if(!rd_skin_prepare(asset->bodies,source_poses,poses,&sp))return 0;
    if(asset->normal_groups&&asset->vertices<=RD_RUNTIME_MAX_VERTICES)
        memset(seam_eligible,0,asset->vertices);
    for(i=0;i<3;++i){
        const rd_runtime_part *p=asset->parts+i;
        const unsigned char *raw=(const unsigned char *)a->models[p->slot],*old,*next;
        float old_frame[6],next_frame[6];
        if(!(a->parts&(1u<<p->slot)))continue;
        if(p->slot==0&&a->alt_head){
            int alt_hd=mdx_is_hd_frame(a->alt_head_frame_size,a->alt_head_vertices);
            if(!compute_alt_head_weights(a))return 0;
            if(!raw){
                for(j=0;j<a->alt_head_vertices;++j){
                    double local[3]={0,0,1},normal[3];
                    if(!rd_prepared_model_dir_world(&pt,local,normal))return 0;
                    if(!rd_skin_vertex_prepared(a->alt_head_bind[j],normal,a->alt_head_weights[j],asset->bodies,
                        &sp,a->alt_head_verts[j],a->alt_head_norms[j]))return 0;
                    for(k=0;k<3;++k)a->alt_head_verts[j][k]*=inv_scale;
                }
                continue;
            }
            old=raw+a->alt_head_frames_offset+(size_t)old_index*a->alt_head_frame_size;
            next=raw+a->alt_head_frames_offset+(size_t)next_index*a->alt_head_frame_size;
            memcpy(old_frame,old,sizeof old_frame);memcpy(next_frame,next,sizeof next_frame);
            for(j=0;j<a->alt_head_vertices;++j){
                const double *vertex=a->alt_head_bind[j];
                unsigned int old_normal=old[40u+j*4u+3u],next_normal=next[40u+j*4u+3u];
                double local[3],world[3],animated_vertex[3],normal[3];
                if(old_normal>=162||next_normal>=162)return 0;
                lerp_authored_unit_normal(old_normal,next_normal,f,local);
                if(!rd_prepared_model_dir_world(&pt,local,normal))return 0;
                if(tracking){
                    double vo[3],vn[3];
                    decode_mdx_frame_vert(old,old_frame,j,a->alt_head_vertices,alt_hd,vo);
                    decode_mdx_frame_vert(next,next_frame,j,a->alt_head_vertices,alt_hd,vn);
                    for(k=0;k<3;++k)local[k]=(1-f)*vo[k]+f*vn[k];
                    if(!rd_prepared_model_to_world(&pt,local,world))return 0;
                    for(k=0;k<3;++k)animated_vertex[k]=world[k]*scale;
                    vertex=animated_vertex;
                }
                if(!rd_skin_vertex_prepared(vertex,normal,a->alt_head_weights[j],asset->bodies,
                    &sp,a->alt_head_verts[j],a->alt_head_norms[j]))return 0;
                for(k=0;k<3;++k)a->alt_head_verts[j][k]*=inv_scale;
            }
            continue;
        }
        if(!raw){
            for(j=p->first_vertex;j<p->first_vertex+p->vertices;++j){
                double local[3]={0,0,1},normal[3];
                if(!rd_prepared_model_dir_world(&pt,local,normal))return 0;
                if(!rd_skin_vertex_prepared(a->bind_vertices[j],normal,asset->weights+j*asset->bodies,asset->bodies,
                    &sp,a->vertices[j],a->normals[j]))return 0;
                for(k=0;k<3;++k)a->vertices[j][k]*=inv_scale;
            }
            continue;
        }
        /* Skin normals from the same MDX frames and interpolation as the
         * vertices. Rebuilding triangle normals changes authored shading
         * even when the simulated silhouette is identical to stock. */
        {
            int part_hd=mdx_is_hd_frame(p->frame_size,p->vertices);
            unsigned int vi;
            old=raw+p->frames_offset+(size_t)old_index*p->frame_size;
            next=raw+p->frames_offset+(size_t)next_index*p->frame_size;
            memcpy(old_frame,old,sizeof old_frame);memcpy(next_frame,next,sizeof next_frame);
            for(vi=0;vi<p->vertices;++vi){
                const double *vertex;
                unsigned int old_normal=old[40u+vi*4u+3u],next_normal=next[40u+vi*4u+3u];
                double local[3],world[3],animated_vertex[3],normal[3];
                j=p->first_vertex+vi;
                vertex=a->bind_vertices[j];
                if(old_normal>=162||next_normal>=162)return 0;
                lerp_authored_unit_normal(old_normal,next_normal,f,local);
                if(!rd_prepared_model_dir_world(&pt,local,normal))return 0;
                if(tracking){
                    double vo[3],vn[3];
                    decode_mdx_frame_vert(old,old_frame,vi,p->vertices,part_hd,vo);
                    decode_mdx_frame_vert(next,next_frame,vi,p->vertices,part_hd,vn);
                    for(k=0;k<3;++k)local[k]=(1-f)*vo[k]+f*vn[k];
                    if(!rd_prepared_model_to_world(&pt,local,world))return 0;
                    for(k=0;k<3;++k)animated_vertex[k]=world[k]*scale;
                    vertex=animated_vertex;
                }
                if(!rd_skin_vertex_prepared(vertex,normal,asset->weights+j*asset->bodies,asset->bodies,
                    &sp,a->vertices[j],a->normals[j]))return 0;
                for(k=0;k<3;++k)a->vertices[j][k]*=inv_scale;
            }
            if(asset->normal_groups&&p->first_vertex+p->vertices<=RD_RUNTIME_MAX_VERTICES){
                memset(seam_eligible+p->first_vertex,1,p->vertices);
                ++seam_eligible_parts;
            }
        }
    }
    if(asset->normal_groups&&seam_eligible_parts>0u&&asset->vertices<=RD_RUNTIME_MAX_VERTICES)
        rd_skin_reconcile_normal_groups(asset->normal_groups,seam_eligible,asset->vertices,a->normals);
    a->cache_scene=r->scene;return 1;
}
int rd_runtime_mesh_for_models(rd_runtime *r,const rd_scene_binding *binding,const rd_death_event *event,
    const rd_runtime_sample *sample,const char *const names[3],const char *name,const void *raw,uint32_t bytes,uint32_t count,
    float (*points)[4],float (*normals)[3])
{
    rd_runtime_actor *a;const rd_runtime_asset *asset;const rd_runtime_part *part;const rd_runtime_clip *clip=NULL;
    unsigned int i,j,slot;uint32_t retained,needed;double p[3],world[3],local[3];int early=0,model_checked=0,is_alt=0;
    uint32_t alt_fs=0,alt_fo=0;rd_prepared_transform pt;
    if(!r||r->failed||!binding||!event||!sample||!points||!normals||!r->scene||
       !rd_key_equal(&binding->key,&event->key)||event->kind!=RD_EVENT_DEATH||
       !rd_key_valid(&event->key)||(r->epoch&&r->epoch!=event->key.epoch))return 0;
    if(binding->part>=3||!name)return 0;
    if(names&&(!names[binding->part]||strcmp(names[binding->part],name)))return 0;
    asset=names?rd_runtime_find_model_tuple(r,&binding->key,event->rig,names):
        rd_runtime_find_model_asset(r,&binding->key,event->rig,binding->part,name);
    if(!asset||!visibility_state(asset,sample->invisible_objects,&retained,&needed))return 0;
    r->epoch=event->key.epoch;
    part=part_for(asset,binding->part);if(!part)return 0;
    a=find(r,&binding->key);if(a&&a->asset!=asset)return 0;
    if(!a||(!a->body&&!a->frozen)){
        clip=rd_runtime_capture_clip(asset,event,&binding->motion,sample->frame);
        if(!clip)return 0;
        early=sample->frame<(int)clip->first_frame||sample->frame>(int)clip->last_frame;
    }
    if(!a){
        if(!model_matches(asset,part,name,raw,bytes,count)){
            if(!alt_head_matches(asset,part,name,raw,bytes,count,&alt_fs,&alt_fo))return 0;
            is_alt=1;
        }
        model_checked=1;
        slot=binding->key.slot;
        if(r->actors[slot]){
            /* Reused entities retire their older render record. Never replace
             * a current generation with a delayed older capture. */
            if(r->actors[slot]->key.generation>=binding->key.generation)return 0;
            rd_runtime_remove(r,&r->actors[slot]->key);
        }
        a=(rd_runtime_actor *)calloc(1,sizeof *a);if(!a)return 0;
        a->key=binding->key;a->asset=asset;r->actors[slot]=a;
        if(is_alt){
            a->alt_head=1;memcpy(a->alt_head_name,name,strlen(name)+1);
            a->alt_head_vertices=count;a->alt_head_bytes=bytes;
            a->alt_head_frame_size=alt_fs;a->alt_head_frames_offset=alt_fo;
        }
    }
    if(!a->body&&!a->frozen){
        if(!clip)return 0;
        if(!model_checked){
            if(!model_matches(asset,part,name,raw,bytes,count)){
                if(!alt_head_matches(asset,part,name,raw,bytes,count,&alt_fs,&alt_fo))return 0;
                is_alt=1;
            }
        }
        if(is_alt){
            a->alt_head=1;a->alt_head_weights_ready=0;
            memcpy(a->alt_head_name,name,strlen(name)+1);
            a->alt_head_vertices=count;a->alt_head_bytes=bytes;
            a->alt_head_frame_size=alt_fs;a->alt_head_frames_offset=alt_fo;
        }else if(part->slot==0){
            a->alt_head=0;a->alt_head_weights_ready=0;
        }
        if(a->scene!=r->scene){
            a->parts=0;
            if(!prepare_initial(r,a,clip,binding,event,sample,early))return 0;
            a->scene=r->scene;
        }
        if(a->clip!=clip->id||!same_sample(&a->sample,sample))return 0;
        if(!rd_transform_prepare(&sample->transform,&pt))return 0;
        for(i=0;i<count;++i){for(j=0;j<3;++j)p[j]=points[i][j];
            if(!rd_prepared_model_to_world(&pt,p,world))return 0;
            for(j=0;j<3;++j){
                if(part->slot==0&&a->alt_head)a->alt_head_bind[i][j]=world[j]*a->asset->metres_per_unit;
                else a->bind_vertices[part->first_vertex+i][j]=world[j]*a->asset->metres_per_unit;
            }
        }
        a->parts|=1u<<part->slot;
        a->models[part->slot]=raw;
        if((a->parts&needed)==needed){
            rd_physics_rig rig=*a->asset->rig;
            double factor=1+sample->transform.scale;
            if(a->alt_head&&!compute_alt_head_weights(a)){
                retire_fault(r,a,RD_RUNTIME_FAULT_INITIALIZATION);return 0;}
            scale_rig_params(&rig,factor);
#ifdef RD_TRACKING_DIAGNOSTICS
            diagnostic_scale_stop_rig(&rig,factor);
#endif
            a->body=rd_physics_add_actor_at_age(r->world,&rig,a->initial,&clip->track,early?0:capture_age(clip,sample));
            if(!a->body&&evict_settled_actor_to_frozen(r))
                a->body=rd_physics_add_actor_at_age(r->world,&rig,a->initial,&clip->track,early?0:capture_age(clip,sample));
            if(a->body){
                double tick_sec=(finite_value(r->tick_seconds)&&r->tick_seconds>=0.005&&r->tick_seconds<=0.25)?r->tick_seconds:0.1;
                double death_age=binding->motion.tick>=event->server_tick?
                    (binding->motion.tick-event->server_tick)*tick_sec:0;
                rd_physics_actor_contact_owner(a->body,a);
                if(count_lost_limbs(a->asset,sample->invisible_objects)>=2u)
                    a->free_ragdoll=1;
                if(!apply_actor_tuning(r,a)||
                   !rd_physics_actor_gravity(a->body,&r->tuning,death_age)){
                    retire_fault(r,a,RD_RUNTIME_FAULT_INITIALIZATION);return 0;}
                a->gravity=r->tuning;
                if(rd_runtime_visibility(r,&a->key,sample->invisible_objects)!=1){
                    rd_runtime_remove(r,&a->key);return 0;
                }
                a->birth_scene=r->scene;a->death_sequence=event->sequence;
                rd_runtime_animation_motion(r,&a->key,&binding->motion,r->clock.origin+
                    (r->clock.ticks+r->fraction)*RD_STEP_SECONDS+(1-sample->fraction)*tick_sec);
                lethal_impulse(r,a,binding,event);
                /* A recorded launch is physical before the SDK can express
                 * it in the next snapshot's root position. */
                if((early||(event->impact_valid&&event->impact_delta_valid&&binding->motion.tick>=event->server_tick&&binding->motion.tick-event->server_tick<=1u))&&
                   event->impact_valid&&
                   (event->impact_radial||fabs(event->velocity[2]*asset->metres_per_unit+a->impact_velocity[2])>3.5)){
                    if(event->impact_radial)a->free_vertical=1;
                    rd_physics_actor_release_vertical(a->body);
                }
            }else{
                /* Free the 215KB actor record when ODE physics slots are full instead of leaving an orphan. */
                rd_runtime_remove(r,&a->key);
            }
        }
        return 0; /* All parts retain the original visible pose on capture. */
    }
    if(rd_runtime_visibility(r,&a->key,sample->invisible_objects)!=1||
       (a->birth_scene==r->scene&&!a->birth_published))return 0;
    if(part->slot==0&&a->alt_head){
        if(count!=a->alt_head_vertices||!name||strcmp(name,a->alt_head_name)||bytes!=a->alt_head_bytes)return 0;
        if(!a->models[0]&&raw){
            uint32_t rebind_fs=0,rebind_fo=0;
            if(!alt_head_matches(asset,part,name,raw,bytes,count,&rebind_fs,&rebind_fo)||
               rebind_fs!=a->alt_head_frame_size||rebind_fo!=a->alt_head_frames_offset)return 0;
            a->models[0]=raw;
            a->cache_scene=0;
        }
        if(raw!=a->models[0]||!rebuild(r,a))return 0;
        if(!rd_transform_prepare(&sample->transform,&pt))return 0;
        for(i=0;i<count;++i){
            double shifted[3];
            shifted[0]=a->alt_head_verts[i][0];shifted[1]=a->alt_head_verts[i][1];shifted[2]=a->alt_head_verts[i][2]+a->visual_z_offset;
            if(!rd_prepared_world_to_model(&pt,shifted,local)||
               !rd_prepared_world_dir_model(&pt,a->alt_head_norms[i],world))return 0;
            for(j=0;j<3;++j){points[i][j]=(float)local[j];normals[i][j]=(float)world[j];}
        }
        return 1;
    }
    if(count!=part->vertices||!name||strcmp(name,part->name)||bytes!=part->bytes)return 0;
    if(!a->models[part->slot]&&raw){
        if(!model_matches(asset,part,name,raw,bytes,count))return 0;
        a->models[part->slot]=raw;
        a->cache_scene=0;
    }
    if(raw!=a->models[part->slot]||!rebuild(r,a))return 0;
    if(!rd_transform_prepare(&sample->transform,&pt))return 0;
    for(i=0;i<count;++i){
        double shifted[3]={a->vertices[part->first_vertex+i][0],a->vertices[part->first_vertex+i][1],
            a->vertices[part->first_vertex+i][2]+a->visual_z_offset};
        if(!rd_prepared_world_to_model(&pt,shifted,local)||
           !rd_prepared_world_dir_model(&pt,a->normals[part->first_vertex+i],world))return 0;
        for(j=0;j<3;++j){points[i][j]=(float)local[j];normals[i][j]=(float)world[j];}
    }
    return 1;
}
int rd_runtime_mesh(rd_runtime *r,const rd_scene_binding *binding,const rd_death_event *event,
    const rd_runtime_sample *sample,const char *name,const void *raw,uint32_t bytes,uint32_t count,
    float (*points)[4],float (*normals)[3])
{
    return rd_runtime_mesh_for_models(r,binding,event,sample,NULL,name,raw,bytes,count,points,normals);
}
int rd_runtime_bounds(rd_runtime *r,const rd_entity_key *key,uint32_t slot,float out[8][3])
{
    rd_runtime_actor *a;const rd_runtime_part *part;double minimum[3],maximum[3];unsigned int i,j,first;
    if(!r||r->failed||!out||(a=find(r,key))==NULL||(!a->body&&!a->frozen)||
       (a->birth_scene==r->scene&&!a->birth_published)||
       (part=part_for(a->asset,slot))==NULL||!rebuild(r,a))return 0;
    if(slot==0&&a->alt_head){
        if(!(a->hidden[0]&1u)&&(a->parts&1u)&&a->alt_head_vertices>0){
            for(j=0;j<3;++j)minimum[j]=maximum[j]=a->alt_head_verts[0][j];
            for(i=1;i<a->alt_head_vertices;++i)for(j=0;j<3;++j){
                double v=a->alt_head_verts[i][j];if(v<minimum[j])minimum[j]=v;if(v>maximum[j])maximum[j]=v;}
        }else{
            for(first=0;first<a->asset->vertices;++first)if(visible_vertex(a->asset,a->hidden,first))break;
            if(first==a->asset->vertices)return 0;
            for(j=0;j<3;++j)minimum[j]=maximum[j]=a->vertices[first][j];
        }
        minimum[2]+=a->visual_z_offset;maximum[2]+=a->visual_z_offset;
        for(i=0;i<8;++i)for(j=0;j<3;++j)out[i][j]=(float)((i&(1u<<j))?maximum[j]:minimum[j]);
        return 1;
    }
    for(first=0;first<part->vertices;++first)if(visible_vertex(a->asset,a->hidden,part->first_vertex+first))break;
    if(first==part->vertices){
        /* A hidden head need not have been drawn or captured. A degenerate
         * box inside the visible body keeps whole-body lighting queries valid. */
        for(first=0;first<a->asset->vertices;++first)if(visible_vertex(a->asset,a->hidden,first))break;
        if(first==a->asset->vertices)return 0;
        for(j=0;j<3;++j)minimum[j]=maximum[j]=a->vertices[first][j];
    }else{
        for(j=0;j<3;++j)minimum[j]=maximum[j]=a->vertices[part->first_vertex+first][j];
        for(i=first+1;i<part->vertices;++i)if(visible_vertex(a->asset,a->hidden,part->first_vertex+i))
            for(j=0;j<3;++j){double v=a->vertices[part->first_vertex+i][j];if(v<minimum[j])minimum[j]=v;if(v>maximum[j])maximum[j]=v;}
    }
    minimum[2]+=a->visual_z_offset;maximum[2]+=a->visual_z_offset;
    for(i=0;i<8;++i)for(j=0;j<3;++j)out[i][j]=(float)((i&(1u<<j))?maximum[j]:minimum[j]);
    return 1;
}
int rd_runtime_set_visual_z_offset(rd_runtime *r,const rd_entity_key *key,double z_offset,int sinking)
{
    rd_runtime_actor *a;
    if(!r||!finite_value(z_offset)||(a=find(r,key))==NULL)return 0;
    if(sinking){
        if(!a->sinking)lock_sinking_actor(r,a);
        a->sinking=1;
    }
    if(a->sinking&&z_offset>a->visual_z_offset)z_offset=a->visual_z_offset;
    a->visual_z_offset=z_offset;
    return 1;
}
int rd_runtime_lighting_origin(const rd_runtime *r,const rd_entity_key *key,float out[3])
{
    rd_runtime_actor *a;unsigned int axis;int moved=0;double torso_u[3];
    if(!r||r->failed||!out||(a=find(r,key))==NULL||(!a->body&&!a->frozen)||
       (a->birth_scene==r->scene&&!a->birth_published)||a->asset->metres_per_unit<=0.0)return RD_LIGHT_ORIGIN_NONE;
    for(axis=0;axis<3;++axis){
        double torso=(1-r->fraction)*a->previous[0].position[axis]+r->fraction*a->current[0].position[axis];
        double delta=(torso-a->bind[0].position[axis])/a->asset->metres_per_unit;
        double z_shift=(axis==2&&!a->sinking)?a->visual_z_offset:0.0;
        torso_u[axis]=torso/a->asset->metres_per_unit+z_shift;
        /* Translate the stock sample with the torso. Keep the probe above the
         * pelvis world Z once fallen so resting corpses never probe inside floor solid. */
        if(fabs(delta)<1e-5)delta=0;
        if(delta!=0)moved=1;
        out[axis]=(float)(a->sample.transform.origin[axis]+delta+z_shift);
        if(axis==2&&z_shift!=0)moved=1;
        if(!(out[axis]>=-FLT_MAX&&out[axis]<=FLT_MAX))return RD_LIGHT_ORIGIN_NONE;
    }
    if(moved&&(double)out[2]<torso_u[2])out[2]=(float)torso_u[2];
    return moved?RD_LIGHT_ORIGIN_MOVED:RD_LIGHT_ORIGIN_STOCK;
}
int rd_runtime_torso_origin(const rd_runtime *r,const rd_entity_key *key,float out[3])
{
    rd_runtime_actor *a;unsigned int axis;
    if(!r||r->failed||!out||(a=find(r,key))==NULL||(!a->body&&!a->frozen)||
       (a->birth_scene==r->scene&&!a->birth_published)||a->asset->metres_per_unit<=0.0)return 0;
    for(axis=0;axis<3;++axis){
        double torso=(1-r->fraction)*a->previous[0].position[axis]+r->fraction*a->current[0].position[axis];
        out[axis]=(float)(torso/a->asset->metres_per_unit+(axis==2?a->visual_z_offset:0));
        if(!(out[axis]>=-FLT_MAX&&out[axis]<=FLT_MAX))return 0;
    }
    return 1;
}
void rd_runtime_publish_birth(rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a=find(r,key);
    if(a&&a->body&&a->birth_scene==r->scene)a->birth_published=1;
}
uint32_t rd_runtime_keys(const rd_runtime *r,rd_entity_key *keys,uint32_t capacity)
{
    uint32_t i,count=0;if(!r||!keys)return 0;
    for(i=0;i<RD_RUNTIME_MAX_ACTORS&&count<capacity;++i)if(r->actors[i])keys[count++]=r->actors[i]->key;
    return count;
}
int rd_runtime_sleeping(const rd_runtime *r,const rd_entity_key *key)
{
    rd_runtime_actor *a;if((a=find(r,key))==NULL)return 0;
    if(a->sinking)return 1;
    return a->frozen?rd_physics_rigid_sleeping(a->dormant):rd_physics_actor_sleeping(a->body);
}
int rd_runtime_body_stats(const rd_runtime *r,const rd_entity_key *key,unsigned int body,rd_physics_body_stats *out)
{
    rd_runtime_actor *a;if((a=find(r,key))==NULL||!out||body>=a->asset->bodies||!(a->retained&(UINT32_C(1)<<body)))return 0;
    if(a->frozen){*out=a->frozen_stats[body];return 1;}
    return rd_physics_read_body_stats(a->body,body,out);
}
int rd_runtime_body_motion(const rd_runtime *r,const rd_entity_key *key,unsigned int body,double *linear,double *angular)
{
    rd_runtime_actor *a;if((a=find(r,key))==NULL||!linear||!angular||body>=a->asset->bodies||!(a->retained&(UINT32_C(1)<<body)))return 0;
    if(a->sinking){memset(linear,0,3*sizeof *linear);memset(angular,0,3*sizeof *angular);return 1;}
    if(a->frozen){rd_physics_initial state[RD_SKIN_MAX_BODIES];
        if(!rd_physics_read_rigid(a->dormant,state,a->asset->bodies))return 0;
        memcpy(linear,state[body].linear_velocity,3*sizeof *linear);memcpy(angular,state[body].angular_velocity,3*sizeof *angular);return 1;}
    return rd_physics_body_motion(a->body,body,linear,angular);
}
int rd_runtime_poses(const rd_runtime *r,const rd_entity_key *key,rd_skin_pose *poses,unsigned int count)
{
    rd_runtime_actor *a;if((a=find(r,key))==NULL||!poses||count!=a->asset->bodies)return 0;
    if(a->frozen){memcpy(poses,a->current,count*sizeof *poses);return 1;}
    return rd_physics_read_actor(a->body,poses,count)&&follow_removed(r,a,poses);
}
void rd_runtime_stats(const rd_runtime *r,rd_physics_stats *stats,uint32_t *actors,int *failed)
{
    uint32_t i,count=0;if(!r)return;
    if(stats)rd_physics_read_stats(r->world,stats);
    for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]&&(r->actors[i]->body||r->actors[i]->frozen))++count;
    if(actors)*actors=count;if(failed)*failed=r->failed;
}
void rd_runtime_set_profile(rd_runtime *r,rd_physics_profile *profile)
{
    rd_physics_set_profile(r->world,profile);
}

void rd_runtime_population(const rd_runtime *r,uint32_t *simulating,uint32_t *frozen)
{
    uint32_t i,moving=0,held=0;if(r)for(i=0;i<RD_RUNTIME_MAX_ACTORS;++i)if(r->actors[i]){
        moving+=r->actors[i]->body!=NULL;held+=r->actors[i]->frozen!=0;
    }
    if(simulating)*simulating=moving;if(frozen)*frozen=held;
}

void rd_runtime_last_step_info(const rd_runtime *r,unsigned int *steps,unsigned int *substeps,int *skipped)
{
    if(steps)*steps=r?r->last_frame_steps:0u;
    if(substeps)*substeps=r?r->last_frame_substeps:0u;
    if(skipped)*skipped=r?r->last_frame_skipped:0;
}

#ifdef RD_TRACKING_DIAGNOSTICS
int rd_runtime_authored_reference(const rd_runtime *r,const rd_entity_key *key,double origin[2],unsigned int *gaps)
{
    rd_runtime_actor *a=find(r,key);if(!a||!a->authored_distances||!origin||!gaps)return 0;
    memcpy(origin,a->authored_origin,2*sizeof *origin);*gaps=a->authored_gaps;return 1;
}
#endif
