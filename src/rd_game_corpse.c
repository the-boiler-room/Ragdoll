/* Optional local corpse queries. Living actors and unsupported entities keep
 * the original SDK path. The game still owns health, dismemberment, and gibs. */
#include "g_local.h"
#include "rd_game_sdk.h"
#include <math.h>
#include <float.h>
#include <string.h>

void SpawnGibShotOff(edict_t *entity,int part,int subobject,vec3_t direction);

static csurface_t corpse_surface={"ragdoll",0,0};
static int tracing;
typedef struct {
    edict_t *e;
    rd_corpse_geometry geometry;
    float geom_mins[3],geom_maxs[3];
    int invisible[3];
} rd_corpse_cache_entry;
static rd_corpse_cache_entry corpse_cache[RD_ENTITY_CAPACITY];
static unsigned int corpse_cache_count;
static int corpse_cache_valid;
void rd_game_corpse_invalidate_cache(void)
{
    corpse_cache_valid=0;
}
static void corpse_cache_update_bounds(rd_corpse_cache_entry *entry)
{
    unsigned int j,k;
    for(j=0;j<3;++j){
        entry->invisible[j]=entry->e->s.model_parts[j].invisible_objects;
        entry->geom_mins[j]=FLT_MAX;
        entry->geom_maxs[j]=-FLT_MAX;
    }
    for(k=0;k<entry->geometry.count;++k){
        const rd_corpse_capsule *c=entry->geometry.capsules+k;
        for(j=0;j<3;++j){
            float lo=c->first[j]<c->last[j]?c->first[j]:c->last[j];
            float hi=c->first[j]>c->last[j]?c->first[j]:c->last[j];
            if(lo-c->radius<entry->geom_mins[j])entry->geom_mins[j]=lo-c->radius;
            if(hi+c->radius>entry->geom_maxs[j])entry->geom_maxs[j]=hi+c->radius;
        }
    }
}
static void ensure_corpse_cache(void)
{
    unsigned int i;
    if(corpse_cache_valid)return;
    corpse_cache_count=0;
    for(i=1;i<(unsigned int)globals.num_edicts&&i<RD_ENTITY_CAPACITY;++i){
        edict_t *e=g_edicts+i;rd_corpse_cache_entry *entry=corpse_cache+corpse_cache_count;
        if(!e->inuse||e->health>0||!rd_game_sdk_corpse_geometry(e,&entry->geometry))continue;
        entry->e=e;
        corpse_cache_update_bounds(entry);
        ++corpse_cache_count;
    }
    corpse_cache_valid=1;
}
static int aabb_overlaps(const float amin[3],const float amax[3],const float bmin[3],const float bmax[3])
{
    return amin[0]<=bmax[0]&&amax[0]>=bmin[0]&&
           amin[1]<=bmax[1]&&amax[1]>=bmin[1]&&
           amin[2]<=bmax[2]&&amax[2]>=bmin[2];
}
/* Original gib spawning hides a limb before emitting its chunks. Keep its
 * captured pose available for the duration of this one blast operation. */
static edict_t *blast_gib_entity;
static rd_corpse_geometry blast_gib_geometry;
int rd_game_sdk_limb_gib_count(const edict_t *entity,int stock_count)
{
    /* A single blast can remove several regions across several corpses.
     * Use one original chunk per region to limit snapshot traffic. */
    return entity==blast_gib_entity?1:stock_count;
}
trace_t rd_game_sdk_projectile_trace(float *start,float *mins,float *maxs,float *end,edict_t *passed,int mask)
{
    if(passed&&(passed->dmg>0||passed->radius_dmg>0)&&!passed->client&&!(passed->svflags&SVF_MONSTER)&&
       (passed->movetype==MOVETYPE_BOUNCE||passed->movetype==MOVETYPE_TOSS||passed->movetype==MOVETYPE_FLYMISSILE))
        return rd_game_sdk_trace(start,mins,maxs,end,passed,mask);
    return gi.trace(start,mins,maxs,end,passed,mask);
}
trace_t rd_game_sdk_trace(float *start,float *mins,float *maxs,float *end,edict_t *passed,int mask)
{
    edict_t *unlinked[RD_ENTITY_CAPACITY];unsigned int count=0,i,j,index=0;
    trace_t trace;float from[3],to[3],expansion=0;
    float sweep_min[3],sweep_max[3],box_min[3],box_max[3];
    if(tracing||!(mask&(CONTENTS_MONSTER|CONTENTS_DEADMONSTER)))return gi.trace(start,mins,maxs,end,passed,mask);
    tracing=1;
    ensure_corpse_cache();
    for(j=0;j<3;++j){
        float a=start[j]<end[j]?start[j]:end[j],b=start[j]>end[j]?start[j]:end[j];
        float m0=mins?mins[j]:0,m1=maxs?maxs[j]:0;
        double half=mins&&maxs?(maxs[j]-mins[j])*.5:0;
        float offset=mins&&maxs?(maxs[j]+mins[j])*.5f:0;
        sweep_min[j]=a+m0-1.0f;sweep_max[j]=b+m1+1.0f;
        from[j]=start[j]+offset;to[j]=end[j]+offset;expansion+=(float)(half*half);
    }
    expansion=(float)sqrt(expansion);
    for(j=0;j<3;++j){
        box_min[j]=(from[j]<to[j]?from[j]:to[j])-expansion-1.0f;
        box_max[j]=(from[j]>to[j]?from[j]:to[j])+expansion+1.0f;
    }
    /* Unlink only captured corpses whose server bounds overlap the trace. */
    for(i=0;i<corpse_cache_count;++i){
        edict_t *e=corpse_cache[i].e;
        if(e==passed||!e->inuse||e->health>0)continue;
        if(!aabb_overlaps(e->absmin,e->absmax,sweep_min,sweep_max))continue;
        gi.unlinkentity(e);unlinked[count++]=e;
    }
    trace=gi.trace(start,mins,maxs,end,passed,mask);
    for(i=0;i<count;++i)gi.linkentity(unlinked[i]);
    for(i=0;i<corpse_cache_count;++i){
        rd_corpse_cache_entry *ce=corpse_cache+i;edict_t *e=ce->e;
        float fraction,normal[3];int contents;
        if(e==passed||!e->inuse||e->health>0)continue;
        if(e->s.model_parts[0].invisible_objects!=ce->invisible[0]||
           e->s.model_parts[1].invisible_objects!=ce->invisible[1]||
           e->s.model_parts[2].invisible_objects!=ce->invisible[2]){
            if(!rd_game_sdk_corpse_geometry(e,&ce->geometry))ce->geometry.count=0;
            corpse_cache_update_bounds(ce);
        }
        contents=e->svflags&SVF_DEADMONSTER?CONTENTS_DEADMONSTER:CONTENTS_MONSTER;
        if(!(mask&contents)||!ce->geometry.count||
           !aabb_overlaps(ce->geom_mins,ce->geom_maxs,box_min,box_max)||
           !rd_corpse_trace(&ce->geometry,from,to,expansion,&index,&fraction,normal)||fraction>=trace.fraction)continue;
        memset(&trace,0,sizeof trace);trace.fraction=fraction;trace.ent=e;trace.contents=contents;
        trace.surface=&corpse_surface;trace.startsolid=fraction==0;trace.allsolid=0;
        for(j=0;j<3;++j){trace.endpos[j]=start[j]+fraction*(end[j]-start[j]);trace.plane.normal[j]=normal[j];}
        trace.plane.dist=DotProduct(trace.endpos,trace.plane.normal);
    }
    tracing=0;return trace;
}
int rd_game_sdk_mdx(edict_t *target,const float *start,const float *end,trace_t *trace)
{
    rd_corpse_geometry geometry;unsigned int i,index;float fraction,normal[3];static edict_t hitbox;
    if(!trace||!rd_game_sdk_corpse_geometry(target,&geometry))return 0;
    memset(trace,0,sizeof *trace);trace->fraction=1;trace->ent=g_edicts;trace->surface=&corpse_surface;
    for(i=0;i<3;++i)trace->endpos[i]=end[i];
    if(rd_corpse_trace(&geometry,start,end,0,&index,&fraction,normal)){
        const rd_corpse_capsule *c=geometry.capsules+index;
        memset(&hitbox,0,sizeof hitbox);hitbox.flags=FL_MDXBBOX;hitbox.owner=target;
        hitbox.count=(int)c->part;hitbox.dmg=(int)c->subobject;trace->ent=&hitbox;trace->fraction=fraction;
        for(i=0;i<3;++i){trace->endpos[i]=start[i]+fraction*(end[i]-start[i]);trace->plane.normal[i]=normal[i];}
    }return 1;
}
int rd_game_sdk_radius_point(edict_t *e,const float *origin,float *out)
{
    rd_corpse_geometry geometry;
    return rd_game_sdk_corpse_geometry(e,&geometry)&&rd_corpse_distance(&geometry,origin,out)<FLT_MAX;
}
float *rd_game_sdk_damage_origin(edict_t *e)
{
    rd_corpse_geometry geometry;static vec3_t center;
    if(!rd_game_sdk_corpse_geometry(e,&geometry))return e->s.origin;
    memcpy(center,geometry.center,sizeof center);return center;
}
int rd_game_sdk_relocate_full_gib(edict_t *entity)
{
    rd_corpse_geometry geometry;
    if(!rd_game_sdk_corpse_geometry(entity,&geometry))return 0;
    rd_game_corpse_invalidate_cache();
    /* GibEntity converts this edict into its physical head. Keep that new
     * entity at the visible corpse, rather than restoring the stock origin. */
    memcpy(entity->s.origin,geometry.center,sizeof entity->s.origin);
    memcpy(entity->s.old_origin,geometry.center,sizeof entity->s.old_origin);
    return 1;
}
int rd_game_sdk_can_damage(edict_t *target,edict_t *inflictor)
{
    rd_corpse_geometry geometry;float point[3];unsigned int i,j;
    if(!rd_game_sdk_corpse_geometry(target,&geometry))return -1;
    rd_corpse_distance(&geometry,inflictor->s.origin,point);
    for(i=0;i<=geometry.count;++i){trace_t trace;
        if(i)for(j=0;j<3;++j)point[j]=(geometry.capsules[i-1].first[j]+geometry.capsules[i-1].last[j])*.5f;
        trace=gi.trace(inflictor->s.origin,NULL,NULL,point,inflictor,MASK_SOLID);
        if(!trace.startsolid&&!trace.allsolid&&(trace.fraction==1||trace.ent==target))return 1;
    }return 0;
}
void rd_game_sdk_gib_origin(edict_t *self,int part,int subobject,edict_t *gib)
{
    rd_corpse_geometry geometry;unsigned int i,j;
    if(!gib)return;
    if(self==blast_gib_entity)geometry=blast_gib_geometry;
    else if(!rd_game_sdk_gib_geometry(self,&geometry))return;
    for(i=0;i<geometry.count;++i){const rd_corpse_capsule *c=geometry.capsules+i;
        if(c->part==(unsigned int)part&&c->subobject==(unsigned int)subobject){
            for(j=0;j<3;++j)gib->s.origin[j]=(c->first[j]+c->last[j])*.5f;return;
        }
    }memcpy(gib->s.origin,geometry.center,sizeof gib->s.origin);
}

/* Squared point distance to an axis-aligned ellipsoid. Zero semi-axes
 * remain useful as a disk/line; only the all-zero setting disables the effect. */
static double blast_ellipsoid_point(const double point[3],double horizontal,double vertical,double closest[3])
{
    double radii[3]={horizontal,horizontal,vertical},squared[3],norm=0,low=0,high=0,distance=0;unsigned int i,iteration;
    for(i=0;i<3;++i){squared[i]=radii[i]*radii[i];
        if(squared[i]>0)norm+=point[i]*point[i]/squared[i];high+=radii[i]*fabs(point[i]);}
    if(norm>1){
        /* Safeguarded Newton-Raphson for the convex boundary multiplier. */
        double t=0;
        for(iteration=0;iteration<32;++iteration){
            double f=-1.0,df=0.0,next;
            for(i=0;i<3;++i)if(squared[i]>0){
                double den=squared[i]+t,num=radii[i]*point[i],q=num/den;
                f+=q*q;df-=2.0*q*q/den;
            }
            if(f>0)low=t;else high=t;
            if(high-low<=1e-13*(1.0+high))break;
            next=df<0?t-f/df:(low+high)*0.5;
            t=(next>low&&next<high)?next:(low+high)*0.5;
        }
    }
    for(i=0;i<3;++i){double delta;
        closest[i]=squared[i]>0?(norm<=1?point[i]:squared[i]*point[i]/(squared[i]+high)):0;
        delta=point[i]-closest[i];distance+=delta*delta;}
    return distance;
}
static double blast_axis_distance(const double first[3],const double span[3],double t,double horizontal,double vertical,double point[3],double closest[3])
{unsigned int i;for(i=0;i<3;++i)point[i]=first[i]+t*span[i];return blast_ellipsoid_point(point,horizontal,vertical,closest);}
static int blast_capsule(const rd_corpse_capsule *capsule,const float source[3],float horizontal,float vertical,float closest[3],float *distance)
{
    double first[3],span[3],point[3],surface[3],radius=capsule->radius,d2=0;unsigned int i;
    if(horizontal==vertical){rd_corpse_geometry one;
        memset(&one,0,sizeof one);one.count=1;one.capsules[0]=*capsule;
        *distance=rd_corpse_distance(&one,source,closest);return *distance<=horizontal;
    }
    for(i=0;i<3;++i){double a=(double)capsule->first[i]-source[i],b=(double)capsule->last[i]-source[i];
        double bound=i==2?vertical:horizontal;
        if((a<b?a:b)-radius>bound||(a>b?a:b)+radius<-bound)return 0;
        first[i]=a;span[i]=b-a;}
    {double low=0,high=1,left=.3819660112501051,right=.6180339887498949;
        double scratch[3],q[3],dl,dr,t;unsigned int iteration;
        dl=blast_axis_distance(first,span,left,horizontal,vertical,scratch,q);
        dr=blast_axis_distance(first,span,right,horizontal,vertical,scratch,q);
        /* Distance to a convex set is convex along the capsule's axis. */
        for(iteration=0;iteration<48;++iteration){
            if(high-low<1e-8)break;
            if(dl<dr){high=right;right=left;dr=dl;left=low+(high-low)*.3819660112501051;
                dl=blast_axis_distance(first,span,left,horizontal,vertical,scratch,q);}
            else{low=left;left=right;dl=dr;right=low+(high-low)*.6180339887498949;
                dr=blast_axis_distance(first,span,right,horizontal,vertical,scratch,q);}
        }
        t=(low+high)*.5;d2=blast_axis_distance(first,span,t,horizontal,vertical,point,surface);
        for(iteration=0;iteration<2;++iteration){double end=blast_axis_distance(first,span,(double)iteration,horizontal,vertical,scratch,q);
            if(end<d2){d2=end;memcpy(point,scratch,sizeof point);memcpy(surface,q,sizeof surface);}}
    }
    if(d2>radius*radius+1e-7*(1+radius*radius))return 0;
    {double sum=0,factor=d2>1e-20?radius/sqrt(d2):0;
        for(i=0;i<3;++i){double p=point[i]+(surface[i]-point[i])*factor;
            closest[i]=(float)(source[i]+p);sum+=p*p;}*distance=(float)sqrt(sum);}
    return 1;
}

/* Partial blast dismemberment never selects torso subobject zero. Radius is
 * cosmetic game units, independent of the weapon's original damage radius. */
int rd_game_sdk_blast_dismember(edict_t *entity,const float *source,float horizontal,float vertical,int at_birth)
{
    rd_corpse_geometry geometry;float best[5],directions[5][3];
    unsigned int selected[5],i,j,group;int any=0,health=entity->health;
    if(!(horizontal>=0&&horizontal<=FLT_MAX&&vertical>=0&&vertical<=FLT_MAX)||(horizontal==0&&vertical==0)||!gi.trace)return 1;
    if(!(at_birth?rd_game_sdk_birth_geometry(entity,&geometry):rd_game_sdk_corpse_geometry(entity,&geometry)))return 0;
    for(i=0;i<5;++i){best[i]=FLT_MAX;selected[i]=RD_CORPSE_MAX_BODIES;}
    for(i=0;i<geometry.count;++i){const rd_corpse_capsule *c=geometry.capsules+i;
        float closest[3],distance;
        if(c->part==PART_HEAD)group=0;
        else if((c->part==PART_BODY||c->part==PART_LEGS)&&c->subobject>=1&&c->subobject<=6)
            group=(c->part==PART_BODY?1:3)+(c->subobject>3);
        else continue;
        if(blast_capsule(c,source,horizontal,vertical,closest,&distance)&&distance<best[group]){trace_t trace;
            trace=gi.trace((float *)source,NULL,NULL,closest,NULL,MASK_SOLID);
            if(trace.startsolid||trace.allsolid||(trace.fraction<1&&trace.ent!=entity))continue;
            best[group]=distance;selected[group]=i;
            for(j=0;j<3;++j){directions[group][j]=(c->first[j]+c->last[j])*.5f-source[j];}
        }
    }
    for(group=0;group<5;++group)if(selected[group]<geometry.count){
        const rd_corpse_capsule *c=geometry.capsules+selected[group];
        if(!any){
            blast_gib_geometry=geometry;blast_gib_entity=entity;
            /* Place pieces at the visible corpse if it has already moved. */
            if(at_birth){
                rd_corpse_geometry current;
                if(rd_game_sdk_gib_geometry(entity,&current))blast_gib_geometry=current;
            }
        }
        VectorNormalize(directions[group]);SpawnGibShotOff(entity,(int)c->part,(int)c->subobject,directions[group]);any=1;
    }
    blast_gib_entity=NULL;
    /* Limb chunks are an added cosmetic response. Preserve the damage that
     * T_Damage just applied; the stock limb helper normally resets health. */
    entity->health=health;
    if(any)rd_game_sdk_died(entity,0);return 1;
}
