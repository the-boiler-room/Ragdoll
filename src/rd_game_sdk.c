/* Authored optional adapter compiled against the pinned SDK's own types.
 * No SDK structure, import table, or original death implementation is changed. */
#include "g_local.h"
#include "rd_game_sdk.h"
#include "rd_blast_services.h"
#include "rd_events.h"
#include <stddef.h>
#include <string.h>
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

extern mmove_t thug_move_death1;
extern mmove_t thug_move_death2,thug_move_death3,thug_move_death4,thug_move_death5;
extern mmove_t thug_move_crch_dth;
void thug_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);

static int testdeath_debug_enabled(void)
{
    cvar_t *debug_deaths;
    if (!gi.cvar) return 0;
    debug_deaths = gi.cvar("g_ragdoll_debug_deaths", "0", 0);
    return debug_deaths && debug_deaths->value != 0.0f;
}

#ifdef KP_RAGDOLL_WHORE
void whore_die(edict_t *, edict_t *, edict_t *, int, vec3_t, int, int);
#define RD_WHORE_MOVE(move,clip,selector) extern mmove_t move;
#include "rd_whore_moves.h"
#undef RD_WHORE_MOVE

static const struct {
    mmove_t *move;
    uint32_t clip;
    unsigned int selector;
} whore_deaths[] = {
#define RD_WHORE_MOVE(move,clip,selector) {&move,clip,selector},
#include "rd_whore_moves.h"
#undef RD_WHORE_MOVE
};

static int stock_whore(const edict_t *entity)
{
    return entity->die == whore_die && entity->classname &&
        !strcmp(entity->classname, "cast_whore");
}

static uint32_t whore_clip(const mmove_t *move)
{
    unsigned int i;
    for (i = 0; i < sizeof whore_deaths / sizeof *whore_deaths; ++i)
        if (whore_deaths[i].move == move) return whore_deaths[i].clip;
    return 0;
}

static void select_whore_death(edict_t *entity)
{
    cvar_t *test;
    unsigned int i;
    if (!testdeath_debug_enabled() || !whore_clip(entity->cast_info.currentmove)) return;
    test = gi.cvar("g_ragdoll_testdeath", "0", 0);
    if (!test) return;
    for (i = 0; i < sizeof whore_deaths / sizeof *whore_deaths; ++i) {
        if (test->value == (float)whore_deaths[i].selector) {
            entity->cast_info.currentmove = whore_deaths[i].move;
            return;
        }
    }
}
#endif
#ifdef KP_RAGDOLL_SEATED_BUM
extern mmove_t bum_sit_move_death_r, bum_sit_move_death_l;
void bum_sit_die(edict_t *, edict_t *, edict_t *, int, vec3_t, int, int);

static int seated_bum(const edict_t *entity)
{
    return entity->die == bum_sit_die && entity->classname &&
        !strcmp(entity->classname, "cast_bum_sit");
}

static uint32_t seated_bum_clip(const mmove_t *move)
{
    if (move == &bum_sit_move_death_r) return RD_CLIP_THUG_DEATH1;
    if (move == &bum_sit_move_death_l) return RD_CLIP_THUG_DEATH2;
    return 0;
}

static void select_seated_bum_death(edict_t *entity)
{
    cvar_t *test;
    if (!testdeath_debug_enabled() || !seated_bum_clip(entity->cast_info.currentmove)) return;
    test = gi.cvar("g_ragdoll_testdeath", "0", 0);
    if (!test) return;
    if (test->value == 1) entity->cast_info.currentmove = &bum_sit_move_death_r;
    if (test->value == 2) entity->cast_info.currentmove = &bum_sit_move_death_l;
}
#endif
#ifdef KP_RAGDOLL_VARIANTS
extern mmove_t thug2_move_death1,thug2_move_death2,thug2_move_death3,thug2_move_death4,thug2_move_death5,thug2_move_crch_dth;
void thug2_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);
static uint32_t sitting_thug_clip(const mmove_t *move)
{
    if(move==&thug2_move_death1)return RD_CLIP_THUG_DEATH1;
    if(move==&thug2_move_crch_dth)return RD_CLIP_THUG_CROUCH;
    if(move==&thug2_move_death2)return RD_CLIP_THUG_DEATH2;
    if(move==&thug2_move_death3)return RD_CLIP_THUG_DEATH3;
    if(move==&thug2_move_death4)return RD_CLIP_THUG_DEATH4;
    if(move==&thug2_move_death5)return RD_CLIP_THUG_DEATH5;
    return 0;
}
#endif
extern mmove_t runt_move_death1,bitch_move_death1;
extern mmove_t runt_move_death2,runt_move_death3,runt_move_death4,runt_move_death5;
extern mmove_t runt_move_crch_death1,runt_move_crch_death2;
extern mmove_t bitch_move_death2,bitch_move_death3,bitch_move_death4,bitch_move_death5;
extern mmove_t bitch4_move_crch_dth1,bitch4_move_crch_dth2,bitch4_move_crch_dth4;
void runt_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);
void bitch_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);
#ifdef KP_RAGDOLL_STOCK_VARIANTS
#define RD_STOCK_MOVE(variant, selector, move) extern mmove_t move;
#include "rd_stock_moves.h"
#undef RD_STOCK_MOVE
void punk_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);
void shorty_die(edict_t *,edict_t *,edict_t *,int,vec3_t,int,int);
static int stock_variant(const edict_t *entity)
{
    if(entity->classname&&!strcmp(entity->classname,"cast_punk")&&entity->die==punk_die)return 1;
    if(entity->classname&&!strcmp(entity->classname,"cast_shorty")&&entity->die==shorty_die)return 2;
    return 0;
}
typedef enum { RD_STOCK_punk=1, RD_STOCK_shorty=2 } rd_stock_family;
typedef struct { rd_stock_family family; unsigned int selector; mmove_t *move; } rd_stock_death;
static const rd_stock_death stock_deaths[]={
#define RD_STOCK_MOVE(variant, selector, move) {RD_STOCK_##variant,selector,&move},
#include "rd_stock_moves.h"
#undef RD_STOCK_MOVE
};
static const rd_stock_death *stock_death(int family,const mmove_t *move,unsigned int selector)
{
    unsigned int i;
    for(i=0;i<sizeof stock_deaths/sizeof *stock_deaths;++i){
        const rd_stock_death *row=stock_deaths+i;
        if(row->family==family&&(selector?row->selector==selector:row->move==move))return row;
    }
    return NULL;
}
#endif
static rd_event_channel channel;
static rd_game_services services;
static rd_geometry_query birth_geometry;
static int (*opening_geometry)(const rd_death_event *,int,rd_corpse_geometry *);
static int bind_services(const rd_game_services *value)
{
    const size_t birth_bytes=offsetof(rd_blast_services,OpeningGeometry);
    rd_game_corpse_invalidate_cache();
    memset(&services,0,sizeof services);birth_geometry=NULL;opening_geometry=NULL;
    if(!value)return 1;
    if(value->version!=RD_BRIDGE_VERSION||!value->Geometry||!value->Hit||
       (value->bytes!=sizeof services&&value->bytes!=birth_bytes&&value->bytes!=sizeof(rd_blast_services)))return 0;
    if(value->bytes>=birth_bytes)birth_geometry=((const rd_blast_services *)value)->BirthGeometry;
    if(value->bytes==sizeof(rd_blast_services))
        opening_geometry=((const rd_blast_services *)value)->OpeningGeometry;
    services=*value;return 1;
}
typedef struct {rd_entity_key key;uint32_t tick,valid,delta_valid,context_valid,legacy_rocket,radial;
    float point[3],direction[3],delta[3],kick,kickscale,verticalscale,post_velocity[3],gravity;} rd_fatal_hit;
static rd_fatal_hit fatal_hits[RD_ENTITY_CAPACITY];
typedef struct {rd_entity_key key;uint32_t tick,valid;float source[3],radii[2];int at_birth;} rd_pending_blast;
static rd_pending_blast pending_blasts[RD_ENTITY_CAPACITY];
static void partial_blast_tick(void);
static int finite_vector(const float *p)
{return p&&p[0]>=-FLT_MAX&&p[0]<=FLT_MAX&&p[1]>=-FLT_MAX&&p[1]<=FLT_MAX&&p[2]>=-FLT_MAX&&p[2]<=FLT_MAX;}
static uint32_t thug_clip(const mmove_t *move)
{
    if(move==&thug_move_death1)return RD_CLIP_THUG_DEATH1;
    if(move==&thug_move_crch_dth)return RD_CLIP_THUG_CROUCH;
    if(move==&thug_move_death2)return RD_CLIP_THUG_DEATH2;
    if(move==&thug_move_death3)return RD_CLIP_THUG_DEATH3;
    if(move==&thug_move_death4)return RD_CLIP_THUG_DEATH4;
    if(move==&thug_move_death5)return RD_CLIP_THUG_DEATH5;
    return 0;
}

static uint32_t human_rig(const edict_t *entity)
{
    if(!entity->classname)return 0;
#ifdef KP_RAGDOLL_WHORE
    if(stock_whore(entity))return RD_RIG_FEMALE;
#endif
#ifdef KP_RAGDOLL_SEATED_BUM
    if(seated_bum(entity))return RD_RIG_THUG;
#endif
#ifdef KP_RAGDOLL_STOCK_VARIANTS
    if(stock_variant(entity)==1)return RD_RIG_THUG;
    if(stock_variant(entity)==2)return RD_RIG_RUNT;
#endif
    if((!strcmp(entity->classname,"cast_thug")||!strcmp(entity->classname,"cast_punk2")) &&
       entity->die==thug_die)return RD_RIG_THUG;
#ifdef KP_RAGDOLL_VARIANTS
    if(!strcmp(entity->classname,"cast_thug_sit")&&entity->die==thug2_die)return RD_RIG_THUG;
#endif
    if(!strcmp(entity->classname,"cast_runt") && entity->die==runt_die)return RD_RIG_RUNT;
    if((!strcmp(entity->classname,"cast_bitch")||!strcmp(entity->classname,"cast_rosie")) &&
       entity->die==bitch_die)return RD_RIG_FEMALE;
    return 0;
}
#ifdef KP_RAGDOLL_CANONICAL_CLIPS
typedef struct {
    uint32_t rig,clip;
    unsigned int selector;
    mmove_t *move;
} rd_canonical_death;
static const rd_canonical_death canonical_deaths[]={
#define RD_CANONICAL_MOVE(rig,clip,selector,move) {rig,clip,selector,&move},
#include "rd_canonical_moves.h"
#undef RD_CANONICAL_MOVE
};
static const rd_canonical_death *canonical_death(uint32_t rig,const mmove_t *move,unsigned int selector)
{
    unsigned int i;
    for(i=0;i<sizeof canonical_deaths/sizeof *canonical_deaths;++i){
        const rd_canonical_death *row=canonical_deaths+i;
        if(row->rig==rig&&(selector?row->selector==selector:row->move==move))return row;
    }
    return NULL;
}
#endif
static uint32_t human_clip(uint32_t rig,const edict_t *entity)
{
    const mmove_t *move=entity->cast_info.currentmove;
#ifdef KP_RAGDOLL_WHORE
    if(stock_whore(entity))return whore_clip(move);
#endif
#ifdef KP_RAGDOLL_SEATED_BUM
    if(seated_bum(entity))return seated_bum_clip(move);
#endif
#ifdef KP_RAGDOLL_STOCK_VARIANTS
    {
        int family=stock_variant(entity);
        if(family){
            const rd_stock_death *row=stock_death(family,move,0);
#ifdef KP_RAGDOLL_STOCK_FULL_DEATHS
            return row?row->selector:0;
#else
            return row&&row->selector==1?RD_CLIP_HUMAN_DEATH1:0;
#endif
        }
    }
#endif
#ifdef KP_RAGDOLL_VARIANTS
    if(rig==RD_RIG_THUG&&entity->die==thug2_die)return sitting_thug_clip(move);
#endif
    if(rig==RD_RIG_THUG)return thug_clip(move);
#ifdef KP_RAGDOLL_CANONICAL_CLIPS
    {
        const rd_canonical_death *row=canonical_death(rig,move,0);
        return row?row->clip:0;
    }
#else
    if((rig==RD_RIG_RUNT && move==&runt_move_death1) ||
       (rig==RD_RIG_FEMALE && move==&bitch_move_death1))return RD_CLIP_HUMAN_DEATH1;
    return 0;
#endif
}
#ifndef KP_RAGDOLL_CANONICAL_CLIPS
static int human_known_death(uint32_t rig,const mmove_t *move)
{
    const mmove_t *runt[]={&runt_move_death1,&runt_move_death2,&runt_move_death3,
        &runt_move_death4,&runt_move_death5,&runt_move_crch_death1,&runt_move_crch_death2};
    const mmove_t *female[]={&bitch_move_death1,&bitch_move_death2,&bitch_move_death3,
        &bitch_move_death4,&bitch_move_death5,&bitch4_move_crch_dth1,&bitch4_move_crch_dth2,&bitch4_move_crch_dth4};
    unsigned int i;
    if(rig==RD_RIG_RUNT)for(i=0;i<sizeof runt/sizeof *runt;++i)if(move==runt[i])return 1;
    if(rig==RD_RIG_FEMALE)for(i=0;i<sizeof female/sizeof *female;++i)if(move==female[i])return 1;
    return 0;
}
#endif

static int bounds_valid(void)
{
    return g_edicts && globals.edict_size==sizeof(edict_t) && globals.max_edicts>0 &&
        game.maxentities>0 &&
        globals.num_edicts>=0 && globals.num_edicts<=globals.max_edicts &&
        globals.num_edicts<=game.maxentities;
}

static uint32_t slot_of(const edict_t *entity)
{
    uintptr_t base=(uintptr_t)g_edicts,address=(uintptr_t)entity,offset;
    uint32_t slot;
    if(!entity || address<base || !bounds_valid()) return 0;
    offset=address-base;
    if(offset%sizeof *entity) return 0;
    slot=(uint32_t)(offset/sizeof *entity);
    if(slot>=(uint32_t)globals.num_edicts || slot>=RD_ENTITY_CAPACITY) return 0;
    return slot;
}
int rd_game_sdk_prevent_full_gib(edict_t *entity)
{
    cvar_t *mode;
    if(!channel.enabled||!slot_of(entity)||!entity->inuse||entity->client||
       !human_rig(entity)||!gi.cvar)return 0;
    mode=gi.cvar("cl_ragdoll_nogib","1",CVAR_ARCHIVE);
    return mode&&mode->value==1;
}
static int reset(uint32_t epoch,uint32_t flags,uint32_t tick)
{
    uint32_t i,limit;
    rd_game_corpse_invalidate_cache();
    bind_services(NULL);
    memset(fatal_hits,0,sizeof fatal_hits);memset(pending_blasts,0,sizeof pending_blasts);
    if(!rd_events_reset(&channel,epoch,flags,tick)) return 0;
    if(gi.cvar) gi.cvar("g_ragdoll_debug_deaths","0",0);
    /* ReadGame replaces the edict allocation before ReadLevel populates it.
     * Disabled/loading contexts must not inspect that transitional storage. */
    if(!channel.enabled) return 1;
    if(!bounds_valid()) {
        channel.enabled=0; return 0;
    }
    /* Save/load restores edicts without G_InitEdict. Fresh epoch identities
     * cover loaded living actors; old corpses get no synthetic death event. */
    limit=(uint32_t)globals.num_edicts<RD_ENTITY_CAPACITY?(uint32_t)globals.num_edicts:RD_ENTITY_CAPACITY;
    for(i=1;i<limit;++i) if(g_edicts[i].inuse && !rd_events_spawn(&channel,i)) return 0;
    return 1;
}
static uint32_t drain(rd_death_event *events,uint32_t capacity)
{ return rd_events_drain(&channel,events,capacity); }
static int begin_tick(uint32_t tick) { int ok=rd_events_begin_tick(&channel,tick);rd_game_corpse_invalidate_cache();if(ok)partial_blast_tick();return ok; }
static uint32_t drain_shots(rd_shot_event *events,uint32_t capacity)
{return rd_events_drain_shots(&channel,events,capacity);}
static int identity_at(uint32_t slot,uint32_t tick,rd_entity_key *key)
{
    if(!bounds_valid() || slot>=RD_ENTITY_CAPACITY || slot>=(uint32_t)globals.num_edicts || !g_edicts[slot].inuse) {
        if(key) memset(key,0,sizeof *key); return 0;
    }
    return rd_events_identity_at(&channel,slot,tick,key);
}
static rd_death_event *queued_death(const rd_entity_key *key)
{
    uint32_t i;
    for(i=0;i<channel.count;++i){
        rd_death_event *event=channel.events+(channel.head+channel.count-1-i)%RD_EVENT_CAPACITY;
        if(event->kind==RD_EVENT_DEATH&&event->server_tick==channel.tick&&rd_key_equal(key,&event->key))
            return event;
    }
    return NULL;
}
static int corpse_geometry(edict_t *entity,rd_corpse_geometry *out,int at_birth,int include_hidden)
{
    rd_entity_key key;unsigned int i,n=0;uint32_t slot=slot_of(entity);
    rd_geometry_query query=at_birth&&birth_geometry?birth_geometry:services.Geometry;
    const rd_death_event *event;
    if(!out||!slot||!channel.enabled||!entity->inuse||entity->health>0||
        entity->deadflag!=DEAD_DEAD||channel.slots[slot].reported!=1||
        !identity_at(slot,channel.tick,&key))return 0;
    event=at_birth&&opening_geometry?queued_death(&key):NULL;
    if(!(event&&opening_geometry(event,entity->s.frame,out))&&(!query||!query(&key,out)))return 0;
    if(out->count>RD_CORPSE_MAX_BODIES)return 0;
    for(i=0;i<out->count;++i){rd_corpse_capsule c=out->capsules[i];
        unsigned int j;
        if(c.part>=3||c.subobject>=8||c.body>=RD_CORPSE_MAX_BODIES)return 0;
        if(!finite_vector(c.first)||!finite_vector(c.last)||!(c.radius>0&&c.radius<FLT_MAX))return 0;
        if(!include_hidden&&(entity->s.model_parts[c.part].invisible_objects&(1u<<c.subobject)))continue;
        for(j=0;j<3;++j){float low=(c.first[j]<c.last[j]?c.first[j]:c.last[j])-c.radius;
            float high=(c.first[j]>c.last[j]?c.first[j]:c.last[j])+c.radius;
            if(!n||low<out->minimum[j])out->minimum[j]=low;if(!n||high>out->maximum[j])out->maximum[j]=high;}
        out->capsules[n++]=c;
    }out->count=n;for(i=0;i<3;++i)out->center[i]=(out->minimum[i]+out->maximum[i])*.5f;return n>0;
}
int rd_game_sdk_corpse_geometry(edict_t *entity,rd_corpse_geometry *out)
{
    return corpse_geometry(entity,out,0,0);
}
int rd_game_sdk_birth_geometry(edict_t *entity,rd_corpse_geometry *out)
{
    return corpse_geometry(entity,out,1,0);
}
int rd_game_sdk_gib_geometry(edict_t *entity,rd_corpse_geometry *out)
{
    /* SpawnGibShotOff masks the removed part before spawning the chunks.
     * During this callback the physics snapshot still contains that part. */
    return corpse_geometry(entity,out,0,1);
}
static int tuning_pair(const cvar_t *value,int signed_vertical,float pair[2])
{
    char *end;double horizontal,vertical;
    if(!value)return 0;
    if(!value->string)horizontal=vertical=value->value;
    else{horizontal=strtod(value->string,&end);if(end==value->string)return 0;
        while(isspace((unsigned char)*end))++end;vertical=horizontal;
        if(*end){char *start=end;vertical=strtod(start,&end);if(end==start)return 0;
            while(isspace((unsigned char)*end))++end;if(*end)return 0;}}
    if(!(horizontal>=0&&horizontal<=FLT_MAX&&vertical>=(signed_vertical?-FLT_MAX:0)&&vertical<=FLT_MAX))return 0;
    pair[0]=(float)horizontal;pair[1]=(float)vertical;return 1;
}
static void weapon_kickscale(int mod,int radial,float scale[2])
{
    const char *name=NULL,*fallback="1";cvar_t *v;float def_h=1,def_v=1;
    int base_mod=mod&~MOD_FRIENDLY_FIRE;
    scale[0]=scale[1]=1;
    switch(base_mod){
    case MOD_PISTOL:name="pistol";fallback="20 5";def_h=20;def_v=5;break;
    case MOD_SILENCER:name="silenced_pistol";fallback="15 4";def_h=15;def_v=4;break;
    case MOD_SHOTGUN:case MOD_SSHOTGUN:name="shotgun";fallback="0.27 0.25";def_h=0.27f;def_v=0.25f;break;
    case MOD_MACHINEGUN:name="tommygun";fallback="20 10";def_h=20;def_v=10;break;
    case MOD_BARMACHINEGUN:name="hmg";fallback="1.5 0.3";def_h=1.5f;def_v=0.3f;break;
    case MOD_GRENADE:case MOD_G_SPLASH:case MOD_HANDGRENADE:case MOD_HG_SPLASH:
        name="grenade_launcher";fallback="0.8 0.2";def_h=0.8f;def_v=0.2f;break;
    case MOD_ROCKET:case MOD_R_SPLASH:name="bazooka";fallback="1 0.3";def_h=1;def_v=0.3f;break;
    case MOD_FLAMETHROWER:name="flamethrower";fallback="0 1";def_h=0;def_v=1;break;
    case MOD_BLACKJACK:name="blackjack";fallback="20 1";def_h=20;def_v=1;break;
    case MOD_CROWBAR:name="crowbar";fallback="15 1";def_h=15;def_v=1;break;
    default:
        if(!radial&&base_mod!=MOD_BARREL&&base_mod!=MOD_EXPLOSIVE&&base_mod!=MOD_BOMB){
            name="tommygun";fallback="20 10";def_h=20;def_v=10;
        }
        break;
    }
    scale[0]=def_h;scale[1]=def_v;
    if(!name||!gi.cvar)return;
    {char variable[80];snprintf(variable,sizeof variable,"cl_ragdoll_kick_%s",name);
        v=gi.cvar(variable,(char *)fallback,CVAR_ARCHIVE);}
    /* A scalar retains the original all-axis multiplier. */
    tuning_pair(v,1,scale);
}
void rd_game_sdk_corpse_hit_weapon(edict_t *entity,const float *direction,const float *point,int kick,int flags,int mod)
{
    rd_corpse_geometry geometry;rd_entity_key key;uint32_t slot=slot_of(entity);
    if(!slot||!services.Hit||kick<=0||(flags&DAMAGE_NO_KNOCKBACK)||!finite_vector(point)||!finite_vector(direction)||
        !rd_game_sdk_corpse_geometry(entity,&geometry)||!identity_at(slot,channel.tick,&key))return;
    {float scale[2];double horizontal,vertical;weapon_kickscale(mod,(flags&DAMAGE_RADIUS)!=0,scale);
        horizontal=(double)kick*scale[0];vertical=(double)kick*scale[1];
        if(horizontal<=FLT_MAX&&vertical>=-FLT_MAX&&vertical<=FLT_MAX&&(horizontal>0||vertical!=0))
            services.Hit(&key,point,direction,(float)horizontal,(float)vertical,(flags&DAMAGE_RADIUS)!=0);}
}
void rd_game_sdk_corpse_hit(edict_t *entity,const float *direction,const float *point,int kick,int flags)
{rd_game_sdk_corpse_hit_weapon(entity,direction,point,kick,flags,MOD_UNKNOWN);}
void rd_game_sdk_spawn(edict_t *entity)
{
    uint32_t slot=slot_of(entity);
    if(slot && entity->inuse){memset(fatal_hits+slot,0,sizeof *fatal_hits);memset(pending_blasts+slot,0,sizeof *pending_blasts);rd_events_spawn(&channel,slot);}
}
void rd_game_sdk_freed(edict_t *entity)
{
    uint32_t slot=slot_of(entity);
    if(slot){rd_game_corpse_invalidate_cache();memset(fatal_hits+slot,0,sizeof *fatal_hits);memset(pending_blasts+slot,0,sizeof *pending_blasts);rd_events_free(&channel,slot);}
}
void rd_game_sdk_hit(edict_t *entity,const float *direction,const float *point,int kick,int flags)
{
    uint32_t slot=slot_of(entity);rd_fatal_hit *hit;double size;unsigned int i;
    if(!slot||!channel.enabled||!entity->inuse||entity->deadflag==DEAD_DEAD)return;
    hit=fatal_hits+slot;hit->valid=hit->delta_valid=hit->context_valid=hit->legacy_rocket=hit->radial=0;
    if(kick<=0||(flags&DAMAGE_NO_KNOCKBACK)||!finite_vector(point)||!finite_vector(direction))return;
    if(!identity_at(slot,channel.tick,&hit->key))return;
    size=sqrt((double)direction[0]*direction[0]+(double)direction[1]*direction[1]+(double)direction[2]*direction[2]);
    if(!(size>1e-12))return;
    for(i=0;i<3;++i){hit->point[i]=point[i];hit->direction[i]=(float)(direction[i]/size);}
    hit->kick=(float)kick;hit->kickscale=hit->verticalscale=1;hit->tick=channel.tick;hit->valid=1;
}
void rd_game_sdk_hit_motion(edict_t *entity,const float *direction,const float *point,int kick,int flags,const float *before)
{
    uint32_t slot=slot_of(entity);unsigned int i;
    rd_game_sdk_hit(entity,direction,point,kick,flags);
    if(!slot||!fatal_hits[slot].valid||!finite_vector(before)||!finite_vector(entity->velocity))return;
    for(i=0;i<3;++i)fatal_hits[slot].delta[i]=entity->velocity[i]-before[i];
    if(finite_vector(fatal_hits[slot].delta))fatal_hits[slot].delta_valid=1;
}
uint32_t rd_game_sdk_begin_shot(void){return channel.enabled?channel.death_sequence:0;}
void rd_game_sdk_hit_motion_weapon(edict_t *entity,const float *direction,const float *point,int kick,int flags,const float *before,int mod)
{
    uint32_t slot=slot_of(entity);rd_game_sdk_hit_motion(entity,direction,point,kick,flags,before);
    if(slot&&fatal_hits[slot].valid){float scale[2];weapon_kickscale(mod,(flags&DAMAGE_RADIUS)!=0,scale);
        fatal_hits[slot].kickscale=scale[0];fatal_hits[slot].verticalscale=scale[1];}
}
void rd_game_sdk_observe_damage(edict_t *entity,edict_t *inflictor,const float *direction,
    const float *point,int damage,int kick,int flags,int mod,const float *before)
{
    uint32_t slot=slot_of(entity);float radial[3];const float *axis=direction;unsigned int i;
    if(!slot||!channel.enabled)return;
    /* The original burn tick has damage 1, kick 0, a zero direction, and
     * DAMAGE_NO_KNOCKBACK. Give this cosmetic weapon control a usable input
     * without changing the server's damage or living knockback. */
    if((mod&~MOD_FRIENDLY_FIRE)==MOD_FLAMETHROWER&&damage>0){
        if(kick<=0)kick=damage;
        flags&=~DAMAGE_NO_KNOCKBACK;
        if(finite_vector(axis)&&axis[0]==0&&axis[1]==0&&axis[2]==0&&inflictor&&
           finite_vector(inflictor->s.origin)){
            rd_corpse_geometry geometry;int captured=rd_game_sdk_corpse_geometry(entity,&geometry);
            for(i=0;i<3;++i)radial[i]=(captured?geometry.center[i]:
                entity->s.origin[i]+(entity->mins[i]+entity->maxs[i])*.5f)-inflictor->s.origin[i];
            axis=radial;
        }
    }
    /* Change only the cosmetic observation. The original damage function keeps
     * its direction, point, damage, and knockback arguments. */
    if(flags&DAMAGE_RADIUS){
        rd_corpse_geometry geometry;const float *source=inflictor?inflictor->s.origin:point;
        if(finite_vector(source)){
            int captured=rd_game_sdk_corpse_geometry(entity,&geometry);
            for(i=0;i<3;++i)radial[i]=(captured?geometry.center[i]:
                entity->s.origin[i]+(entity->mins[i]+entity->maxs[i])*.5f)-source[i];
            axis=radial;
        }
    }
    if(!before){rd_game_sdk_corpse_hit_weapon(entity,axis,point,kick,flags,mod);return;}
    rd_game_sdk_hit_motion_weapon(entity,axis,point,kick,flags,before,mod);
    if(fatal_hits[slot].valid)fatal_hits[slot].radial=(flags&DAMAGE_RADIUS)!=0;
    if(entity->inuse&&entity->deadflag!=DEAD_DEAD&&inflictor&&inflictor->classname&&!strcmp(inflictor->classname,"rocket")&&
       finite_vector(before)&&finite_vector(entity->velocity)&&entity->gravity>=-FLT_MAX&&entity->gravity<=FLT_MAX&&
       identity_at(slot,channel.tick,&fatal_hits[slot].key)){
        fatal_hits[slot].tick=channel.tick;fatal_hits[slot].context_valid=1;
        fatal_hits[slot].legacy_rocket=1;fatal_hits[slot].gravity=entity->gravity;
        memcpy(fatal_hits[slot].post_velocity,entity->velocity,sizeof entity->velocity);
    }
}
static void partial_blast_tick(void)
{
    unsigned int i,limit;
    if(!channel.enabled||!bounds_valid())return;
    limit=(unsigned int)globals.num_edicts<RD_ENTITY_CAPACITY?(unsigned int)globals.num_edicts:RD_ENTITY_CAPACITY;
    for(i=1;i<limit;++i)if(pending_blasts[i].valid){
        rd_pending_blast *p=pending_blasts+i;rd_entity_key key;edict_t *e=g_edicts+i;
        if(channel.tick<p->tick||channel.tick-p->tick>10||!identity_at(i,channel.tick,&key)||
           !rd_key_equal(&key,&p->key)||e->health>0||e->deadflag!=DEAD_DEAD||e->takedamage!=DAMAGE_YES)
            p->valid=0;
        else if(rd_game_sdk_blast_dismember(e,p->source,p->radii[0],p->radii[1],p->at_birth))p->valid=0;
    }
}
void rd_game_sdk_partial_blast(edict_t *entity,edict_t *inflictor,int damage,int flags,int mod,int was_alive)
{
    uint32_t slot=slot_of(entity);const char *name;const char *fallback;cvar_t *setting;rd_pending_blast blast;
    mod&=~MOD_FRIENDLY_FIRE;
    /* rocket_touch applies direct damage separately and excludes that
     * target from T_RadiusDamage. It still gets the explosion's limb test. */
    if(!slot||!channel.enabled||damage<=0||(!(flags&DAMAGE_RADIUS)&&mod!=MOD_ROCKET)||!inflictor||
       !finite_vector(inflictor->s.origin)||entity->health>0||entity->deadflag!=DEAD_DEAD||
       entity->takedamage!=DAMAGE_YES||channel.slots[slot].reported!=1||!human_rig(entity)||!gi.cvar)return;
    switch(mod){
    case MOD_GRENADE:case MOD_G_SPLASH:case MOD_HANDGRENADE:case MOD_HG_SPLASH:case MOD_HELD_GRENADE:
        name="cl_ragdoll_gibradius_grenade_launcher";fallback="85";
        memset(&blast,0,sizeof blast);blast.radii[0]=blast.radii[1]=85;break;
    case MOD_ROCKET:case MOD_R_SPLASH:name="cl_ragdoll_gibradius_bazooka";fallback="80 30";
        memset(&blast,0,sizeof blast);blast.radii[0]=80;blast.radii[1]=30;break;
    default:return;
    }
    setting=gi.cvar((char *)name,(char *)fallback,CVAR_ARCHIVE);
    tuning_pair(setting,0,blast.radii);
    if(blast.radii[0]==0&&blast.radii[1]==0)return;
    if(!identity_at(slot,channel.tick,&blast.key))return;
    blast.valid=1;blast.tick=channel.tick;blast.at_birth=was_alive;
    memcpy(blast.source,inflictor->s.origin,sizeof blast.source);
    if(!rd_game_sdk_blast_dismember(entity,blast.source,blast.radii[0],blast.radii[1],blast.at_birth))
        pending_blasts[slot]=blast;
    else if(was_alive){
        rd_death_event *event=queued_death(&blast.key);
        unsigned int part;
        if(event)for(part=0;part<3;++part)event->invisible_objects[part]=entity->s.model_parts[part].invisible_objects;
    }
}
static double box_entry(const float *start,const float *end,const float *minimum,const float *maximum)
{
    double first=0,last=1;unsigned int i;
    if(!finite_vector(minimum)||!finite_vector(maximum))return 1;
    for(i=0;i<3;++i){double d=(double)end[i]-start[i],a,b;
        if(d==0){if(start[i]<minimum[i]||start[i]>maximum[i])return 1;continue;}
        a=((double)minimum[i]-start[i])/d;b=((double)maximum[i]-start[i])/d;
        if(a>b){double t=a;a=b;b=t;}if(a>first)first=a;if(b<last)last=b;
        if(first>last)return 1;
    }
    return first;
}
void rd_game_sdk_shot(edict_t *shooter,const float *start,const float *end,int kick,int mod,uint32_t mark)
{
    rd_shot_event event;trace_t world_trace;uint32_t i;double limit;
    /* Current-pose damage now supplies each corpse impulse synchronously.
     * Legacy cosmetic rays are retained only when those services are absent. */
    if(services.Geometry&&services.Hit)return;
    if(!channel.enabled||!bounds_valid()||!slot_of(shooter)||!gi.trace||kick<=0||
       mod==MOD_BLACKJACK||mod==MOD_CROWBAR||mark>channel.death_sequence||!finite_vector(start)||!finite_vector(end))return;
    /* Cosmetic visibility uses the actual spread ray, original world/BSP
     * trace, and conservative live/prop boxes. Old server corpse boxes do
     * not hide the moved physics body. Both clip contents are excluded. */
    world_trace=gi.trace((float *)start,NULL,NULL,(float *)end,shooter,MASK_SOLID);
    if(world_trace.startsolid||world_trace.allsolid||!(world_trace.fraction>=0&&world_trace.fraction<=1))return;
    limit=world_trace.fraction;
    for(i=1;i<(uint32_t)globals.num_edicts;++i){
        edict_t *other=g_edicts+i;double at;
        if(other==shooter||!other->inuse||other->solid!=SOLID_BBOX)continue;
        if(i<RD_ENTITY_CAPACITY&&channel.slots[i].reported==1&&channel.slots[i].death_sequence<=mark)continue;
        at=box_entry(start,end,other->absmin,other->absmax);if(at<limit)limit=at;
    }
    memset(&event,0,sizeof event);event.version=RD_BRIDGE_VERSION;event.bytes=sizeof event;
    event.epoch=channel.epoch;event.server_tick=channel.tick;event.death_sequence_limit=mark;
    {float scale[2];double horizontal,vertical;weapon_kickscale(mod,0,scale);
        horizontal=(double)kick*scale[0];vertical=(double)kick*scale[1];
        if(!(horizontal<=FLT_MAX&&vertical>=-FLT_MAX&&vertical<=FLT_MAX&&(horizontal>0||vertical!=0)))return;
        event.kick=(float)horizontal;event.vertical_kick_valid=1;event.vertical_kick=(float)vertical;}
    for(i=0;i<3;++i){event.start[i]=start[i];event.end[i]=(float)(start[i]+limit*((double)end[i]-start[i]));}
    rd_events_emit_shot(&channel,&event);
}
void rd_game_sdk_died(edict_t *entity,int was_alive)
{
    rd_death_event event;
    uint32_t slot=slot_of(entity),i,clip,rig;
    int supported;
    memset(&event,0,sizeof event);
    if(!slot || !identity_at(slot,channel.tick,&event.key)) return;
    rig=human_rig(entity);
    supported=entity->inuse && !entity->client && rig &&
        entity->health<=0 && entity->takedamage!=DAMAGE_NO && entity->deadflag==DEAD_DEAD &&
        !(entity->svflags&SVF_NOCLIENT) &&
        entity->s.num_parts>=3 && entity->s.model_parts[PART_HEAD].modelindex &&
        entity->s.model_parts[PART_BODY].modelindex && entity->s.model_parts[PART_LEGS].modelindex;
    /* Prototype selector: 0 keeps the original choice; 1-5 lock standing
     * death1-5, and 6 locks crouch. Observe original side effects first and
     * override only known, newly dead thug moves in an enabled local context.
     * The older death1-only switch remains compatible with prior profiles. */
#ifdef KP_RAGDOLL_SEATED_BUM
    if(seated_bum(entity)){
        if(supported && was_alive)select_seated_bum_death(entity);
    }else
#endif
    if(supported && rig==RD_RIG_THUG && was_alive && testdeath_debug_enabled() && human_clip(rig,entity)
#ifdef KP_RAGDOLL_STOCK_VARIANTS
       && !stock_variant(entity)
#endif
       ) {
        mmove_t *moves[6]={&thug_move_death1,&thug_move_death2,&thug_move_death3,
            &thug_move_death4,&thug_move_death5,&thug_move_crch_dth};
        cvar_t *test;
#ifdef KP_RAGDOLL_VARIANTS
        if(entity->die==thug2_die){
            moves[0]=&thug2_move_death1;moves[1]=&thug2_move_death2;moves[2]=&thug2_move_death3;
            moves[3]=&thug2_move_death4;moves[4]=&thug2_move_death5;moves[5]=&thug2_move_crch_dth;
        }
#endif
        test=gi.cvar("g_ragdoll_testdeath","0",0);
        if(test && test->value>=1 && test->value<=6 && test->value==(int)test->value)
            entity->cast_info.currentmove=moves[(int)test->value-1];
        else if((!test || test->value==0) && entity->cast_info.currentmove!=moves[5]) {
            cvar_t *legacy=gi.cvar("g_ragdoll_testdeath1","0",0);
            if(legacy && legacy->value!=0)entity->cast_info.currentmove=moves[0];
        }
    }
#ifdef KP_RAGDOLL_STOCK_VARIANTS
    if(supported&&was_alive&&testdeath_debug_enabled()){
        int family=stock_variant(entity);
        if(family&&stock_death(family,entity->cast_info.currentmove,0)){
            cvar_t *test=gi.cvar("g_ragdoll_testdeath","0",0);
#ifdef KP_RAGDOLL_STOCK_FULL_DEATHS
            if(test&&test->value>=1&&test->value<=10&&test->value==(unsigned int)test->value){
                const rd_stock_death *row=stock_death(family,NULL,(unsigned int)test->value);
                if(row)entity->cast_info.currentmove=row->move;
            }
#else
            if(test&&(test->value==1
#ifndef KP_RAGDOLL_CANONICAL_CLIPS
                     ||test->value==0
#endif
                     ))entity->cast_info.currentmove=stock_death(family,NULL,1)->move;
#endif
        }
    }
#endif
#ifdef KP_RAGDOLL_WHORE
    if(stock_whore(entity)){
        if(supported && was_alive)select_whore_death(entity);
    }else
#endif
#ifdef KP_RAGDOLL_CANONICAL_CLIPS
    /* Default selection keeps the original SDK move and its frame callbacks.
     * Test locks may replace only a recognized, newly dead canonical move. */
    if(supported&&was_alive&&testdeath_debug_enabled()&&canonical_death(rig,entity->cast_info.currentmove,0)
#ifdef KP_RAGDOLL_STOCK_VARIANTS
       && !stock_variant(entity)
#endif
       ){
        cvar_t *test=gi.cvar("g_ragdoll_testdeath","0",0);
        if(test&&test->value>=1&&test->value<=8&&test->value==(unsigned int)test->value){
            const rd_canonical_death *row=canonical_death(rig,NULL,(unsigned int)test->value);
            if(row)entity->cast_info.currentmove=row->move;
        }
    }
#else
    /* These bases currently have one completed clip. Both the all-completed
     * pool (0) and the death1 lock (1) select it after original effects run.
     * Other explicit locks retain the original fallback until completed. */
    if(supported && rig!=RD_RIG_THUG && was_alive && testdeath_debug_enabled() && human_known_death(rig,entity->cast_info.currentmove)){
        cvar_t *test=gi.cvar("g_ragdoll_testdeath","0",0);
        if(test && (test->value==0 || test->value==1))entity->cast_info.currentmove=
            rig==RD_RIG_RUNT?&runt_move_death1:&bitch_move_death1;
    }
#endif
    /* Unknown/scripted deaths and uncompleted explicit locks stay original. */
    clip=human_clip(rig,entity);supported=supported&&clip!=0;
    if(!supported&&was_alive&&entity->health<=0&&gi.cvar&&gi.dprintf){
        cvar_t *debug=gi.cvar("cl_ragdoll_debug","0",0);
        if(debug&&debug->value!=0)gi.dprintf("cl_ragdoll: original death slot=%u class=%s reason=%s\n",
            slot,entity->classname?entity->classname:"<none>",
            !rig?
            "unsupported class/animation variant":!clip?"unsupported death move":"gib, hidden, or incomplete model");
    }
    if(supported && !was_alive) {
        rd_death_event *queued=queued_death(&event.key);
        if(queued)for(i=0;i<3;++i)queued->invisible_objects[i]=entity->s.model_parts[i].invisible_objects;
        return;
    }
    event.version=RD_BRIDGE_VERSION; event.bytes=sizeof event;
    event.kind=supported?RD_EVENT_DEATH:RD_EVENT_RETIRE;
    event.rig=rig;
    event.clip=clip;
    /* Engine snapshot ticks are explicit: SDK level.framenum can differ
     * during map startup and save/load recovery. */
    event.server_tick=channel.tick;
    if(supported) {
        for(i=0;i<8;++i) {
            event.model_indices[i]=entity->s.model_parts[i].modelindex;
            event.invisible_objects[i]=entity->s.model_parts[i].invisible_objects;
        }
        memcpy(event.origin,entity->s.origin,sizeof event.origin);
        memcpy(event.angles,entity->s.angles,sizeof event.angles);
        if(fatal_hits[slot].context_valid&&fatal_hits[slot].legacy_rocket&&fatal_hits[slot].tick==channel.tick&&
           rd_key_equal(&fatal_hits[slot].key,&event.key)){
            /* Thug/runt rocket deaths replace damage knockback with a
             * scripted 501-unit launch and gravity .7. An admitted ragdoll
             * uses the recorded damage motion instead, including the
             * server height reference; original death side effects remain.
             * Keep this independent of positive kick: no-knockback deaths
             * must not acquire that scripted launch either. */
            memcpy(entity->velocity,fatal_hits[slot].post_velocity,sizeof entity->velocity);
            entity->gravity=fatal_hits[slot].gravity;
        }
        memcpy(event.velocity,entity->velocity,sizeof event.velocity);
        event.scale=entity->s.scale;
        if(fatal_hits[slot].valid&&fatal_hits[slot].tick==channel.tick&&rd_key_equal(&fatal_hits[slot].key,&event.key)){
            event.impact_delta_valid=fatal_hits[slot].delta_valid;
            memcpy(event.impact_delta,fatal_hits[slot].delta,sizeof event.impact_delta);
            event.impact_valid=1;event.impact_kick=fatal_hits[slot].kick;
            event.impact_kickscale_valid=1;event.impact_kickscale=fatal_hits[slot].kickscale;
            event.impact_radial=fatal_hits[slot].radial;
            event.impact_verticalscale_valid=1;event.impact_verticalscale=fatal_hits[slot].verticalscale;
            memcpy(event.impact_point,fatal_hits[slot].point,sizeof event.impact_point);
            memcpy(event.impact_direction,fatal_hits[slot].direction,sizeof event.impact_direction);
        }
    }
    if(was_alive)fatal_hits[slot].valid=fatal_hits[slot].context_valid=0;
    rd_game_corpse_invalidate_cache();
    rd_events_emit(&channel,&event);
}
const rd_game_api *KP_RagdollGameAPI(uint32_t version,uint32_t bytes)
{
    static const rd_game_api api={RD_BRIDGE_VERSION,sizeof(rd_game_api),reset,begin_tick,drain,identity_at,drain_shots,bind_services};
    if(version!=RD_BRIDGE_VERSION || bytes!=sizeof api) return NULL;
    return &api;
}
