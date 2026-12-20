#include "rd_events.h"
#include <float.h>
#include <string.h>

static int finite_value(float v) { return v==v && v>=-FLT_MAX && v<=FLT_MAX; }
static int supported_clip(uint32_t rig,uint32_t clip)
{
#ifdef KP_RAGDOLL_STOCK_FULL_DEATHS
#define RD_STOCK_RIG_punk RD_RIG_THUG
#define RD_STOCK_RIG_shorty RD_RIG_RUNT
#define RD_STOCK_MOVE(variant, selector, move) if(rig==RD_STOCK_RIG_##variant&&clip==selector)return 1;
#include "rd_stock_moves.h"
#undef RD_STOCK_MOVE
#undef RD_STOCK_RIG_punk
#undef RD_STOCK_RIG_shorty
#endif
    if(rig==RD_RIG_THUG)return clip>=RD_CLIP_THUG_DEATH1&&clip<=RD_CLIP_THUG_DEATH5;
    if(rig==RD_RIG_VIP_STOCK||rig==RD_RIG_VIP_GMAN||rig==RD_RIG_FROSTY||rig==RD_RIG_HOMER)return clip>=1u&&clip<=5u;
#ifdef KP_RAGDOLL_CANONICAL_CLIPS
#define RD_CANONICAL_MOVE(rig_id,clip_id,selector,move) if(rig==rig_id&&clip==clip_id)return 1;
#include "rd_canonical_moves.h"
#undef RD_CANONICAL_MOVE
    return 0;
#else
    return (rig==RD_RIG_RUNT||rig==RD_RIG_FEMALE)&&clip==RD_CLIP_HUMAN_DEATH1;
#endif
}
static int event_valid(const rd_death_event *event)
{
    unsigned int i;
    if(!event || event->version!=RD_BRIDGE_VERSION || event->bytes!=sizeof *event ||
       !rd_key_valid(&event->key) ||
       (event->kind!=RD_EVENT_DEATH && event->kind!=RD_EVENT_RETIRE)) return 0;
    if(event->kind==RD_EVENT_RETIRE) return 1;
    if(!supported_clip(event->rig,event->clip)||!finite_value(event->scale))return 0;
    for(i=0;i<3;++i) if(!finite_value(event->origin[i]) || !finite_value(event->angles[i]) ||
        !finite_value(event->velocity[i])) return 0;
    if(event->impact_valid>1||event->impact_delta_valid>1||event->impact_radial>1)return 0;
    if(event->impact_verticalscale_valid>1||
       (event->impact_verticalscale_valid&&!finite_value(event->impact_verticalscale)))return 0;
    if(event->impact_delta_valid)for(i=0;i<3;++i)if(!finite_value(event->impact_delta[i]))return 0;
    if(event->impact_valid){
        if(!finite_value(event->impact_kick)||event->impact_kick<=0)return 0;
        for(i=0;i<3;++i)if(!finite_value(event->impact_point[i])||!finite_value(event->impact_direction[i]))return 0;
    }
    return 1;
}
int rd_events_reset(rd_event_channel *c,uint32_t epoch,uint32_t flags,uint32_t tick)
{
    if(!c) return 0;
    if(!epoch || epoch<=c->epoch || (flags&~RD_SESSION_LOCAL_SINGLE_PLAYER)) {
        /* Invalidate queued references even if the caller supplies bad input. */
        c->enabled=0; c->count=c->shot_count=0; return 0;
    }
    memset(c,0,sizeof *c);
    c->epoch=epoch; c->enabled=(flags==RD_SESSION_LOCAL_SINGLE_PLAYER); c->tick=tick;
    return 1;
}
int rd_events_begin_tick(rd_event_channel *c,uint32_t tick)
{
    if(!c || !c->epoch) return 0;
    if(tick<c->tick) { c->enabled=0; c->count=c->shot_count=0; return 0; }
    c->tick=tick; return 1;
}
int rd_events_spawn(rd_event_channel *c,uint32_t slot)
{
    rd_event_slot *s;
    if(!c || !c->epoch || !slot || slot>=RD_ENTITY_CAPACITY) return 0;
    s=c->slots+slot;
    if(s->generation==UINT32_MAX) { c->enabled=0; c->count=c->shot_count=0; return 0; }
    ++s->generation; s->active=1; s->reported=0; s->birth_tick=c->tick;s->death_sequence=0;
    return 1;
}
void rd_events_free(rd_event_channel *c,uint32_t slot)
{
    if(!c || !slot || slot>=RD_ENTITY_CAPACITY) return;
    c->slots[slot].active=0; c->slots[slot].reported=0;
}
int rd_events_identity(const rd_event_channel *c,uint32_t slot,rd_entity_key *key)
{
    if(key) memset(key,0,sizeof *key);
    if(!key || !c || !c->enabled || !slot || slot>=RD_ENTITY_CAPACITY ||
       !c->slots[slot].active || !c->slots[slot].generation) return 0;
    key->epoch=c->epoch; key->slot=slot; key->generation=c->slots[slot].generation;
    return 1;
}
int rd_events_identity_at(const rd_event_channel *c,uint32_t slot,uint32_t tick,rd_entity_key *key)
{
    if(!rd_events_identity(c,slot,key)) return 0;
    if(tick<c->slots[slot].birth_tick || tick>c->tick) {
        memset(key,0,sizeof *key); return 0;
    }
    return 1;
}
int rd_events_emit(rd_event_channel *c,const rd_death_event *event)
{
    rd_entity_key current;
    rd_event_slot *s;
    if(!c || !event_valid(event) || !rd_events_identity(c,event->key.slot,&current) ||
       !rd_key_equal(&current,&event->key) || event->server_tick<c->slots[event->key.slot].birth_tick ||
       event->server_tick>c->tick) return 0;
    s=c->slots+event->key.slot;
    if((event->kind==RD_EVENT_DEATH && s->reported) || (event->kind==RD_EVENT_RETIRE && s->reported!=1)) return 0;
    if(c->count==RD_EVENT_CAPACITY) { if(c->dropped!=UINT32_MAX) ++c->dropped; return 0; }
    if(event->kind==RD_EVENT_DEATH&&c->death_sequence==UINT32_MAX){c->enabled=0;c->count=c->shot_count=0;return 0;}
    c->events[(c->head+c->count)%RD_EVENT_CAPACITY]=*event;
    if(event->kind==RD_EVENT_DEATH){
        s->death_sequence=++c->death_sequence;
        c->events[(c->head+c->count)%RD_EVENT_CAPACITY].sequence=s->death_sequence;
    }
    ++c->count; s->reported=event->kind==RD_EVENT_DEATH?1u:2u;
    return 1;
}
uint32_t rd_events_drain(rd_event_channel *c,rd_death_event *events,uint32_t capacity)
{
    uint32_t copied=0;
    if(!c || !events || !capacity || capacity>RD_EVENT_CAPACITY || !c->enabled) return 0;
    while(c->count && copied<capacity) {
        rd_death_event event=c->events[c->head];
        rd_entity_key current;
        c->head=(c->head+1)%RD_EVENT_CAPACITY; --c->count;
        /* A queued death can become stale before the engine polls. */
        if(rd_events_identity(c,event.key.slot,&current) && rd_key_equal(&current,&event.key)) events[copied++]=event;
    }
    return copied;
}
int rd_events_emit_shot(rd_event_channel *c,const rd_shot_event *event)
{
    rd_shot_event *target;unsigned int i;double span=0;
    if(!c||!c->enabled||!event||event->version!=RD_BRIDGE_VERSION||event->bytes!=sizeof *event||
       event->epoch!=c->epoch||event->server_tick!=c->tick||event->sequence||event->death_sequence_limit>c->death_sequence||
       !finite_value(event->kick)||event->kick<0||event->vertical_kick_valid>1||
       (event->vertical_kick_valid&&!finite_value(event->vertical_kick))||
       (event->kick==0&&(!event->vertical_kick_valid||event->vertical_kick==0)))return 0;
    for(i=0;i<3;++i){double d;
        if(!finite_value(event->start[i])||!finite_value(event->end[i]))return 0;
        d=(double)event->end[i]-event->start[i];span+=d*d;
    }
    if(!(span>1e-12&&span<=1e12)||c->shot_sequence==UINT32_MAX)return 0;
    if(c->shot_count==RD_SHOT_CAPACITY){if(c->shot_dropped!=UINT32_MAX)++c->shot_dropped;return 0;}
    target=c->shots+(c->shot_head+c->shot_count)%RD_SHOT_CAPACITY;*target=*event;
    target->sequence=++c->shot_sequence;++c->shot_count;return 1;
}
uint32_t rd_events_drain_shots(rd_event_channel *c,rd_shot_event *events,uint32_t capacity)
{
    uint32_t count=0;
    if(!c||!c->enabled||!events||!capacity||capacity>RD_SHOT_CAPACITY)return 0;
    while(c->shot_count&&count<capacity){
        rd_shot_event *event=c->shots+c->shot_head;
        if(event->epoch==c->epoch)events[count++]=*event;
        c->shot_head=(c->shot_head+1)%RD_SHOT_CAPACITY;--c->shot_count;
    }
    return count;
}
