#ifndef KP_RD_EVENTS_H
#define KP_RD_EVENTS_H
#include "rd_bridge.h"

typedef struct rd_event_slot_s {
    uint32_t generation,active,reported,birth_tick,death_sequence;
} rd_event_slot;
typedef struct rd_event_channel_s {
    uint32_t epoch,enabled,head,count,dropped,tick,death_sequence;
    rd_event_slot slots[RD_ENTITY_CAPACITY];
    rd_death_event events[RD_EVENT_CAPACITY];
    uint32_t shot_head,shot_count,shot_dropped,shot_sequence;
    rd_shot_event shots[RD_SHOT_CAPACITY];
} rd_event_channel;

/* Epoch must increase across map/load/policy resets. Reusing an older epoch
 * is rejected. Overflow fails closed instead of recycling a live identity. */
int rd_events_reset(rd_event_channel *channel,uint32_t epoch,uint32_t flags,uint32_t tick);
int rd_events_begin_tick(rd_event_channel *channel,uint32_t tick);
int rd_events_spawn(rd_event_channel *channel,uint32_t slot);
void rd_events_free(rd_event_channel *channel,uint32_t slot);
int rd_events_identity(const rd_event_channel *channel,uint32_t slot,rd_entity_key *key);
int rd_events_identity_at(const rd_event_channel *channel,uint32_t slot,uint32_t tick,rd_entity_key *key);
/* DEATH is once per generation. RETIRE is only emitted for a reported death.
 * A full queue drops the new record; it never overwrites an older event. */
int rd_events_emit(rd_event_channel *channel,const rd_death_event *event);
uint32_t rd_events_drain(rd_event_channel *channel,rd_death_event *events,uint32_t capacity);
int rd_events_emit_shot(rd_event_channel *,const rd_shot_event *);
uint32_t rd_events_drain_shots(rd_event_channel *,rd_shot_event *,uint32_t capacity);
#endif
