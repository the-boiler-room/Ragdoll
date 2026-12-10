/* Optional extension to the size-checked local game services table. */
#ifndef KP_RD_BLAST_SERVICES_H
#define KP_RD_BLAST_SERVICES_H
#include "rd_bridge.h"

typedef int (*rd_geometry_query)(const rd_entity_key *,rd_corpse_geometry *);

typedef struct {
    rd_game_services base;
    rd_geometry_query BirthGeometry;
    int (*OpeningGeometry)(const rd_death_event *,int frame,rd_corpse_geometry *);
} rd_blast_services;
#endif
