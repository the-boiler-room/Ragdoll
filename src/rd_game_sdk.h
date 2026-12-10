/* Included only by explicit generated SDK overlays in the optional build. */
#ifndef KP_RD_GAME_SDK_H
#define KP_RD_GAME_SDK_H
#include "rd_bridge.h"
struct edict_s;
void rd_game_sdk_spawn(struct edict_s *entity);
void rd_game_sdk_freed(struct edict_s *entity);
void rd_game_sdk_died(struct edict_s *entity,int was_alive);
void rd_game_sdk_partial_blast(struct edict_s *,struct edict_s *,int,int,int,int was_alive);
int rd_game_sdk_blast_dismember(struct edict_s *,const float *,float,float,int at_birth);
int rd_game_sdk_limb_gib_count(const struct edict_s *,int);
int rd_game_sdk_prevent_full_gib(struct edict_s *entity);
int rd_game_sdk_relocate_full_gib(struct edict_s *entity);
void rd_game_sdk_hit(struct edict_s *entity,const float direction[3],const float point[3],int kick,int flags);
void rd_game_sdk_hit_motion(struct edict_s *,const float *,const float *,int,int,const float *);
uint32_t rd_game_sdk_begin_shot(void);
void rd_game_sdk_shot(struct edict_s *shooter,const float start[3],const float end[3],int kick,int mod,uint32_t death_mark);
const rd_game_api *KP_RagdollGameAPI(uint32_t version,uint32_t bytes);
int rd_game_sdk_corpse_geometry(struct edict_s *,rd_corpse_geometry *);
int rd_game_sdk_birth_geometry(struct edict_s *,rd_corpse_geometry *);
int rd_game_sdk_gib_geometry(struct edict_s *,rd_corpse_geometry *);
trace_t rd_game_sdk_trace(float *,float *,float *,float *,struct edict_s *,int);
trace_t rd_game_sdk_projectile_trace(float *,float *,float *,float *,struct edict_s *,int);
int rd_game_sdk_mdx(struct edict_s *,const float *,const float *,trace_t *);
int rd_game_sdk_radius_point(struct edict_s *,const float *,float *);
float *rd_game_sdk_damage_origin(struct edict_s *);
int rd_game_sdk_can_damage(struct edict_s *,struct edict_s *);
void rd_game_sdk_gib_origin(struct edict_s *,int,int,struct edict_s *);
void rd_game_sdk_corpse_hit(struct edict_s *,const float *,const float *,int,int);
void rd_game_sdk_corpse_hit_weapon(struct edict_s *,const float *,const float *,int,int,int);
void rd_game_sdk_hit_motion_weapon(struct edict_s *,const float *,const float *,int,int,const float *,int);
void rd_game_sdk_observe_damage(struct edict_s *,struct edict_s *,const float *,const float *,int,int,int,int,const float *);
void rd_game_corpse_invalidate_cache(void);
#endif
