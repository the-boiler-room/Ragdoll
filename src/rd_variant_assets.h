#ifndef KP_RD_VARIANT_ASSETS_H
#define KP_RD_VARIANT_ASSETS_H
#include <stdint.h>
struct rd_runtime_asset_s;
/* Model/frame adapters retain one of the three canonical anatomical IDs. */
typedef struct {
    uint32_t rig;
    const struct rd_runtime_asset_s *asset;
} rd_model_variant;
/* Generated, immutable, local companion bank; linked only by explicit builds. */
const rd_model_variant *rd_compiled_variant_bank(uint32_t *count);
/* Separate original-pose companions for punk/shorty; explicit candidate only. */
const rd_model_variant *rd_stock_variant_bank(uint32_t *count);
const struct rd_runtime_asset_s *rd_bum_sit_candidate_asset(void);
const struct rd_runtime_asset_s *rd_whore_candidate_asset(void);
const struct rd_runtime_asset_s *rd_whore_bald_head_candidate_asset(void);
const struct rd_runtime_asset_s *rd_whore_pony_head_candidate_asset(void);
const rd_model_variant *rd_mp_player_variant_bank(uint32_t *count);
#endif
