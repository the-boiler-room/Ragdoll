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
/* Stock frame-0 vertex positions (in asset part order) for runtime adaptation of custom/HD MP player MDXs. */
const float (*rd_mp_player_rest_vertices(const struct rd_runtime_asset_s *asset))[3];
/* Crash mod VIP player models: stock Crash VIP (pak1.pak) and Hypov8/G-Man HD VIP (kpx_crash_hypov8.pak). */
const struct rd_runtime_asset_s *rd_vip_stock_runtime_asset(void);
const struct rd_runtime_asset_s *rd_vip_gman_runtime_asset(void);
/* Xmas player models: Frosty, Homer (xmas), Elf, Snowman, Santa (crash_xmas), Santa-thug (thugfloorxmas). */
const struct rd_runtime_asset_s *rd_xmas_frosty_runtime_asset(void);
const struct rd_runtime_asset_s *rd_xmas_homer_runtime_asset(void);
const struct rd_runtime_asset_s *rd_xmas_female_elf_runtime_asset(void);
const struct rd_runtime_asset_s *rd_xmas_male_snowman_runtime_asset(void);
const struct rd_runtime_asset_s *rd_xmas_male_santa_runtime_asset(void);
const struct rd_runtime_asset_s *rd_xmas_thugfloor_runtime_asset(void);
#endif
