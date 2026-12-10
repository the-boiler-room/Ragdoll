#include "rd_bridge.h"

int rd_key_equal(const rd_entity_key *a,const rd_entity_key *b)
{
    return a && b && a->epoch==b->epoch && a->slot==b->slot && a->generation==b->generation;
}
int rd_key_valid(const rd_entity_key *key)
{
    return key && key->epoch && key->generation && key->slot>0 && key->slot<RD_ENTITY_CAPACITY;
}
int rd_game_api_valid(const rd_game_api *api)
{
    return api && api->version==RD_BRIDGE_VERSION && api->bytes==sizeof *api &&
        api->Reset && api->BeginTick && api->Drain && api->IdentityAt && api->DrainShots&&api->BindServices;
}
int rd_renderer_api_valid(const rd_renderer_api *api)
{
    return api && api->version==RD_BRIDGE_VERSION && api->bytes==sizeof *api &&
        api->Clear && api->BindFrame;
}
