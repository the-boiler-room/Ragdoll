# Ragdoll (`ragdoll.dll` for KPX)

Modular client-side ragdoll physics and dismemberment plugin for **KPX** (*Kingpin: Life of Crime*).

## Architecture

- **`ragdoll.dll`** exports `KPX_GetRagdollPluginAPI` ([kpx_ragdoll_plugin.h](include/kpx_ragdoll_plugin.h)) and links ODE (`0.16.6` double-precision) + pre-fitted humanoid rig/pose banks outside the core KPX engine.
- **`src/rd_mp_tracker.c`** tracks multiplayer player/NPC snapshots, muzzle flashes, temp-event impacts, explosion LOS + limb dismemberment, and BodyQue corpse handoffs without requiring server-side mods.
- **`src/rd_runtime.c` & `src/rd_physics.c`** drive hybrid animation-fade + ODE physical ragdoll corpses and secondary weapon/explosion impacts.
- **`tools/ragdoll_game_overlay.py` + `src/rd_game_sdk.c` / `src/rd_game_corpse.c`** provide the optional single-player Kingpin 1.21 SDK hooks used by `gamex86_joyeuse.dll`.

## Building

Requires VS 2022 Build Tools (`x86`), ODE `0.16.6` (`ode_doubles.lib`), `ragdoll_data.lib`, and generated `mp_player_runtime_data.c` (paths configurable via `ODE_ROOT`, `RAGDOLL_DATA_ROOT`, and `MP_DATA_C` in `ragdoll.mak`).

```bat
build.cmd all
build-opt\ragdoll_plugin_test.exe
build-opt\ragdoll_mp_test.exe
```
