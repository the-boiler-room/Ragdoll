# Ragdoll (`ragdoll.dll` for KPX)

Modular client-side ragdoll physics and dismemberment plugin for **KPX** (*Kingpin: Life of Crime*).

## Architecture

- **`ragdoll.dll` / `ragdoll.so`** exports `KPX_GetRagdollPluginAPI` ([include/kpx_ragdoll_plugin.h](include/kpx_ragdoll_plugin.h)) and links double-precision ODE `0.16.6` (with `libccd` convex-capsule collision) plus pre-fitted humanoid rig and pose banks outside the core KPX engine.
- **`src/rd_mp_tracker.c`** tracks multiplayer player and NPC snapshots, muzzle flashes, temp-event impacts, explosion line-of-sight and limb dismemberment, and BodyQue corpse handoffs without requiring server-side mods.
- **`src/rd_runtime.c` and `src/rd_physics.c`** drive hybrid animation-to-ragdoll muscle handover, swept convex collision, moving brush interactions, and secondary weapon or explosion impacts.
- **`tools/ragdoll_game_overlay.py` + `src/rd_game_sdk.c` / `src/rd_game_corpse.c`** provide the optional single-player Kingpin 1.21 SDK hooks used by `gamex86_kpx.dll`.

## Build dependencies

Prebuilt Windows static libraries and portable C sources for all rig/pose data tables plus the upstream ODE `0.16.6` source archive are packaged together in **`ragdoll-build-deps.zip`** on the [Releases page](https://github.com/the-boiler-room/Ragdoll/releases).

Download `ragdoll-build-deps.zip` and extract it into the root of this repository so that `deps/` sits next to `ragdoll.mak` and `Makefile`:

```text
deps/
├── ode-0.16.6/
│   ├── source.tar.gz             (upstream ODE 0.16.6 source for Linux / MinGW / custom builds)
│   ├── include/ode/*.h           (double-precision ODE 0.16.6 headers)
│   └── win32-msvc/ode_doubles.lib
└── ragdoll-data/
    ├── win32-msvc/ragdoll_data.lib
    ├── stock/*.c, pose_atlas.h   (portable C sources for all 9 stock SP/NPC units)
    ├── mp_player_runtime_data.c
    ├── vip_runtime_data.c
    └── xmas_runtime_data.c
```

## Building on Windows (Visual Studio 2022)

Requires Visual Studio 2022 (or Build Tools) with the x86 C/C++ toolset.

```bat
build.cmd all
build-opt\ragdoll_plugin_test.exe
build-opt\ragdoll_mp_test.exe
```

- By default, `ragdoll.mak` links the prebuilt `deps\ode-0.16.6\win32-msvc\ode_doubles.lib` and `deps\ragdoll-data\win32-msvc\ragdoll_data.lib`.
- To rebuild `ragdoll_data.lib` from the portable C sources in `deps\ragdoll-data\stock\`, run `build.cmd BUILD_STOCK_DATA=1 all`.
- Set `KPX_TEST_MAIN_DIR=C:\path\to\kingpin\main` before running the test binaries to enable the live MDX physics and model-compatibility tests.

## Building on Linux (GCC or Clang)

Requires `gcc` (or `clang`), `g++`, `cmake`, and `make`.

```sh
make
```

On the first run, `make` automatically unpacks `deps/ode-0.16.6/source.tar.gz`, builds double-precision ODE `0.16.6` with `libccd` enabled into `deps/ode-0.16.6/linux/libode_doubles.a`, compiles all 12 data units from C source, and produces:

- `build-opt/linux/ragdoll.so`
- `build-opt/linux/ragdoll_plugin_test`
- `build-opt/linux/ragdoll_mp_test`

Run the test suite with:

```sh
KPX_TEST_MAIN_DIR=/path/to/kingpin/main make test
```

## Cross-compiling Windows `ragdoll.dll` from Linux (MinGW-w64)

KPX runs the 32-bit Windows game binaries (`kingpin_kpx.exe` + `ragdoll.dll`) on both Windows and Linux (via Proton/Wine). With `mingw-w64` (`i686-w64-mingw32-gcc` / `g++`) and `cmake` installed, you can cross-compile `ragdoll.dll` directly on Linux:

```sh
make TARGET=win32
```

This builds `deps/ode-0.16.6/mingw32/libode_doubles.a` and `build-opt/mingw32/ragdoll.dll` (with static libgcc/libstdc++).

## Building ODE 0.16.6 manually

If you prefer to supply your own ODE `0.16.6` build instead of using the archive in `deps/ode-0.16.6/`, configure upstream ODE `0.16.6` with double precision and `libccd` enabled (required for convex brush collision):

```sh
cmake -S ode-0.16.6 -B ode-build \
  -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_SHARED_LIBS=OFF \
  -DODE_DOUBLE_PRECISION=ON \
  -DODE_WITH_LIBCCD=ON \
  -DODE_WITH_DEMOS=OFF \
  -DODE_WITH_TESTS=OFF \
  -DODE_WITH_OPCODE=OFF \
  -DODE_WITH_GIMPACT=OFF \
  -DODE_WITH_OU=OFF \
  -DODE_NO_TRIMESH=ON \
  -DODE_NO_BUILTIN_THREADING_IMPL=ON \
  -DODE_NO_THREADING_INTF=ON
cmake --build ode-build --target ODE
```

Then pass `ODE_INC=...` and `ODE_LIB=...` to `build.cmd` or `make`.
