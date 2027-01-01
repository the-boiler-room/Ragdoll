# Cross-platform GNU Makefile for Ragdoll (Linux GCC/Clang + MinGW-w64 win32 cross-compile)
#
# Usage:
#   make                   # Native Linux build (ragdoll.so + test binaries)
#   make test              # Build and run plugin & MP physics test suites
#   make TARGET=win32      # Cross-compile Windows x86 ragdoll.dll via i686-w64-mingw32-gcc
#   make ode               # Build ODE 0.16.6 (double precision + libccd) from deps/ode-0.16.6/source.tar.gz
#   make clean             # Remove build outputs (keeps built ODE static library)
#   make distclean         # Remove build outputs and built ODE directories

TARGET ?= linux
JOBS ?= $(shell nproc 2>/dev/null || echo 4)

ODE_ROOT ?= deps/ode-0.16.6
DATA_ROOT ?= deps/ragdoll-data
STOCK_DIR ?= $(DATA_ROOT)/stock
MP_DATA_C ?= $(DATA_ROOT)/mp_player_runtime_data.c
VIP_DATA_C ?= $(DATA_ROOT)/vip_runtime_data.c
XMAS_DATA_C ?= $(DATA_ROOT)/xmas_runtime_data.c

RD_DEFS := -DODE_LIB -DdIDEDOUBLE -DKP_OPTIONAL_RAGDOLL \
	-DKP_RAGDOLL_RUNTIME=1 -DKP_RAGDOLL_HUMANOIDS=1 -DKP_RAGDOLL_AUTHORED_MOTION=1 \
	-DKP_RAGDOLL_CANONICAL_CLIPS=1 -DKP_RAGDOLL_STOCK_VARIANTS=1 -DKP_RAGDOLL_STOCK_FULL_DEATHS=1 \
	-DKP_RAGDOLL_VARIANTS=1 -DKP_RAGDOLL_SEATED_BUM=1 -DKP_RAGDOLL_WHORE=1 -DKP_RAGDOLL_WHORE_HEADS=1

ifeq ($(TARGET),win32)
  CC ?= i686-w64-mingw32-gcc
  CXX ?= i686-w64-mingw32-g++
  AR ?= i686-w64-mingw32-ar
  OUT := build-opt/mingw32
  ODE_BUILD := $(ODE_ROOT)/mingw32
  ODE_LIB ?= $(ODE_BUILD)/libode_doubles.a
  ODE_CMAKE_EXTRA := -DCMAKE_SYSTEM_NAME=Windows -DCMAKE_C_COMPILER=$(CC) -DCMAKE_CXX_COMPILER=$(CXX)
  PIC_FLAGS :=
  PLAT_CFLAGS := -DWIN32 -D_WINDOWS -msse2 -mfpmath=sse
  SHLIB := $(OUT)/ragdoll.dll
  SHLIB_LDFLAGS := -shared -static-libgcc -static-libstdc++ -Wl,--out-implib,$(OUT)/libragdoll.dll.a
  EXE_EXT := .exe
  PLAT_LIBS := -lwinmm -lkernel32 -luser32 -lgdi32 -ladvapi32 -lstdc++ -lm
  PLUGIN_TEST_LDFLAGS := -static-libgcc -lm
else
  CC ?= gcc
  CXX ?= g++
  AR ?= ar
  OUT := build-opt/linux
  ODE_BUILD := $(ODE_ROOT)/linux
  ODE_LIB ?= $(ODE_BUILD)/libode_doubles.a
  ODE_CMAKE_EXTRA := -DCMAKE_C_COMPILER=$(CC) -DCMAKE_CXX_COMPILER=$(CXX) -DCMAKE_POSITION_INDEPENDENT_CODE=ON
  PIC_FLAGS := -fPIC
  PLAT_CFLAGS := -D_POSIX_C_SOURCE=200809L
  SHLIB := $(OUT)/ragdoll.so
  SHLIB_LDFLAGS := -shared -Wl,-Bsymbolic
  EXE_EXT :=
  PLAT_LIBS := -lstdc++ -ldl -lm
  PLUGIN_TEST_LDFLAGS := -rdynamic -ldl -lm
endif

ODE_INC ?= $(ODE_ROOT)/include
CFLAGS_BASE := -std=gnu99 -O2 -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-misleading-indentation -DNDEBUG \
	$(PLAT_CFLAGS) -Iinclude -Isrc -I$(ODE_INC) $(RD_DEFS)

OBJ := $(OUT)/obj
STOCK_OBJ := $(OUT)/stock-obj
STOCK_LIB := $(OUT)/libragdoll_data.a
MP_TEST := $(OUT)/ragdoll_mp_test$(EXE_EXT)
PLUGIN_TEST := $(OUT)/ragdoll_plugin_test$(EXE_EXT)

CORE_SRCS := \
	src/rd_bridge.c src/rd_brush.c src/rd_corpse.c src/rd_events.c src/rd_handover.c \
	src/rd_joint.c src/rd_ode_errors.c src/rd_physics.c src/rd_runtime.c src/rd_scene.c \
	src/rd_skin.c src/rd_mp_tracker.c

DLL_ONLY_SRCS := \
	src/rd_engine_world_joy.c src/rd_engine_bridge_joy.c src/rd_plugin_dll.c

STOCK_NAMES := \
	thug_runtime_data authored_motion_data runt_runtime_data female_runtime_data \
	stock_variant_data thug_sit_runtime_data bum_sit_runtime_data \
	whore_runtime_data whore_head_data

CORE_OBJS := $(patsubst src/%.c,$(OBJ)/%.o,$(CORE_SRCS))
DLL_ONLY_OBJS := $(patsubst src/%.c,$(OBJ)/%.o,$(DLL_ONLY_SRCS))
EXTRA_DATA_OBJS := $(OBJ)/mp_player_runtime_data.o $(OBJ)/vip_runtime_data.o $(OBJ)/xmas_runtime_data.o
STOCK_OBJS := $(patsubst %,$(STOCK_OBJ)/%.o,$(STOCK_NAMES))

.PHONY: all ode stocklib dll mptest plugintest test clean distclean check-deps

all: dll mptest plugintest

check-deps:
	@test -f "$(STOCK_DIR)/thug_runtime_data.c" || { \
		echo "ERROR: Missing $(STOCK_DIR)/thug_runtime_data.c." >&2; \
		echo "Download ragdoll-build-deps.zip from GitHub Releases and extract deps/ into the repo root." >&2; \
		exit 1; \
	}

ode: $(ODE_LIB)

$(ODE_LIB):
	@test -f "$(ODE_ROOT)/source.tar.gz" || { \
		echo "ERROR: Missing $(ODE_ROOT)/source.tar.gz (or pass ODE_LIB=/path/to/libode_doubles.a)." >&2; \
		echo "Download ragdoll-build-deps.zip from GitHub Releases and extract deps/ into the repo root." >&2; \
		exit 1; \
	}
	@mkdir -p "$(ODE_ROOT)/source" "$(ODE_BUILD)"
	@if [ ! -f "$(ODE_ROOT)/source/CMakeLists.txt" ]; then \
		tar -xzf "$(ODE_ROOT)/source.tar.gz" -C "$(ODE_ROOT)/source" --strip-components=1; \
	fi
	cmake -S "$(ODE_ROOT)/source" -B "$(ODE_BUILD)" \
		-DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
		-DCMAKE_BUILD_TYPE=Release \
		-DBUILD_SHARED_LIBS=OFF \
		-DODE_DOUBLE_PRECISION=ON \
		-DODE_WITH_DEMOS=OFF \
		-DODE_WITH_TESTS=OFF \
		-DODE_WITH_OPCODE=OFF \
		-DODE_WITH_GIMPACT=OFF \
		-DODE_WITH_LIBCCD=ON \
		-DODE_WITH_OU=OFF \
		-DODE_NO_TRIMESH=ON \
		-DODE_NO_BUILTIN_THREADING_IMPL=ON \
		-DODE_NO_THREADING_INTF=ON \
		$(ODE_CMAKE_EXTRA)
	cmake --build "$(ODE_BUILD)" --target ODE --parallel $(JOBS)
	@if [ ! -f "$@" ]; then \
		BUILT=$$(find "$(ODE_BUILD)" -maxdepth 2 -name "libode*.a" | head -n 1); \
		test -n "$$BUILT" && cp "$$BUILT" "$@"; \
	fi

$(OBJ) $(STOCK_OBJ):
	@mkdir -p $@

DATA_CFLAGS := $(CFLAGS_BASE) -Wno-missing-field-initializers -Wno-misleading-indentation

$(STOCK_OBJ)/%.o: $(STOCK_DIR)/%.c $(STOCK_DIR)/pose_atlas.h $(STOCK_DIR)/runt_base_data.c $(STOCK_DIR)/female_base_data.c | $(STOCK_OBJ)
	$(CC) $(DATA_CFLAGS) $(PIC_FLAGS) -I$(STOCK_DIR) -c $< -o $@

stocklib: check-deps $(STOCK_LIB)

$(STOCK_LIB): $(STOCK_OBJS)
	$(AR) rcs $@ $^

$(OBJ)/%.o: src/%.c | $(OBJ)
	$(CC) $(CFLAGS_BASE) $(PIC_FLAGS) -c $< -o $@

$(OBJ)/mp_player_runtime_data.o: $(MP_DATA_C) | $(OBJ)
	$(CC) $(DATA_CFLAGS) $(PIC_FLAGS) -c $< -o $@

$(OBJ)/vip_runtime_data.o: $(VIP_DATA_C) | $(OBJ)
	$(CC) $(DATA_CFLAGS) $(PIC_FLAGS) -c $< -o $@

$(OBJ)/xmas_runtime_data.o: $(XMAS_DATA_C) | $(OBJ)
	$(CC) $(DATA_CFLAGS) $(PIC_FLAGS) -c $< -o $@

$(OBJ)/ragdoll_mp_test.o: tools/validate/ragdoll_mp_test.c | $(OBJ)
	$(CC) $(CFLAGS_BASE) -c $< -o $@

dll: check-deps $(SHLIB)

$(SHLIB): $(CORE_OBJS) $(DLL_ONLY_OBJS) $(EXTRA_DATA_OBJS) $(STOCK_LIB) $(ODE_LIB)
	$(CC) $(SHLIB_LDFLAGS) -o $@ $(CORE_OBJS) $(DLL_ONLY_OBJS) $(EXTRA_DATA_OBJS) $(STOCK_LIB) $(ODE_LIB) $(PLAT_LIBS)

mptest: check-deps $(MP_TEST)

$(MP_TEST): $(CORE_OBJS) $(OBJ)/ragdoll_mp_test.o $(EXTRA_DATA_OBJS) $(STOCK_LIB) $(ODE_LIB)
	$(CC) -o $@ $(CORE_OBJS) $(OBJ)/ragdoll_mp_test.o $(EXTRA_DATA_OBJS) $(STOCK_LIB) $(ODE_LIB) $(PLAT_LIBS)

plugintest: $(PLUGIN_TEST)

$(PLUGIN_TEST): tools/validate/ragdoll_plugin_test.c include/kpx_ragdoll_plugin.h | $(OUT)
	$(CC) $(CFLAGS_BASE) -o $@ tools/validate/ragdoll_plugin_test.c $(PLUGIN_TEST_LDFLAGS)

$(OUT):
	@mkdir -p $@

test: all
	$(PLUGIN_TEST) $(SHLIB)
	$(MP_TEST)

clean:
	rm -rf $(OUT)

distclean:
	rm -rf build-opt $(ODE_ROOT)/linux $(ODE_ROOT)/mingw32 $(ODE_ROOT)/source
