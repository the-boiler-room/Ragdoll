CFLAGS = /nologo /TC /O2 /Oi /GL /GS /MT /W3 /arch:SSE2 /fp:precise /Z7 /Brepro \
	/D NDEBUG /D WIN32 /D _WINDOWS /D _CRT_SECURE_NO_WARNINGS /D _CRT_NONSTDC_NO_DEPRECATE \
	/D KP_OPTIONAL_RAGDOLL /wd4244 /wd4305 /wd4018 /wd4996 /Iinclude /Isrc

!IFNDEF ODE_ROOT
ODE_ROOT = C:\Repos\kingpin-ragdoll\build\ragdoll-deps\ode-0.16.6
!ENDIF

!IFNDEF RAGDOLL_DATA_ROOT
RAGDOLL_DATA_ROOT = C:\Repos\kingpin-ragdoll\build\ragdoll-data-lib
!ENDIF

!IFNDEF MP_DATA_C
!IF EXIST(build-opt\ragdoll-data\mp_player_runtime_data.c)
MP_DATA_C = build-opt\ragdoll-data\mp_player_runtime_data.c
!ELSE
MP_DATA_C = C:\Repos\kingpin_decomp-stevecarratt\build-opt\ragdoll-data\mp_player_runtime_data.c
!ENDIF
!ENDIF

!IFNDEF VIP_DATA_C
VIP_DATA_C = build-opt\ragdoll-data\vip_runtime_data.c
!ENDIF

!IFNDEF XMAS_DATA_C
XMAS_DATA_C = build-opt\ragdoll-data\xmas_runtime_data.c
!ENDIF

RD_INC = /I "$(ODE_ROOT)\x86-01\include" /I "$(ODE_ROOT)\source\include"
RD_LIBS = "$(RAGDOLL_DATA_ROOT)\ragdoll_data.lib" "$(ODE_ROOT)\x86-01\ode_doubles.lib"
RD_DEFS = /D ODE_LIB /D dIDEDOUBLE /D KP_RAGDOLL_RUNTIME=1 /D KP_RAGDOLL_HUMANOIDS=1 /D KP_RAGDOLL_AUTHORED_MOTION=1 /D KP_RAGDOLL_CANONICAL_CLIPS=1 /D KP_RAGDOLL_STOCK_VARIANTS=1 /D KP_RAGDOLL_STOCK_FULL_DEATHS=1 /D KP_RAGDOLL_VARIANTS=1 /D KP_RAGDOLL_SEATED_BUM=1 /D KP_RAGDOLL_WHORE=1 /D KP_RAGDOLL_WHORE_HEADS=1

OUT = build-opt
OBJ = $(OUT)\obj

DLL_SRCS = \
	src\rd_bridge.c src\rd_brush.c src\rd_corpse.c src\rd_events.c src\rd_handover.c \
	src\rd_joint.c src\rd_ode_errors.c src\rd_physics.c src\rd_runtime.c src\rd_scene.c \
	src\rd_skin.c src\rd_engine_world_joy.c src\rd_mp_tracker.c src\rd_engine_bridge_joy.c \
	src\rd_plugin_dll.c

RMP_SRCS = \
	src\rd_bridge.c src\rd_brush.c src\rd_corpse.c src\rd_events.c src\rd_handover.c \
	src\rd_joint.c src\rd_ode_errors.c src\rd_physics.c src\rd_runtime.c src\rd_scene.c \
	src\rd_skin.c src\rd_mp_tracker.c tools\validate\ragdoll_mp_test.c

LIBS = kernel32.lib user32.lib gdi32.lib advapi32.lib winmm.lib $(RD_LIBS)

all: dll mptest plugintest

dirs:
	@if not exist $(OUT) mkdir $(OUT)
	@if not exist $(OBJ) mkdir $(OBJ)
	@if not exist $(OUT)\mptest mkdir $(OUT)\mptest
	@if not exist $(OUT)\plugintest mkdir $(OUT)\plugintest

dll: dirs $(OUT)\ragdoll.dll

$(OBJ)\mp_player_runtime_data.obj: "$(MP_DATA_C)"
	cl $(CFLAGS) /GL- /Isrc $(RD_DEFS) /Fo$@ /c "$(MP_DATA_C)"

$(OBJ)\vip_runtime_data.obj: "$(VIP_DATA_C)"
	cl $(CFLAGS) /GL- /Isrc $(RD_DEFS) /Fo$@ /c "$(VIP_DATA_C)"

$(OBJ)\xmas_runtime_data.obj: "$(XMAS_DATA_C)"
	cl $(CFLAGS) /GL- /Isrc $(RD_DEFS) /Fo$@ /c "$(XMAS_DATA_C)"

$(OUT)\ragdoll.dll: $(DLL_SRCS) $(OBJ)\mp_player_runtime_data.obj $(OBJ)\vip_runtime_data.obj $(OBJ)\xmas_runtime_data.obj
	cl $(CFLAGS) $(RD_INC) $(RD_DEFS) /Fo$(OBJ)\ /c $(DLL_SRCS)
	link /nologo /dll /LTCG /OPT:REF /OPT:ICF /DEBUG /INCREMENTAL:NO /RELEASE /DYNAMICBASE /NXCOMPAT /Brepro /machine:X86 /safeseh:no \
		/pdb:$(OUT)\ragdoll.pdb /out:$@ $(OBJ)\*.obj $(LIBS)

mptest: dirs $(OUT)\ragdoll_mp_test.exe

$(OUT)\ragdoll_mp_test.exe: $(RMP_SRCS) "$(MP_DATA_C)" "$(VIP_DATA_C)" "$(XMAS_DATA_C)"
	cl $(CFLAGS) /GL- $(RD_INC) $(RD_DEFS) /Fo$(OUT)\mptest\ /Fe$@ $(RMP_SRCS) "$(MP_DATA_C)" "$(VIP_DATA_C)" "$(XMAS_DATA_C)" /link $(LIBS)

plugintest: dirs $(OUT)\ragdoll_plugin_test.exe

$(OUT)\ragdoll_plugin_test.exe: tools\validate\ragdoll_plugin_test.c include\kpx_ragdoll_plugin.h
	cl $(CFLAGS) /GL- /Fo$(OUT)\plugintest\ /Fe$@ tools\validate\ragdoll_plugin_test.c

clean:
	@if exist $(OUT)\obj rmdir /s /q $(OUT)\obj
	@if exist $(OUT)\mptest rmdir /s /q $(OUT)\mptest
	@if exist $(OUT)\plugintest rmdir /s /q $(OUT)\plugintest
	@if exist $(OUT)\ragdoll.dll del /q $(OUT)\ragdoll.dll
	@if exist $(OUT)\ragdoll.pdb del /q $(OUT)\ragdoll.pdb
	@if exist $(OUT)\ragdoll.lib del /q $(OUT)\ragdoll.lib
	@if exist $(OUT)\ragdoll.exp del /q $(OUT)\ragdoll.exp
	@if exist $(OUT)\ragdoll_mp_test.exe del /q $(OUT)\ragdoll_mp_test.exe
	@if exist $(OUT)\ragdoll_plugin_test.exe del /q $(OUT)\ragdoll_plugin_test.exe
