@echo off
setlocal
cd /d "%~dp0"

if defined VSCMD_VER goto :have_env
set "VS_BAT="
for %%P in (
    "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvarsall.bat"
    "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\VC\Auxiliary\Build\vcvarsall.bat"
    "C:\Program Files (x86)\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvarsall.bat"
    "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvarsall.bat"
) do if exist %%~P if not defined VS_BAT set "VS_BAT=%%~P"
if not defined VS_BAT (
    echo build.cmd: Visual Studio Build Tools x86 environment not found. 1>&2
    exit /b 1
)
call "%VS_BAT%" x86 >nul
if errorlevel 1 exit /b 1

:have_env
nmake /nologo /f ragdoll.mak %*
exit /b %ERRORLEVEL%
