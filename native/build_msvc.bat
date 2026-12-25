@echo off
rem Build TinyLuaPhysics2DNative.dll with MSVC (x64).
setlocal
call "D:\Program Files\Microsoft Visual Studio\18\Insiders\VC\Auxiliary\Build\vcvars64.bat" >nul
if errorlevel 1 (echo vcvars64.bat not found & exit /b 1)
cd /d "%~dp0.."
if not exist dist mkdir dist
cl /nologo /std:c++17 /O2 /LD /EHsc /MT /Fe:dist\TinyLuaPhysics2DNative.dll native\tlp_native.cpp /link /OUT:dist\TinyLuaPhysics2DNative.dll
if errorlevel 1 exit /b 1
del /q native\tlp_native.obj dist\TinyLuaPhysics2DNative.lib dist\TinyLuaPhysics2DNative.exp 2>nul
echo Built dist\TinyLuaPhysics2DNative.dll
endlocal