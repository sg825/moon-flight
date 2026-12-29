@echo off
setlocal
pushd "%~dp0"
where cl.exe >nul 2>&1
if errorlevel 1 (
  call "%ProgramFiles(x86)%\Microsoft Visual Studio\2022\BuildTools\Common7\Tools\VsDevCmd.bat" -arch=x64 -host_arch=x64 >nul
  if errorlevel 1 goto failure
)
set "out=%TEMP%\moon_nav_test_%RANDOM%"
if defined NAV_TEST_DIR set "out=%NAV_TEST_DIR%\nav_test"
cl /nologo /std:c11 /utf-8 /W4 /fp:precise /I stubs /I ..\..\fc /I ..\..\driver\spi_dev /I ..\..\driver\gps /I ..\..\driver\baro /I ..\..\navigation /Fo"%out%.obj" /Fe"%out%.exe" nav_test.c
if errorlevel 1 goto failure
"%out%.exe"
set "result=%errorlevel%"
popd
exit /b %result%
:failure
popd
exit /b 1
