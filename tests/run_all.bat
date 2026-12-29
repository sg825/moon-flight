@echo off
setlocal
pushd "%~dp0"
where cl.exe >nul 2>nul
if errorlevel 1 (
    for /f "usebackq tokens=*" %%v in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        call "%%v\Common7\Tools\VsDevCmd.bat" -arch=amd64 -host_arch=amd64 >nul
    )
)
where cl.exe >nul 2>nul || goto fail
python -B run_all.py || goto fail
popd
exit /b 0
:fail
popd
exit /b 1
