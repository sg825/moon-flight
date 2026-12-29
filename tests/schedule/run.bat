@echo off
setlocal
where cl.exe >nul 2>&1
if errorlevel 1 (
    for /f "usebackq tokens=*" %%v in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        call "%%v\Common7\Tools\VsDevCmd.bat" -arch=amd64 -host_arch=amd64 >nul
    )
)
python "%~dp0test_schedule.py"
exit /b %errorlevel%
