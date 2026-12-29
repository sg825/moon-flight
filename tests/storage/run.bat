@echo off
setlocal
where cl >nul 2>nul
if errorlevel 1 (
    for /f "usebackq tokens=*" %%v in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath`) do (
        call "%%v\Common7\Tools\VsDevCmd.bat" -arch=amd64 -host_arch=amd64
    )
)
python "%~dp0test_storage.py"
exit /b %ERRORLEVEL%
