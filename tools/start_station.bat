@echo off
setlocal
pushd "%~dp0"
python -B drone_ground_station.py %*
if errorlevel 1 pause
popd
