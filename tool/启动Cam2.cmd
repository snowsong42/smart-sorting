@echo off
setlocal
set "CAM2=%~dp0..\..\..\MaixCam\Double_Check4"
if not exist "%CAM2%\start.cmd" goto missing
if not exist "%CAM2%\dashboard.py" goto missing
pushd "%CAM2%" || goto missing
call .\start.cmd
set "RC=%ERRORLEVEL%"
popd
exit /b %RC%

:missing
echo [Cam2] Cannot find start.cmd and dashboard.py in "%CAM2%".
pause
exit /b 1
