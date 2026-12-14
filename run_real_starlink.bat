@echo off
setlocal EnableExtensions EnableDelayedExpansion
title MAVLink Router - Real Starlink UDPPCI

cd /d "%~dp0"

rem ============================================================
rem REAL STARLINK (no SITL, no virtual_starlink.py)
rem
rem   Starlink device 192.168.52.2:10002
rem            |
rem   MAVLink_Router.py UDPPCI, local bind 0.0.0.0:14600
rem            |                 |                 |
rem      UDP 14549         UDP 14550         UDP 14551
rem      ALL UAVs           UAV 1             UAV 2
rem
rem   Mission Planner (UDPCl) on this PC or on another laptop in the
rem   LAN; up to 4 Mission Planners can share each port at once.
rem ============================================================

set "ROUTER_FILE=%~dp0MAVLink_Router.py"
set "STARLINK_IP=192.168.52.2"
set "STARLINK_PORT=10002"
set "ROUTER_LOCAL_PORT=14600"
set "MAVLINK_ROUTER_EVENT_LOG=%~dp0router-gui.log"

echo.
echo [1/4] Checking that this PC does not own %STARLINK_IP%...
powershell.exe -NoProfile -Command ^
 "$a=Get-NetIPAddress -IPAddress '%STARLINK_IP%' -ErrorAction SilentlyContinue; if(-not $a){exit 0}; Write-Host ('[FAIL] %STARLINK_IP% is assigned to this PC on ''{0}''.' -f $a.InterfaceAlias); Write-Host '       Traffic would loop back locally and never reach the real device.'; Write-Host '       Run:  powershell -ExecutionPolicy Bypass -File .\virtual_starlink_ip.ps1 -Off'; exit 1"
if errorlevel 1 goto :FAIL
echo [PASS] %STARLINK_IP% is not a local address.
echo.

echo [2/4] Checking the route to %STARLINK_IP%...
powershell.exe -NoProfile -Command ^
 "$r=Find-NetRoute -RemoteIPAddress '%STARLINK_IP%' -ErrorAction SilentlyContinue | Where-Object {$_.InterfaceAlias} | Select-Object -First 1; if(-not $r){Write-Host '[FAIL] No route to %STARLINK_IP%.'; exit 1}; Write-Host ('[INFO] Interface {0}, local address {1}' -f $r.InterfaceAlias,$r.IPAddress); if(-not (Test-Connection '%STARLINK_IP%' -Count 2 -Quiet)){Write-Host '[WARN] %STARLINK_IP% does not answer ping (may be blocked by the device). Continuing.'} else {Write-Host '[PASS] %STARLINK_IP% answers ping.'}; exit 0"
if errorlevel 1 goto :FAIL
echo.

echo [3/4] Checking UDP %ROUTER_LOCAL_PORT%...
powershell.exe -NoProfile -Command "if(Get-NetUDPEndpoint -LocalPort %ROUTER_LOCAL_PORT% -ErrorAction SilentlyContinue){Write-Host '[FAIL] UDP %ROUTER_LOCAL_PORT% already in use (old router or virtual_starlink still running?)'; exit 1}; exit 0"
if errorlevel 1 goto :FAIL
echo [PASS] UDP %ROUTER_LOCAL_PORT% is free.
echo.

set "PYTHON_CMD="
where py.exe >nul 2>&1 && set "PYTHON_CMD=py -3"
if not defined PYTHON_CMD where python.exe >nul 2>&1 && set "PYTHON_CMD=python"
if not defined PYTHON_CMD (
    echo [FAIL] No Python 3 runtime found.
    goto :FAIL
)

echo [4/4] Starting MAVLink Router: UDPPCI %STARLINK_IP%:%STARLINK_PORT%, local %ROUTER_LOCAL_PORT%
echo        Mission Planner UDPCl: 14549 = all UAVs, 14550 = UAV 1, 14551 = UAV 2
echo        This PC: 127.0.0.1.  Other laptop: this PC's LAN IP (shown under
echo        "Router forward hints") - several Mission Planners may share a port.
set "MAVLINK_ROUTER_HOST=%STARLINK_IP%"
set "MAVLINK_ROUTER_PORT=%STARLINK_PORT%"
set "MAVLINK_ROUTER_UDPPCI_BIND_PORT=%ROUTER_LOCAL_PORT%"
set "MAVLINK_ROUTER_LAN_GCS=1"
set "MAVLINK_ROUTER_AUTOSTART=1"
%PYTHON_CMD% -u "%ROUTER_FILE%"
endlocal
exit /b 0

:FAIL
echo.
echo STARTUP FAILED - correct the issue above and run again.
pause
endlocal
exit /b 1
