@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0" || exit /b 1

if defined VIRTUAL_ENV if exist "%VIRTUAL_ENV%\Scripts\python.exe" (
    "%VIRTUAL_ENV%\Scripts\python.exe" "MAVLink_Router.py"
    goto :done
)

where.exe py.exe >nul 2>&1
if errorlevel 1 (
    python.exe "MAVLink_Router.py"
) else (
    py.exe -3 "MAVLink_Router.py"
)

:done
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
