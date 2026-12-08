@echo off
setlocal

set "dashboardPython=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
set "dashboardPythonArgs="
if exist "%dashboardPython%" goto run

where py.exe >nul 2>&1
if not errorlevel 1 (
    set "dashboardPython=py.exe"
    set "dashboardPythonArgs=-3"
    goto run
)

where python.exe >nul 2>&1
if errorlevel 1 (
    >&2 echo Python 3 is required to run the dashboard.
    exit /b 1
)
set "dashboardPython=python.exe"

:run
if "%~1"=="" (
    "%dashboardPython%" %dashboardPythonArgs% "%~dp0Dashboard\server.py" --port COM8 --http-port 8081 --open-browser
) else (
    "%dashboardPython%" %dashboardPythonArgs% "%~dp0Dashboard\server.py" %*
)
exit /b %errorlevel%
