@echo off
setlocal EnableExtensions DisableDelayedExpansion
set "RESULT=1"
set "STEP=locate CubeMX directory"
pushd "%~dp0..\CubeMX"
if errorlevel 1 goto finish

set "STEP=find CMake"
where cmake >nul 2>&1
if errorlevel 1 (
    echo ERROR: CMake not found. Add STM32CubeCLT CMake, Ninja and GNU tools to PATH.
    goto failed
)

set "STEP=configure CMake Debug"
echo [1/3] Updating compile commands with CMake...
call cmake --preset Debug
if errorlevel 1 goto failed

set "STEP=find Python 3"
set "PYTHON_ARGS="
if defined PYTHON_EXE goto explicit_python
py -3 -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if not errorlevel 1 (
    set "SYNC_PYTHON=py"
    set "PYTHON_ARGS=-3"
    goto sync
)
python -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if not errorlevel 1 (
    set "SYNC_PYTHON=python"
    goto sync
)
goto python_unavailable

:explicit_python
set "SYNC_PYTHON=%PYTHON_EXE%"

:validate_python
"%SYNC_PYTHON%" -c "import sys; sys.exit(sys.version_info.major != 3)" >nul 2>&1
if not errorlevel 1 goto sync
:python_unavailable
echo ERROR: Python 3 unavailable. Set PYTHON_EXE to a Python executable path without quotes or arguments.
goto failed

:sync
set "STEP=synchronize Keil project"
echo [2/3] Synchronizing Keil files, defines and include paths...
"%SYNC_PYTHON%" %PYTHON_ARGS% "%~dp0keil_sync.py"
if errorlevel 1 goto failed

set "STEP=check Keil synchronization"
echo [3/3] Checking Keil project...
"%SYNC_PYTHON%" %PYTHON_ARGS% "%~dp0keil_sync.py" --check
if errorlevel 1 goto failed
set "RESULT=0"
echo SUCCESS: Open the Keil project and build firmware in Keil.

:failed
popd

:finish
if not "%RESULT%"=="0" echo ERROR: Failed at step: %STEP%.
echo.
pause
exit /b %RESULT%
