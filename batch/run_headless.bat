@echo off
setlocal EnableExtensions DisableDelayedExpansion

REM ============================================================================
REM batch/run_headless.bat -- Headless v2 CLI launcher for sm_car_batch (Windows)
REM ============================================================================

set "ORIG_DIR=%CD%"
set "BATCH_DIR=%~dp0"
if "%BATCH_DIR:~-1%"=="\" set "BATCH_DIR=%BATCH_DIR:~0,-1%"
for %%I in ("%BATCH_DIR%\..") do set "ROOT_DIR=%%~fI"

set "CONFIG_PATH="
set "WORKERS_OVR="
set "MODE_OVR="
set "OUTMODE_OVR="
set "OUTDIR_OVR="
set "REBUILD_OVR=0"
set "RESUME_OVR=0"
set "ZIP_OVR=0"
set "REMOTE_OVR=0"
set "STOP_NOW_DIR="
set "STOP_LAP_DIR="

if "%~1"=="" goto show_help

:parse_args
if "%~1"=="" goto done_args
if /I "%~1"=="-h" goto show_help
if /I "%~1"=="--help" goto show_help
if /I "%~1"=="--config" (
    if "%~2"=="" (echo [ERROR] --config requires a file path.& exit /b 2)
    set "CONFIG_PATH=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--workers" (
    if "%~2"=="" (echo [ERROR] --workers requires an integer.& exit /b 2)
    set "WORKERS_OVR=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--mode" (
    if "%~2"=="" (echo [ERROR] --mode requires 'compiled' or 'normal'.& exit /b 2)
    set "MODE_OVR=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--output-mode" (
    if "%~2"=="" (echo [ERROR] --output-mode requires 'full' or 'metrics'.& exit /b 2)
    set "OUTMODE_OVR=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--output-dir" (
    if "%~2"=="" (echo [ERROR] --output-dir requires a directory path.& exit /b 2)
    set "OUTDIR_OVR=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--rebuild" (
    set "REBUILD_OVR=1"
    shift
    goto parse_args
)
if /I "%~1"=="--resume" (
    set "RESUME_OVR=1"
    shift
    goto parse_args
)
if /I "%~1"=="--zip" (
    set "ZIP_OVR=1"
    shift
    goto parse_args
)
if /I "%~1"=="--remote" (
    set "REMOTE_OVR=1"
    shift
    goto parse_args
)
if /I "%~1"=="--stop-now" (
    if "%~2"=="" (echo [ERROR] --stop-now requires a batch output directory.& exit /b 2)
    set "STOP_NOW_DIR=%~2"
    shift & shift
    goto parse_args
)
if /I "%~1"=="--stop-lap" (
    if "%~2"=="" (echo [ERROR] --stop-lap requires a batch output directory.& exit /b 2)
    set "STOP_LAP_DIR=%~2"
    shift & shift
    goto parse_args
)
set "ARG=%~1"
goto check_unknown_arg

:check_unknown_arg
if "%ARG:~0,1%"=="-" (
    echo [ERROR] Unknown option: %ARG%
    exit /b 2
)
if defined CONFIG_PATH (
    echo [ERROR] Unexpected extra argument: %ARG%
    exit /b 2
)
set "CONFIG_PATH=%ARG%"
shift
goto parse_args

:done_args
if defined STOP_NOW_DIR goto do_stop_now
if defined STOP_LAP_DIR goto do_stop_lap
goto check_config

:do_stop_now
call :write_stop_flag "%STOP_NOW_DIR%" "stop_now.flag"
exit /b %ERRORLEVEL%

:do_stop_lap
call :write_stop_flag "%STOP_LAP_DIR%" "stop_lap.flag"
exit /b %ERRORLEVEL%

:check_config

if not defined CONFIG_PATH (
    echo [ERROR] Missing config file. Pass --config ^<file.json^> or see --help.
    exit /b 2
)

call :resolve_path "%CONFIG_PATH%" CONFIG_ABS "%ORIG_DIR%"
if not exist "%CONFIG_ABS%" (
    echo [ERROR] Config file not found: %CONFIG_ABS%
    exit /b 2
)

set "OVR_ARGS="
if not defined WORKERS_OVR goto check_mode
set "W_BAD="
for /f "delims=0123456789" %%X in ("%WORKERS_OVR%") do set "W_BAD=%%X"
if defined W_BAD goto bad_workers
if "%WORKERS_OVR:~0,1%"=="0" goto bad_workers
set "OVR_ARGS=%OVR_ARGS%, 'workers', %WORKERS_OVR%"

:check_mode
if not defined MODE_OVR goto check_outmode
if /I "%MODE_OVR%"=="compiled" (
    set "OVR_ARGS=%OVR_ARGS%, 'mode', 'compiled'"
    goto check_outmode
)
if /I "%MODE_OVR%"=="normal" (
    set "OVR_ARGS=%OVR_ARGS%, 'mode', 'normal'"
    goto check_outmode
)
echo [ERROR] --mode must be 'compiled' or 'normal'.
exit /b 2

:check_outmode
if not defined OUTMODE_OVR goto check_outdir
if /I "%OUTMODE_OVR%"=="full" (
    set "OVR_ARGS=%OVR_ARGS%, 'outputMode', 'full'"
    goto check_outdir
)
if /I "%OUTMODE_OVR%"=="metrics" (
    set "OVR_ARGS=%OVR_ARGS%, 'outputMode', 'metrics'"
    goto check_outdir
)
echo [ERROR] --output-mode must be 'full' or 'metrics'.
exit /b 2

:check_outdir
if not defined OUTDIR_OVR goto check_flags
call :resolve_path "%OUTDIR_OVR%" OUTDIR_ABS "%ROOT_DIR%"
set "OUTDIR_ESC=%OUTDIR_ABS:'=''%"
set "OVR_ARGS=%OVR_ARGS%, 'outputDir', '%OUTDIR_ESC%'"

:check_flags
if "%REBUILD_OVR%"=="1" set "OVR_ARGS=%OVR_ARGS%, 'rebuild', true"
if "%RESUME_OVR%"=="1" set "OVR_ARGS=%OVR_ARGS%, 'resume', true"
if "%ZIP_OVR%"=="1" set "OVR_ARGS=%OVR_ARGS%, 'zipOutput', true"

call :find_matlab
if not defined MATLAB_CMD (
    echo [ERROR] Could not locate matlab.exe. Add MATLAB\bin to PATH or set MATLAB_EXE.
    exit /b 1
)

set "BATCH_ESC=%BATCH_DIR:'=''%"
set "CFG_ESC=%CONFIG_ABS:'=''%"
set "ML_CMD=addpath('%BATCH_ESC%'); sm_car_batch('%CFG_ESC%'%OVR_ARGS%);"

set "SM_CAR_HEADLESS=1"
cd /d "%ROOT_DIR%"
if "%REMOTE_OVR%"=="1" call :start_remote_watcher
echo [batch] MATLAB : %MATLAB_CMD%
echo [batch] Config : %CONFIG_ABS%
"%MATLAB_CMD%" -batch "%ML_CMD%"
set "RC=%ERRORLEVEL%"
cd /d "%ORIG_DIR%"
exit /b %RC%

:start_remote_watcher
set "WATCH_PS=%BATCH_DIR%\remote\watch_remote.ps1"
if not exist "%WATCH_PS%" (
    echo [WARN] Remote watcher not found: %WATCH_PS%
    exit /b 0
)
echo [batch] Starting detached remote monitor sidecar...
if defined OUTDIR_ABS (
    if defined WORKERS_OVR (
        start "" /B powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%WATCH_PS%" -ConfigPath "%CONFIG_ABS%" -OutputDir "%OUTDIR_ABS%" -Workers %WORKERS_OVR% >nul 2>&1
    ) else (
        start "" /B powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%WATCH_PS%" -ConfigPath "%CONFIG_ABS%" -OutputDir "%OUTDIR_ABS%" >nul 2>&1
    )
) else (
    if defined WORKERS_OVR (
        start "" /B powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%WATCH_PS%" -ConfigPath "%CONFIG_ABS%" -Workers %WORKERS_OVR% >nul 2>&1
    ) else (
        start "" /B powershell -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%WATCH_PS%" -ConfigPath "%CONFIG_ABS%" >nul 2>&1
    )
)
exit /b 0

:write_stop_flag
call :resolve_path "%~1" FLAG_DIR "%ORIG_DIR%"
if not exist "%FLAG_DIR%" mkdir "%FLAG_DIR%"
>"%FLAG_DIR%\%~2" echo %DATE% %TIME%
if errorlevel 1 (
    echo [ERROR] Failed to write %FLAG_DIR%\%~2
    exit /b 1
)
echo [batch] Wrote %FLAG_DIR%\%~2
exit /b 0

:resolve_path
set "RAW_P=%~1"
set "DEF_BASE=%~3"
if exist "%RAW_P%" (
    for %%I in ("%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
if exist "%ROOT_DIR%\%RAW_P%" (
    for %%I in ("%ROOT_DIR%\%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
if "%RAW_P:~1,1%"==":" (
    for %%I in ("%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
if "%RAW_P:~0,1%"=="\" (
    for %%I in ("%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
if "%RAW_P:~0,1%"=="/" (
    for %%I in ("%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
for %%I in ("%DEF_BASE%\%RAW_P%") do set "%~2=%%~fI"
exit /b 0

:find_matlab
set "MATLAB_CMD="
if defined MATLAB_EXE if exist "%MATLAB_EXE%" (
    set "MATLAB_CMD=%MATLAB_EXE%"
    exit /b 0
)
if defined MATLAB_BIN if exist "%MATLAB_BIN%" (
    set "MATLAB_CMD=%MATLAB_BIN%"
    exit /b 0
)
for /f "delims=" %%M in ('where matlab.exe 2^>nul') do (
    if not defined MATLAB_CMD set "MATLAB_CMD=%%M"
)
if defined MATLAB_CMD exit /b 0
for /f "delims=" %%D in ('dir /b /ad /o-n "C:\Program Files\MATLAB\R*" 2^>nul') do (
    if not defined MATLAB_CMD if exist "C:\Program Files\MATLAB\%%D\bin\matlab.exe" (
        set "MATLAB_CMD=C:\Program Files\MATLAB\%%D\bin\matlab.exe"
    )
)
exit /b 0

:bad_workers
echo [ERROR] --workers must be a positive integer ^>= 1 ^(no leading zeros^).
exit /b 2

:show_help
echo sm_car Batch Simulation Toolkit v2 -- Headless CLI (Windows)
echo.
echo Usage:
echo   batch\run_headless.bat --config ^<config.json^> [options]
echo   batch\run_headless.bat ^<config.json^> [options]
echo   batch\run_headless.bat --stop-now ^<outputDir^>
echo   batch\run_headless.bat --stop-lap ^<outputDir^>
echo.
echo Options:
echo   --config ^<file^>           Path to v2 JSON batch config
echo   --workers ^<N^>             Override worker count (default: RAM/core-bounded)
echo   --mode ^<compiled^|normal^>  Execution mode (default: compiled)
echo   --output-mode ^<full^|metrics^>  Output mode (default: from JSON)
echo   --output-dir ^<dir^>        Override batch output directory
echo   --rebuild                 Force rebuild of compiled Rapid Accelerator target
echo   --resume                  Resume interrupted batch in outputDir
echo   --zip                     Create ZIP archive of outputs
echo   --remote                  Launch detached Cloudflare remote monitor sidecar
echo   --stop-now ^<dir^>          Drop stop_now.flag to halt active batch cleanly
echo   --stop-lap ^<dir^>          Drop stop_lap.flag to finish current lap and stop
echo   -h, --help                Show this help message
exit /b 0
