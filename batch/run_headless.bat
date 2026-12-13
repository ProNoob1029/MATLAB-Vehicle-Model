@echo off
setlocal EnableExtensions EnableDelayedExpansion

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
if "!ARG:~0,1!"=="-" (
    echo [ERROR] Unknown option: %~1
    exit /b 2
)
if defined CONFIG_PATH (
    echo [ERROR] Unexpected extra argument: %~1
    exit /b 2
)
set "CONFIG_PATH=%~1"
shift
goto parse_args

:done_args
if defined STOP_NOW_DIR (
    call :write_stop_flag "%STOP_NOW_DIR%" "stop_now.flag"
    exit /b !ERRORLEVEL!
)
if defined STOP_LAP_DIR (
    call :write_stop_flag "%STOP_LAP_DIR%" "stop_lap.flag"
    exit /b !ERRORLEVEL!
)

if not defined CONFIG_PATH (
    echo [ERROR] Missing config file. Pass --config ^<file.json^> or see --help.
    exit /b 2
)

call :resolve_path "%CONFIG_PATH%" CONFIG_ABS
if not exist "%CONFIG_ABS%" (
    echo [ERROR] Config file not found: %CONFIG_ABS%
    exit /b 2
)

set "OVR_ARGS="
if defined WORKERS_OVR (
    set "W_BAD="
    for /f "delims=0123456789" %%X in ("!WORKERS_OVR!") do set "W_BAD=%%X"
    if defined W_BAD goto bad_workers
    if !WORKERS_OVR! LSS 1 goto bad_workers
    set "OVR_ARGS=!OVR_ARGS!, 'workers', !WORKERS_OVR!"
)
if defined MODE_OVR (
    set "MODE_ESC=!MODE_OVR:'=''!"
    set "OVR_ARGS=!OVR_ARGS!, 'mode', '!MODE_ESC!'"
)
if defined OUTMODE_OVR (
    set "OUTMODE_ESC=!OUTMODE_OVR:'=''!"
    set "OVR_ARGS=!OVR_ARGS!, 'outputMode', '!OUTMODE_ESC!'"
)
if defined OUTDIR_OVR (
    call :resolve_path "%OUTDIR_OVR%" OUTDIR_ABS
    set "OUTDIR_ESC=!OUTDIR_ABS:'=''!"
    set "OVR_ARGS=!OVR_ARGS!, 'outputDir', '!OUTDIR_ESC!'"
)
if "%REBUILD_OVR%"=="1" set "OVR_ARGS=!OVR_ARGS!, 'rebuild', true"
if "%RESUME_OVR%"=="1" set "OVR_ARGS=!OVR_ARGS!, 'resume', true"
if "%ZIP_OVR%"=="1" set "OVR_ARGS=!OVR_ARGS!, 'zipOutput', true"

call :find_matlab
if not defined MATLAB_BIN (
    echo [ERROR] Could not locate matlab.exe. Add MATLAB\bin to PATH or set MATLAB_EXE.
    exit /b 1
)

set "BATCH_ESC=%BATCH_DIR:'=''%"
set "CFG_ESC=%CONFIG_ABS:'=''%"
set "ML_CMD=addpath('%BATCH_ESC%'); sm_car_batch('%CFG_ESC%'!OVR_ARGS!);"

set "SM_CAR_HEADLESS=1"
cd /d "%ROOT_DIR%"
echo [batch] MATLAB : %MATLAB_BIN%
echo [batch] Config : %CONFIG_ABS%
"%MATLAB_BIN%" -batch "%ML_CMD%"
set "RC=%ERRORLEVEL%"
cd /d "%ORIG_DIR%"
exit /b %RC%

:write_stop_flag
call :resolve_path "%~1" FLAG_DIR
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
if exist "%RAW_P%" (
    for %%I in ("%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
if exist "%ROOT_DIR%\%RAW_P%" (
    for %%I in ("%ROOT_DIR%\%RAW_P%") do set "%~2=%%~fI"
    exit /b 0
)
for %%I in ("%RAW_P%") do set "%~2=%%~fI"
exit /b 0

:find_matlab
set "MATLAB_BIN="
if defined MATLAB_EXE if exist "%MATLAB_EXE%" (
    set "MATLAB_BIN=%MATLAB_EXE%"
    exit /b 0
)
for /f "delims=" %%M in ('where matlab.exe 2^>nul') do (
    if not defined MATLAB_BIN set "MATLAB_BIN=%%M"
)
if defined MATLAB_BIN exit /b 0
for /f "delims=" %%D in ('dir /b /ad /o-n "C:\Program Files\MATLAB\R*" 2^>nul') do (
    if not defined MATLAB_BIN if exist "C:\Program Files\MATLAB\%%D\bin\matlab.exe" (
        set "MATLAB_BIN=C:\Program Files\MATLAB\%%D\bin\matlab.exe"
    )
)
exit /b 0

:bad_workers
echo [ERROR] --workers must be a positive integer ^>= 1.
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
echo   --stop-now ^<dir^>          Drop stop_now.flag to halt active batch cleanly
echo   --stop-lap ^<dir^>          Drop stop_lap.flag to finish current lap and stop
echo   -h, --help                Show this help message
exit /b 0
