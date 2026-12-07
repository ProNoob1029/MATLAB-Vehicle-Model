@echo off
setlocal EnableExtensions EnableDelayedExpansion

REM ============================================================================
REM run_batch_headless.bat -- Headless MATLAB batch launcher & TUI for SSVT_FSAE
REM
REM Usage:
REM   1) Drag & drop a batch_config.json file onto this .bat file
REM   2) Double-click to choose a batch_config.json via Windows file picker
REM   3) CLI:
REM      run_batch_headless.bat [batch_config.json | --default] [options]
REM
REM Options:
REM   --default         Run default sm_car_batch_sim() batch without prompt
REM   --workers N       Override cfg.numWorkers (e.g. --workers 2 or 3 for rapid)
REM   --rapid           Override cfg.simulationMode = 'rapid-accelerator'
REM   --rebuild-rapid   Override cfg.rebuildRapidTarget = true
REM   --no-zip          Override cfg.createZip = false
REM   --clean-cache     Wipe unlocked persistent worker cache slots before launch
REM   --log <file>      Tee console output to a log file
REM   --no-color        Disable ANSI terminal colors
REM   --no-pause        Exit immediately without waiting for keypress
REM   -h, --help        Show this help message
REM ============================================================================

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"
cd /d "%ROOT_DIR%"

set "CONFIG_PATH="
set "RUN_DEFAULT=0"
set "NO_PAUSE=0"
set "NO_COLOR_FLAG=0"
set "NO_ZIP=0"
set "CLEAN_CACHE=0"
set "RAPID_OVR=0"
set "REBUILD_RAPID=0"
set "WORKERS_OVR="
set "LOG_FILE="

:parse_args
if "%~1"=="" goto done_args
if /I "%~1"=="-h" goto show_help
if /I "%~1"=="--help" goto show_help
if /I "%~1"=="--default" (
    set "RUN_DEFAULT=1"
    shift
    goto parse_args
)
if /I "%~1"=="--no-pause" (
    set "NO_PAUSE=1"
    shift
    goto parse_args
)
if /I "%~1"=="--no-color" (
    set "NO_COLOR_FLAG=1"
    shift
    goto parse_args
)
if /I "%~1"=="--no-zip" (
    set "NO_ZIP=1"
    shift
    goto parse_args
)
if /I "%~1"=="--clean-cache" (
    set "CLEAN_CACHE=1"
    shift
    goto parse_args
)
if /I "%~1"=="--rapid" (
    set "RAPID_OVR=1"
    shift
    goto parse_args
)
if /I "%~1"=="--rebuild-rapid" (
    set "REBUILD_RAPID=1"
    shift
    goto parse_args
)
if /I "%~1"=="--workers" (
    if "%~2"=="" (
        echo [ERROR] --workers requires a numeric argument.
        exit /b 1
    )
    set "WORKERS_OVR=%~2"
    shift
    shift
    goto parse_args
)
if /I "%~1"=="--log" (
    if "%~2"=="" (
        echo [ERROR] --log requires a file path argument.
        exit /b 1
    )
    set "LOG_FILE=%~f2"
    shift
    shift
    goto parse_args
)
if not defined CONFIG_PATH (
    set "CONFIG_PATH=%~f1"
)
shift
goto parse_args

:show_help
echo.
echo SSVT_FSAE Headless Batch Runner ^(Windows^)
echo Usage: run_batch_headless.bat [batch_config.json ^| --default] [options]
echo.
echo Options:
echo   --default         Run default sm_car_batch_sim^(^) batch without prompting
echo   --workers N       Override cfg.numWorkers ^(1=serial, 2=Normal 16 GB, 3=Rapid 16 GB^)
echo   --rapid           Enable Rapid Accelerator mode ^(cached compiled target^)
echo   --rebuild-rapid   Force rebuild of cached Rapid Accelerator target^(s^)
echo   --no-zip          Skip creating the final .zip archive
echo   --clean-cache     Wipe unlocked persistent worker cache slots before launch
echo   --log ^<file^>      Tee live output to ^<file^> as well as the terminal
echo   --no-color        Disable ANSI colors ^(plain ASCII output^)
echo   --no-pause        Do not pause at exit ^(for scheduled / scripted runs^)
echo   -h, --help        Show this help message
echo.
exit /b 0

:done_args

REM Locate matlab.exe (PATH first, then C:\Program Files\MATLAB\*\bin\matlab.exe)
set "MATLAB_EXE="
for /f "delims=" %%M in ('where matlab.exe 2^>nul') do (
    if not defined MATLAB_EXE set "MATLAB_EXE=%%M"
)
if not defined MATLAB_EXE (
    for /d %%D in ("C:\Program Files\MATLAB\R*") do (
        if exist "%%D\bin\matlab.exe" set "MATLAB_EXE=%%D\bin\matlab.exe"
    )
)
if not defined MATLAB_EXE (
    echo [ERROR] Could not find matlab.exe on PATH or in C:\Program Files\MATLAB\.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

REM If no config path and not --default, open a Windows file picker
if not defined CONFIG_PATH if "%RUN_DEFAULT%"=="0" (
    echo Opening file picker to select batch_config.json ^(Cancel for default batch^)...
    for /f "usebackq delims=" %%F in (`powershell -NoProfile -STA -Command ^
        "Add-Type -AssemblyName System.Windows.Forms; " ^
        "$d = New-Object System.Windows.Forms.OpenFileDialog; " ^
        "$d.Title = 'Select sm_car batch_config.json (Cancel for default batch)'; " ^
        "$d.Filter = 'Batch Config JSON (*.json)|*.json|All Files (*.*)|*.*'; " ^
        "if (Test-Path '%ROOT_DIR%\batch_config.json') { $d.InitialDirectory = '%ROOT_DIR%' } " ^
        "elseif (Test-Path ([Environment]::GetFolderPath('UserProfile') + '\Downloads')) { $d.InitialDirectory = [Environment]::GetFolderPath('UserProfile') + '\Downloads' } " ^
        "else { $d.InitialDirectory = '%ROOT_DIR%' }; " ^
        "if ($d.ShowDialog() -eq [System.Windows.Forms.DialogResult]::OK) { Write-Output $d.FileName }"`) do (
        set "CONFIG_PATH=%%F"
    )
)

REM Validate config or confirm default batch
if defined CONFIG_PATH (
    if not exist "!CONFIG_PATH!" (
        echo [ERROR] Config file not found: !CONFIG_PATH!
        if "%NO_PAUSE%"=="0" pause
        exit /b 1
    )
) else (
    if "%RUN_DEFAULT%"=="0" (
        echo.
        set /p "RUN_DEF=No JSON selected. Run default sm_car_batch_sim() batch? [y/N]: "
        if /I not "!RUN_DEF!"=="y" (
            echo Cancelled.
            exit /b 0
        )
    )
)

REM Enable ANSI colors unless --no-color, --log, or NO_COLOR env var is set
if "%NO_COLOR_FLAG%"=="1" (
    set "BATCH_TUI_COLOR=0"
) else if defined LOG_FILE (
    set "BATCH_TUI_COLOR=0"
) else if defined NO_COLOR (
    set "BATCH_TUI_COLOR=0"
) else (
    set "BATCH_TUI_COLOR=1"
)

REM Update console window title
if defined CONFIG_PATH (
    for %%F in ("!CONFIG_PATH!") do title SSVT_FSAE Batch Runner - %%~nxF
) else (
    title SSVT_FSAE Batch Runner - Default Batch
)

REM Pre-flight system & JSON dashboard (instant, colorized when BATCH_TUI_COLOR=1)
set "PS_CFG=!CONFIG_PATH!"
set "PS_WOVR=!WORKERS_OVR!"
set "PS_NOZIP=!NO_ZIP!"
set "PS_RAPID=!RAPID_OVR!"
set "PS_MATLAB=!MATLAB_EXE!"
set "PS_ROOT=!ROOT_DIR!"
powershell -NoProfile -Command ^
    "$useCol = ($env:BATCH_TUI_COLOR -eq '1') -and (-not [Console]::IsOutputRedirected); " ^
    "function Out($txt, $col) { if ($useCol -and $col) { Write-Host $txt -ForegroundColor $col } else { Write-Host $txt } }; " ^
    "$os = Get-CimInstance Win32_OperatingSystem; $cpu = Get-CimInstance Win32_Processor | Select-Object -First 1; " ^
    "$totGB = [math]::Round($os.TotalVisibleMemorySize/1MB, 1); $freeGB = [math]::Round($os.FreePhysicalMemory/1MB, 1); " ^
    "Write-Host ''; Out '============================================================================' 'DarkGray'; " ^
    "Out '  SSVT_FSAE Headless Batch Runner (Windows)' 'Cyan'; " ^
    "Out '----------------------------------------------------------------------------' 'DarkGray'; " ^
    "Out ('  Host    : {0} | CPU: {1}c/{2}t | RAM: {3} / {4} GB free' -f $env:COMPUTERNAME, $cpu.NumberOfCores, $cpu.NumberOfLogicalProcessors, $freeGB, $totGB) 'Gray'; " ^
    "Out ('  Project : {0}' -f $env:PS_ROOT) 'DarkGray'; " ^
    "Out ('  MATLAB  : {0}' -f $env:PS_MATLAB) 'DarkGray'; " ^
    "$effW = 1; $simM = 'normal'; " ^
    "if ($env:PS_CFG) { " ^
    "  Out ('  Config  : {0}' -f $env:PS_CFG) 'White'; " ^
    "  try { " ^
    "    $j = Get-Content -Raw -Path $env:PS_CFG | ConvertFrom-Json; " ^
    "    $nRuns = if ($j.runs) { @($j.runs).Count } elseif ($j.maneuvers) { @($j.maneuvers).Count } else { 13 }; " ^
    "    $effW = if ($env:PS_WOVR) { [int]$env:PS_WOVR } elseif ($j.numWorkers) { [int]$j.numWorkers } else { 1 }; " ^
    "    $simM = if ($env:PS_RAPID -eq '1') { 'rapid-accelerator' } elseif ($j.simulationMode) { [string]$j.simulationMode } else { 'normal' }; " ^
    "    $fr = if ($null -ne $j.useFastRestart) { $j.useFastRestart } else { $true }; " ^
    "    $lm = if ($null -ne $j.lowMemoryMode) { $j.lowMemoryMode } else { $true }; " ^
    "    $zp = if ($env:PS_NOZIP -eq '1') { $false } elseif ($null -ne $j.createZip) { $j.createZip } else { $true }; " ^
    "    $mv = if ($j.matVersion) { $j.matVersion } else { '-v7' }; " ^
    "    Out ('  Batch   : {0} run(s) | workers={1} | mode={2} | fastRestart={3} | lowMem={4} | mat={5} | zip={6}' -f $nRuns, $effW, $simM, $fr, $lm, $mv, $zp) 'Cyan'; " ^
    "  } catch { Out '  Batch   : (could not pre-parse JSON; MATLAB will validate)' 'Yellow' } " ^
    "} else { " ^
    "  if ($env:PS_WOVR) { $effW = [int]$env:PS_WOVR }; " ^
    "  if ($env:PS_RAPID -eq '1') { $simM = 'rapid-accelerator' }; " ^
    "  Out ('  Config  : default_config (13 maneuvers) | workers={0} | mode={1}' -f $effW, $simM) 'Cyan'; " ^
    "} " ^
    "$perW = if ($simM -match 'rapid') { 3.5 } else { 4.5 }; " ^
    "$needGB = 1.5 + ($effW * $perW); " ^
    "if ($freeGB -lt $needGB) { " ^
    "  Out ('  [WARN]  : Free RAM ({0} GB) is below typical peak (~{1:N1} GB for {2}w {3}). Staggering/guards active; close heavy apps.' -f $freeGB, $needGB, $effW, $simM) 'Yellow'; " ^
    "} else { " ^
    "  Out '  Memory  : OK (sufficient free RAM headroom for launch)' 'Green'; " ^
    "} " ^
    "Out '============================================================================' 'DarkGray'; Write-Host ''"

REM Build MATLAB invocation (applying optional CLI overrides)
set "HAS_OVR=0"
if defined WORKERS_OVR set "HAS_OVR=1"
if "%NO_ZIP%"=="1" set "HAS_OVR=1"
if "%CLEAN_CACHE%"=="1" set "HAS_OVR=1"
if "%RAPID_OVR%"=="1" set "HAS_OVR=1"
if "%REBUILD_RAPID%"=="1" set "HAS_OVR=1"

if defined CONFIG_PATH (
    set "MATLAB_CFG=!CONFIG_PATH:'=''!"
    if "%HAS_OVR%"=="1" (
        set "MATLAB_CMD=cfg = jsondecode(fileread('!MATLAB_CFG!'));"
        if defined WORKERS_OVR set "MATLAB_CMD=!MATLAB_CMD! cfg.numWorkers = !WORKERS_OVR!;"
        if "%NO_ZIP%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.createZip = false;"
        if "%CLEAN_CACHE%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.cleanWorkerCache = true;"
        if "%RAPID_OVR%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.simulationMode = 'rapid-accelerator';"
        if "%REBUILD_RAPID%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.rebuildRapidTarget = true;"
        set "MATLAB_CMD=!MATLAB_CMD! sm_car_batch_sim(cfg);"
    ) else (
        set "MATLAB_CMD=sm_car_batch_sim('!MATLAB_CFG!');"
    )
) else (
    if "%HAS_OVR%"=="1" (
        set "MATLAB_CMD=cfg = struct();"
        if defined WORKERS_OVR set "MATLAB_CMD=!MATLAB_CMD! cfg.numWorkers = !WORKERS_OVR!;"
        if "%NO_ZIP%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.createZip = false;"
        if "%CLEAN_CACHE%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.cleanWorkerCache = true;"
        if "%RAPID_OVR%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.simulationMode = 'rapid-accelerator';"
        if "%REBUILD_RAPID%"=="1" set "MATLAB_CMD=!MATLAB_CMD! cfg.rebuildRapidTarget = true;"
        set "MATLAB_CMD=!MATLAB_CMD! sm_car_batch_sim(cfg);"
    ) else (
        set "MATLAB_CMD=sm_car_batch_sim();"
    )
)

for /f "usebackq delims=" %%T in (`powershell -NoProfile -Command "[int][double]::Parse((Get-Date -UFormat %%s))"`) do set "START_EPOCH=%%T"

if defined LOG_FILE (
    echo [log] Mirroring output to: !LOG_FILE!
    powershell -NoProfile -Command "& '!MATLAB_EXE!' -batch \"!MATLAB_CMD!\" 2>&1 | Tee-Object -FilePath '!LOG_FILE!'; exit $LASTEXITCODE"
    set "EXIT_CODE=!ERRORLEVEL!"
) else (
    "%MATLAB_EXE%" -batch "!MATLAB_CMD!"
    set "EXIT_CODE=!ERRORLEVEL!"
)

for /f "usebackq delims=" %%T in (`powershell -NoProfile -Command "[int][double]::Parse((Get-Date -UFormat %%s))"`) do set "END_EPOCH=%%T"
set /a "ELAPSED_SEC=END_EPOCH-START_EPOCH"
set /a "ELAPSED_MIN=ELAPSED_SEC/60"
set /a "ELAPSED_REM=ELAPSED_SEC%%60"

echo.
echo ============================================================================
if "%EXIT_CODE%"=="0" (
    echo  Headless batch finished cleanly ^(exit code 0^) in !ELAPSED_MIN!m !ELAPSED_REM!s.
) else (
    echo  Headless batch exited with error code %EXIT_CODE% after !ELAPSED_MIN!m !ELAPSED_REM!s.
)
echo ============================================================================

if "%NO_PAUSE%"=="0" pause
exit /b %EXIT_CODE%
