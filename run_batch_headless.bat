@echo off
setlocal EnableExtensions EnableDelayedExpansion

REM ============================================================================
REM run_batch_headless.bat -- Headless MATLAB batch launcher for SSVT_FSAE
REM
REM Usage:
REM   1) Drag & drop a batch_config.json file onto this .bat file
REM   2) Double-click to choose a batch_config.json via Windows file picker
REM   3) CLI: run_batch_headless.bat [path\to\batch_config.json] [--no-pause]
REM ============================================================================

set "ROOT_DIR=%~dp0"
if "%ROOT_DIR:~-1%"=="\" set "ROOT_DIR=%ROOT_DIR:~0,-1%"
cd /d "%ROOT_DIR%"

set "CONFIG_PATH="
set "NO_PAUSE=0"

for %%A in (%*) do (
    if /I "%%~A"=="--no-pause" (
        set "NO_PAUSE=1"
    ) else (
        if not defined CONFIG_PATH set "CONFIG_PATH=%%~fA"
    )
)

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

REM If no config path was passed/dropped, open a Windows file picker
if not defined CONFIG_PATH (
    echo Opening file picker to select batch_config.json ^(Cancel to run default batch^)...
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

if defined CONFIG_PATH (
    if not exist "!CONFIG_PATH!" (
        echo [ERROR] Config file not found: !CONFIG_PATH!
        if "%NO_PAUSE%"=="0" pause
        exit /b 1
    )
    REM Escape single quotes for MATLAB string literal
    set "MATLAB_CFG=!CONFIG_PATH:'=''!"
    set "MATLAB_CMD=sm_car_batch_sim('!MATLAB_CFG!');"
) else (
    echo.
    set /p "RUN_DEF=No JSON selected. Run default sm_car_batch_sim() batch? [y/N]: "
    if /I not "!RUN_DEF!"=="y" (
        echo Cancelled.
        exit /b 0
    )
    set "MATLAB_CMD=sm_car_batch_sim();"
)

echo.
echo ============================================================================
echo  SSVT_FSAE Headless Batch Runner
echo  Project : %ROOT_DIR%
echo  MATLAB  : %MATLAB_EXE%
if defined CONFIG_PATH (
    echo  Config  : !CONFIG_PATH!
) else (
    echo  Config  : ^(default_config inside sm_car_batch_sim.m^)
)
echo  Tip     : Close MATLAB Desktop UI / heavy browsers for max RAM headroom.
echo ============================================================================
echo.

"%MATLAB_EXE%" -batch "!MATLAB_CMD!"
set "EXIT_CODE=%ERRORLEVEL%"

echo.
echo ============================================================================
if "%EXIT_CODE%"=="0" (
    echo  Headless batch finished cleanly ^(exit code 0^).
) else (
    echo  Headless batch exited with error code %EXIT_CODE%.
)
echo ============================================================================

if "%NO_PAUSE%"=="0" pause
exit /b %EXIT_CODE%
