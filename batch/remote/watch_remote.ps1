<#
.SYNOPSIS
    External sidecar watcher for sm_car Batch v2 remote Cloudflare Worker monitor.
.DESCRIPTION
    Polls a batch output directory (or the latest batch under work\runs\),
    pushes live progress, KPIs, log tail, and host CPU/RAM telemetry to a
    Cloudflare Worker endpoint, and executes password-gated remote Stop/Resume
    commands without ever blocking or hanging if MATLAB hangs.
#>
param(
    [string]$Url = "",
    [string]$Token = "",
    [string]$OutputDir = "",
    [string]$RunsRoot = "",
    [string]$ConfigPath = "",
    [int]$Workers = 0,
    [int]$IntervalS = 10,
    [switch]$ExitWhenDone,
    [switch]$Once
)

$ErrorActionPreference = "Continue"
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
Add-Type -AssemblyName Microsoft.VisualBasic -ErrorAction SilentlyContinue

$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$BatchDir  = Split-Path -Parent $ScriptDir
$RootDir   = Split-Path -Parent $BatchDir
$LocalCfgP = Join-Path $ScriptDir "remote.local.json"

# Load local fallback config (gitignored)
$localCfg = $null
if (Test-Path $LocalCfgP) {
    try { $localCfg = Get-Content -Path $LocalCfgP -Raw | ConvertFrom-Json } catch {}
}

if ([string]::IsNullOrWhiteSpace($Url)) {
    if ($env:SM_CAR_REMOTE_URL) { $Url = $env:SM_CAR_REMOTE_URL }
    elseif ($localCfg -and $localCfg.url) { $Url = [string]$localCfg.url }
}
if ([string]::IsNullOrWhiteSpace($Token)) {
    if ($env:SM_CAR_REMOTE_TOKEN) { $Token = $env:SM_CAR_REMOTE_TOKEN }
    elseif ($localCfg -and $localCfg.pushToken) { $Token = [string]$localCfg.pushToken }
}

if ([string]::IsNullOrWhiteSpace($Url) -or [string]::IsNullOrWhiteSpace($Token)) {
    Write-Error "Missing remote monitor URL or push token. Set SM_CAR_REMOTE_URL / SM_CAR_REMOTE_TOKEN, pass -Url/-Token, or create batch\remote\remote.local.json."
    exit 2
}

$Url = $Url.TrimEnd("/")
if ($IntervalS -lt 3) { $IntervalS = 3 }
if ([string]::IsNullOrWhiteSpace($RunsRoot)) {
    $RunsRoot = Join-Path $RootDir "work\runs"
}

function Resolve-TargetOutputDir {
    param([string]$ExplicitDir, [string]$RootRuns)
    if (-not [string]::IsNullOrWhiteSpace($ExplicitDir)) {
        return $ExplicitDir
    }
    if (-not (Test-Path $RootRuns)) { return "" }
    $dirs = Get-ChildItem -Path $RootRuns -Directory -ErrorAction SilentlyContinue |
        Where-Object { $_.Name -notlike "_*" } |
        Sort-Object LastWriteTime -Descending
    foreach ($d in $dirs) {
        if ((Test-Path (Join-Path $d.FullName "config_snapshot.json")) -or
            (Test-Path (Join-Path $d.FullName "batch.log"))) {
            return $d.FullName
        }
    }
    return ""
}

function Test-BatchProcessAlive {
    param([string]$OutDir, [switch]$DeepCheck)
    if ([string]::IsNullOrWhiteSpace($OutDir)) { return $false }
    $mlProcs = @(Get-Process -Name "MATLAB", "matlab" -ErrorAction SilentlyContinue)
    if ($mlProcs.Count -eq 0) { return $false }
    $qDir = Join-Path $OutDir ".queue"
    if (Test-Path $qDir) { return $true }
    if (-not $DeepCheck) {
        # Check if batch.log was modified recently (< 90s) while MATLAB is running
        $logP = Join-Path $OutDir "batch.log"
        if (Test-Path $logP) {
            $ageS = ((Get-Date) - (Get-Item $logP).LastWriteTime).TotalSeconds
            if ($ageS -lt 90) {
                $tail = @(Get-Content -Path $logP -Tail 5 -ErrorAction SilentlyContinue) -join "`n"
                if ($tail -notmatch "=== Batch complete") { return $true }
            }
        }
        return $false
    }
    try {
        $procs = Get-CimInstance Win32_Process -Filter "Name='MATLAB.exe' OR Name='matlab.exe'" -ErrorAction SilentlyContinue
        $normOut = $OutDir.ToLowerInvariant()
        foreach ($p in @($procs)) {
            $cl = [string]$p.CommandLine
            if ([string]::IsNullOrWhiteSpace($cl)) { continue }
            $clLow = $cl.ToLowerInvariant()
            if (($clLow.Contains("sm_car_batch") -or $clLow.Contains("workermain")) -and $clLow.Contains($normOut)) {
                return $true
            }
        }
    } catch {}
    return $false
}

$script:cpuCounter = $null
try {
    $script:cpuCounter = New-Object System.Diagnostics.PerformanceCounter("Processor", "% Processor Time", "_Total")
    [void]$script:cpuCounter.NextValue()
} catch {
    $script:cpuCounter = $null
}

function Get-HostStats {
    $totGB = 0.0; $usedGB = 0.0
    try {
        $ci = New-Object Microsoft.VisualBasic.Devices.ComputerInfo
        $totGB  = [math]::Round($ci.TotalPhysicalMemory / 1GB, 2)
        $freeGB = [math]::Round($ci.AvailablePhysicalMemory / 1GB, 2)
        $usedGB = [math]::Round($totGB - $freeGB, 2)
    } catch {}
    $cpuPct = $null
    if ($null -ne $script:cpuCounter) {
        try { $cpuPct = [math]::Round($script:cpuCounter.NextValue(), 1) } catch {}
    }
    $mlProcs  = @(Get-Process -Name "MATLAB" -ErrorAction SilentlyContinue)
    $simProcs = @(Get-Process -Name "matlab_sim_host" -ErrorAction SilentlyContinue)
    $mlWsMB   = [math]::Round((($mlProcs  | Measure-Object WorkingSet64 -Sum).Sum) / 1MB, 1)
    $simWsMB  = [math]::Round((($simProcs | Measure-Object WorkingSet64 -Sum).Sum) / 1MB, 1)

    return @{
        hostname     = $env:COMPUTERNAME
        ramTotalGB   = $totGB
        ramUsedGB    = $usedGB
        cpuPct       = $cpuPct
        matlabCount  = $mlProcs.Count
        matlabWsMB   = $mlWsMB
        simHostCount = $simProcs.Count
        simHostWsMB  = $simWsMB
    }
}

function Format-Eta {
    param([double]$Sec)
    if ([double]::IsNaN($Sec) -or [double]::IsInfinity($Sec) -or $Sec -lt 0) { return "--:--" }
    $s = [int][math]::Round($Sec)
    $h = [int][math]::Floor($s / 3600)
    $m = [int][math]::Floor(($s % 3600) / 60)
    $r = $s % 60
    if ($h -gt 0) { return ("{0}:{1:D2}:{2:D2}" -f $h, $m, $r) }
    return ("{0:D2}:{1:D2}" -f $m, $r)
}

function Parse-DoubleOrNull {
    param($Val)
    if ($null -eq $Val) { return $null }
    $s = [string]$Val
    if ([string]::IsNullOrWhiteSpace($s) -or $s -eq "NaN" -or $s -eq "Inf" -or $s -eq "-Inf") { return $null }
    $d = 0.0
    if ([double]::TryParse($s, [System.Globalization.NumberStyles]::Float, [System.Globalization.CultureInfo]::InvariantCulture, [ref]$d)) {
        return $d
    }
    return $null
}

$workerEtaAnchor = @{}

function Build-BatchSnapshot {
    param([string]$OutDir)

    $hostStats = Get-HostStats
    if ([string]::IsNullOrWhiteSpace($OutDir) -or -not (Test-Path $OutDir)) {
        return @{
            batchName        = "(waiting for batch)"
            state            = "IDLE"
            coordinatorAlive = $false
            host             = $hostStats
            counts           = @{ total = 0; ok = 0; error = 0; stopped = 0; pending = 0 }
            activeWorkers    = @()
            runs             = @()
            logTail          = @()
        }
    }

    $cfgSnap = $null
    $snapPath = Join-Path $OutDir "config_snapshot.json"
    if (Test-Path $snapPath) {
        try { $cfgSnap = Get-Content -Path $snapPath -Raw | ConvertFrom-Json } catch {}
    }

    $runTagMap = @{}
    $maneuver = ""
    if ($cfgSnap) {
        if ($cfgSnap.defaults -and $cfgSnap.defaults.maneuver) { $maneuver = [string]$cfgSnap.defaults.maneuver }
        if ($cfgSnap.runs) {
            foreach ($r in @($cfgSnap.runs)) {
                if ($null -ne $r.index) { $runTagMap[[int]$r.index] = [string]$r.tag }
                if ([string]::IsNullOrWhiteSpace($maneuver) -and $r.maneuver) { $maneuver = [string]$r.maneuver }
            }
        }
    }

    # Parse metrics.csv keyed by runIndex
    $metricsByIdx = @{}
    $metPath = Join-Path $OutDir "metrics.csv"
    if (Test-Path $metPath) {
        try {
            $mRows = Import-Csv -Path $metPath
            foreach ($mr in @($mRows)) {
                $idxVal = Parse-DoubleOrNull $mr.runIndex
                if ($null -ne $idxVal) { $metricsByIdx[[int]$idxVal] = $mr }
            }
        } catch {}
    }

    # Parse manifest.csv
    $runsList = New-Object System.Collections.ArrayList
    $cTotal = 0; $cOk = 0; $cErr = 0; $cStop = 0; $cPend = 0
    $manPath = Join-Path $OutDir "manifest.csv"
    if (Test-Path $manPath) {
        try {
            $rows = Import-Csv -Path $manPath
            foreach ($row in @($rows)) {
                $cTotal++
                $st = ([string]$row.status).ToUpperInvariant()
                switch ($st) {
                    "OK"      { $cOk++ }
                    "ERROR"   { $cErr++ }
                    "TIMEOUT" { $cErr++ }
                    "STOPPED" { $cStop++ }
                    default   { $cPend++ }
                }
                $idx = [int](Parse-DoubleOrNull $row.runIndex)
                $mr = $metricsByIdx[$idx]
                [void]$runsList.Add(@{
                    runIndex   = $idx
                    tag        = [string]$row.tag
                    status     = $st
                    wallTimeS  = Parse-DoubleOrNull $row.wallTimeS
                    endTimeS   = Parse-DoubleOrNull $row.endTimeS
                    stopReason = [string]$row.stopReason
                    lapTime    = if ($mr) { Parse-DoubleOrNull $mr.lapTime } else { $null }
                    maxVx      = if ($mr) { Parse-DoubleOrNull $mr.maxVx } else { $null }
                    maxAbsGy   = if ($mr) { Parse-DoubleOrNull $mr.maxAbsGy } else { $null }
                    minWheelFz = if ($mr) { Parse-DoubleOrNull $mr.minWheelFz } else { $null }
                })
            }
        } catch {}
    } elseif ($cfgSnap -and $cfgSnap.runs) {
        $cTotal = @($cfgSnap.runs).Count
        $cPend  = $cTotal
    }

    # Active workers from .queue/active_W*.json + .run_NNN/progress.json
    $activeWorkers = New-Object System.Collections.ArrayList
    $qDir = Join-Path $OutDir ".queue"
    $nowUtc = [DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
    if (Test-Path $qDir) {
        $aFiles = Get-ChildItem -Path $qDir -Filter "active_W*.json" -ErrorAction SilentlyContinue | Sort-Object Name
        foreach ($af in @($aFiles)) {
            try {
                $a = Get-Content -Path $af.FullName -Raw | ConvertFrom-Json
                $wId = [int]$a.workerId
                $rIdx = [int]$a.runIndex
                $stopT = Parse-DoubleOrNull $a.stopTime
                $startAt = Parse-DoubleOrNull $a.startedAt
                $wallS = if ($null -ne $startAt) { [math]::Max(0.0, $nowUtc - $startAt) } else { $null }

                $progT = $null; $progDist = $null; $progLap = $null
                $pFile = Join-Path ([string]$a.runWorkDir) "progress.json"
                if (Test-Path $pFile) {
                    try {
                        $pTxt = (Get-Content -Path $pFile -Raw).Trim()
                        if ($pTxt.EndsWith("}")) {
                            $pr = $pTxt | ConvertFrom-Json
                            $progT    = Parse-DoubleOrNull $pr.t
                            $progDist = Parse-DoubleOrNull $pr.dist
                            $progLap  = Parse-DoubleOrNull $pr.nLap
                        }
                    } catch {}
                }

                $etaStr = "--:--"
                $aKey = "W${wId}_R${rIdx}"
                if ($null -ne $progT -and $null -ne $wallS) {
                    if (-not $workerEtaAnchor.ContainsKey($aKey) -or ($workerEtaAnchor[$aKey].t -le 1e-4 -and $progT -gt 1e-4)) {
                        $workerEtaAnchor[$aKey] = @{ t = $progT; wall = $wallS }
                    }
                    $dtSim  = $progT - $workerEtaAnchor[$aKey].t
                    $dtWall = $wallS - $workerEtaAnchor[$aKey].wall
                    if ($null -ne $stopT -and $stopT -gt 0 -and $dtSim -gt 0.25 -and $dtWall -gt 0.25) {
                        $etaStr = Format-Eta ($dtWall * ($stopT - $progT) / $dtSim)
                    }
                }

                $rTag = if ($runTagMap.ContainsKey($rIdx)) { $runTagMap[$rIdx] } else { "run_$rIdx" }
                [void]$activeWorkers.Add(@{
                    workerId = $wId
                    runIndex = $rIdx
                    tag      = $rTag
                    stopTime = $stopT
                    t        = $progT
                    dist     = $progDist
                    nLap     = $progLap
                    wallS    = $wallS
                    eta      = $etaStr
                })
            } catch {}
        }
    }

    # Recent batch.log lines (cast to plain [string] so PS5.1 ConvertTo-Json never walks Get-Content PSDrive metadata)
    $logTail = @()
    $logPath = Join-Path $OutDir "batch.log"
    if (Test-Path $logPath) {
        try {
            $logTail = @(Get-Content -Path $logPath -Tail 60 -ErrorAction SilentlyContinue | ForEach-Object { [string]$_ })
        } catch {}
    }

    $coordAlive = Test-BatchProcessAlive -OutDir $OutDir
    $hasStopFlag = (Test-Path (Join-Path $OutDir "stop_now.flag")) -or (Test-Path (Join-Path $OutDir "stop_lap.flag"))
    $state = "IDLE"
    if ($coordAlive -or $activeWorkers.Count -gt 0) {
        $state = if ($hasStopFlag) { "STOPPING" } else { "RUNNING" }
    } elseif ($cTotal -gt 0) {
        if ($cPend -eq 0 -and $cStop -eq 0 -and $cErr -eq 0) {
            $state = "COMPLETED"
        } elseif ($cStop -gt 0 -or $hasStopFlag) {
            $state = "STOPPED"
        } elseif ($cErr -gt 0 -and $cPend -eq 0) {
            $state = "ERROR"
        } else {
            $state = "STOPPED"
        }
    }

    return @{
        batchName        = Split-Path -Leaf $OutDir
        maneuver         = $maneuver
        mode             = if ($cfgSnap) { [string]$cfgSnap.mode } else { "" }
        outputMode       = if ($cfgSnap) { [string]$cfgSnap.outputMode } else { "" }
        workers          = if ($cfgSnap) { [int]$cfgSnap.workers } else { 0 }
        state            = $state
        coordinatorAlive = $coordAlive
        counts           = @{ total = $cTotal; ok = $cOk; error = $cErr; stopped = $cStop; pending = $cPend }
        activeWorkers    = @($activeWorkers.ToArray())
        runs             = @($runsList.ToArray())
        logTail          = @($logTail)
        host             = $hostStats
    }
}

function Invoke-RemoteCommand {
    param($Cmd, [string]$OutDir)
    $action = [string]$Cmd.action
    if ([string]::IsNullOrWhiteSpace($OutDir) -or -not (Test-Path $OutDir)) {
        return @{ id = $Cmd.id; status = "error"; message = "No active batch outputDir found." }
    }

    switch ($action) {
        "stop_lap" {
            $fp = Join-Path $OutDir "stop_lap.flag"
            Set-Content -Path $fp -Value (Get-Date -Format "yyyy-MM-dd HH:mm:ss") -Encoding ASCII
            return @{ id = $Cmd.id; status = "ok"; message = "Wrote stop_lap.flag" }
        }
        "stop_now" {
            $fp = Join-Path $OutDir "stop_now.flag"
            Set-Content -Path $fp -Value (Get-Date -Format "yyyy-MM-dd HH:mm:ss") -Encoding ASCII
            return @{ id = $Cmd.id; status = "ok"; message = "Wrote stop_now.flag" }
        }
        "resume" {
            if (Test-BatchProcessAlive -OutDir $OutDir -DeepCheck) {
                return @{ id = $Cmd.id; status = "ignored"; message = "Batch MATLAB process is already running." }
            }
            $cfgUse = $ConfigPath
            if ([string]::IsNullOrWhiteSpace($cfgUse) -or -not (Test-Path $cfgUse)) {
                $cfgUse = Join-Path $OutDir "config_snapshot.json"
            }
            if (-not (Test-Path $cfgUse)) {
                return @{ id = $Cmd.id; status = "error"; message = "config_snapshot.json not found for resume." }
            }
            $batPath = Join-Path $BatchDir "run_headless.bat"
            $argList = "/c `"$batPath`" --config `"$cfgUse`" --output-dir `"$OutDir`" --resume"
            if ($Workers -gt 0) {
                $argList += " --workers $Workers"
            }
            $psi = New-Object System.Diagnostics.ProcessStartInfo
            $psi.FileName = "cmd.exe"
            $psi.Arguments = $argList
            $psi.WorkingDirectory = $RootDir
            $psi.UseShellExecute = $false
            $psi.CreateNoWindow = $true
            [void][System.Diagnostics.Process]::Start($psi)
            return @{ id = $Cmd.id; status = "ok"; message = "Launched run_headless.bat --resume" }
        }
        default {
            return @{ id = $Cmd.id; status = "error"; message = "Unknown action: $action" }
        }
    }
}

Write-Host "[remote] Watching -> $Url (interval=${IntervalS}s)"
$pendingAck = $null

while ($true) {
    $targetDir = Resolve-TargetOutputDir -ExplicitDir $OutputDir -RootRuns $RunsRoot
    $snap = Build-BatchSnapshot -OutDir $targetDir

    $payload = @{ batch = $snap }
    if ($null -ne $pendingAck) {
        $payload.ackCommand = $pendingAck
    }

    try {
        $json = $payload | ConvertTo-Json -Depth 5 -Compress
        $bytes = [System.Text.Encoding]::UTF8.GetBytes($json)
        $headers = @{
            "Authorization" = "Bearer $Token"
        }
        $resp = Invoke-RestMethod -Uri "$Url/api/push" -Method Post -Headers $headers -ContentType "application/json; charset=utf-8" -Body $bytes -TimeoutSec 8
        $pendingAck = $null

        if ($resp -and $resp.pendingCommand -and $resp.pendingCommand.id) {
            Write-Host ("[remote] Received command: {0} ({1})" -f $resp.pendingCommand.action, $resp.pendingCommand.id)
            $pendingAck = Invoke-RemoteCommand -Cmd $resp.pendingCommand -OutDir $targetDir
            Write-Host ("[remote] Command result: {0} - {1}" -f $pendingAck.status, $pendingAck.message)
            # Push ack promptly instead of waiting full IntervalS
            Start-Sleep -Seconds 1
            continue
        }
    } catch {
        Write-Host ("[remote] Push warning: {0}" -f $_.Exception.Message)
    }

    if ($Once -or ($ExitWhenDone -and $snap.state -eq "COMPLETED")) {
        if (-not $Once) { Write-Host "[remote] Batch COMPLETED and -ExitWhenDone set; exiting watcher." }
        break
    }

    Start-Sleep -Seconds $IntervalS
}
