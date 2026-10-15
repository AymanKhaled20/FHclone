<#
.SYNOPSIS
  Builds the DriveSim editor target. Fails on any compiler warning coming from our Source/ folder.
.PARAMETER Configuration
  Development (default) or DebugGame.
#>
param(
    [ValidateSet('Development', 'DebugGame')]
    [string]$Configuration = 'Development',
    [string]$Target = 'DriveSimEditor'
)
$ErrorActionPreference = 'Stop'

$Root = Split-Path -Parent $PSScriptRoot
$UProject = Join-Path $Root 'DriveSim.uproject'
$UERoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.8' }
$BuildBat = Join-Path $UERoot 'Engine\Build\BatchFiles\Build.bat'
if (-not (Test-Path $BuildBat)) { throw "Build.bat not found at $BuildBat (set UE_ROOT)" }

$Log = New-Object System.Collections.Generic.List[string]
& $BuildBat $Target Win64 $Configuration "-Project=$UProject" -WaitMutex -NoHotReloadFromIDE 2>&1 |
    ForEach-Object { $Log.Add("$_"); Write-Host $_ }
$BuildExit = $LASTEXITCODE

$SourceDir = [regex]::Escape((Join-Path $Root 'Source'))
$OurWarnings = $Log | Where-Object { $_ -match $SourceDir -and $_ -match '\bwarning\b' }

if ($BuildExit -ne 0) {
    Write-Host "BUILD FAILED (exit $BuildExit)" -ForegroundColor Red
    exit $BuildExit
}
if ($OurWarnings) {
    Write-Host "BUILD FAILED: $($OurWarnings.Count) warning(s) in Source/" -ForegroundColor Red
    $OurWarnings | ForEach-Object { Write-Host "  $_" -ForegroundColor Yellow }
    exit 1
}
Write-Host "BUILD OK ($Target $Configuration)" -ForegroundColor Green
