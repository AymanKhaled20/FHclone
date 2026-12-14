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
$UERoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { (Get-ItemProperty 'HKCU:\Software\Epic Games\Unreal Engine\Builds' -Name '5.9' -ErrorAction SilentlyContinue).'5.9' }
$BuildBat = Join-Path $UERoot 'Engine\Build\BatchFiles\Build.bat'
if (-not (Test-Path $BuildBat)) { throw "Build.bat not found at $BuildBat (set UE_ROOT)" }

# UBT's cached makefile can miss a source file added or removed just before a build: the first
# build then skips the new file or tries to compile the deleted one. Track the file list ourselves
# and discard the cached makefile whenever it changes.
$SourceList = (Get-ChildItem (Join-Path $Root 'Source') -Recurse -File |
    ForEach-Object { $_.FullName.Substring($Root.Length) } | Sort-Object) -join "`n"
$ListFile = Join-Path $Root 'Intermediate\DSSourceList.txt'
$Makefile = Join-Path $Root "Intermediate\Build\Win64\x64\$Target\$Configuration\Makefile.bin"
if ((Test-Path $ListFile) -and ((Get-Content $ListFile -Raw) -ne $SourceList) -and (Test-Path $Makefile)) {
    Write-Host 'Source file list changed: discarding cached UBT makefile'
    Remove-Item $Makefile -Force
}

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
New-Item -ItemType Directory -Force (Split-Path $ListFile) | Out-Null
Set-Content -Path $ListFile -Value $SourceList -NoNewline
if ($OurWarnings) {
    Write-Host "BUILD FAILED: $($OurWarnings.Count) warning(s) in Source/" -ForegroundColor Red
    $OurWarnings | ForEach-Object { Write-Host "  $_" -ForegroundColor Yellow }
    exit 1
}
Write-Host "BUILD OK ($Target $Configuration)" -ForegroundColor Green
exit 0
