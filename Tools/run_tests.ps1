<#
.SYNOPSIS
  Builds DriveSim and runs every automated check headless, then prints a pass/fail table.
.DESCRIPTION
  1. Header-purity check on Source/DriveSimPhysics/Public/Sim, and the Python analysis-tool unit tests.
  2. Build (Tools/build.ps1) unless -NoBuild.
  3. UE automation tests matching -Filter, run in the headless editor.
  Exits non-zero if anything fails or no tests ran.
.PARAMETER Filter
  Automation test filter (default: DriveSim). Examples: DriveSim.Unit, DriveSim.Smoke.
.PARAMETER PreCmds
  Console commands run before the tests, comma separated. Example: 'ds.robot.record 1' records telemetry for
  every robot run (then plot them with Tools/Analysis/plot_run.py).
.EXAMPLE
  .\Tools\run_tests.ps1 -Filter DriveSim.Unit
#>
param(
    [string]$Filter = 'DriveSim',
    [string]$PreCmds = '',
    [switch]$NoBuild
)
$ErrorActionPreference = 'Stop'

$Root = Split-Path -Parent $PSScriptRoot
$UProject = Join-Path $Root 'DriveSim.uproject'
$UERoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { (Get-ItemProperty 'HKCU:\Software\Epic Games\Unreal Engine\Builds' -Name '5.9' -ErrorAction SilentlyContinue).'5.9' }
$EditorCmd = Join-Path $UERoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'

# 1. Header purity
& py -3 (Join-Path $Root 'Tools\check_header_purity.py')
if ($LASTEXITCODE -ne 0) { exit 1 }
# unittest reports on stderr; under 'Stop', PowerShell 5.1 would treat that as a terminating error.
$ErrorActionPreference = 'Continue'
$PyLog = & py -3 -m unittest discover -s (Join-Path $Root 'Tools\Analysis\tests') 2>&1 | Out-String
$PyExit = $LASTEXITCODE
$ErrorActionPreference = 'Stop'
if ($PyExit -ne 0) { Write-Host $PyLog; Write-Host 'PYTHON TESTS FAILED' -ForegroundColor Red; exit 1 }
Write-Host "PYTHON TESTS OK ($([regex]::Match($PyLog, 'Ran (\d+) test').Groups[1].Value) tests in Tools/Analysis/tests)"

# 2. Build
if (-not $NoBuild) {
    & (Join-Path $PSScriptRoot 'build.ps1') *> $null
    if ($LASTEXITCODE -ne 0) { Write-Host 'BUILD FAILED (run Tools\build.ps1 for details)' -ForegroundColor Red; exit 1 }
    Write-Host 'BUILD OK'
}

# 3. Automation tests
$ReportDir = Join-Path $Root 'Saved\TestReport'
if (Test-Path $ReportDir) { Remove-Item $ReportDir -Recurse -Force }
$LogFile = Join-Path $Root 'Saved\Logs\run_tests.log'
Write-Host "Running automation tests '$Filter' (log: $LogFile)"
$Exec = if ($PreCmds) { "$PreCmds,Automation RunTests $Filter" } else { "Automation RunTests $Filter" }
& $EditorCmd $UProject "-ExecCmds=$Exec" -unattended -nullrhi -nosplash -nop4 -NoSound `
    "-ReportExportPath=$ReportDir" "-abslog=$LogFile" -TestExit="Automation Test Queue Empty" | Out-Null

$Index = Join-Path $ReportDir 'index.json'
if (-not (Test-Path $Index)) { Write-Host "NO TEST REPORT (editor exit $LASTEXITCODE; see $LogFile)" -ForegroundColor Red; exit 1 }
# index.json may start with a UTF-8 BOM
$Report = [IO.File]::ReadAllText($Index).TrimStart([char]0xFEFF) | ConvertFrom-Json

$Rows = foreach ($t in $Report.tests) {
    [pscustomobject]@{
        Result = if ($t.state -eq 'Success') { 'PASS' } else { 'FAIL' }
        Test   = $t.fullTestPath
        Errors = ($t.entries | Where-Object { $_.event.type -eq 'Error' } | ForEach-Object { $_.event.message }) -join ' | '
    }
}
if (-not $Rows) { Write-Host "NO TESTS MATCHED '$Filter'" -ForegroundColor Red; exit 1 }
$Rows | Format-Table -AutoSize -Wrap | Out-String | Write-Host

$Failed = @($Rows | Where-Object Result -ne 'PASS')
if ($Failed.Count) { Write-Host "$($Failed.Count) of $(@($Rows).Count) test(s) FAILED" -ForegroundColor Red; exit 1 }
Write-Host "ALL $(@($Rows).Count) TEST(S) PASSED" -ForegroundColor Green
