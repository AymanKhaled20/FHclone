<#
.SYNOPSIS
  Runs an editor Python script headless against DriveSim.uproject.
.DESCRIPTION
  Uses the PythonScript commandlet. The editor log goes to Saved/Logs/EditorScripts/.
  Exits non-zero if the editor fails or the script raises a Python exception.
.PARAMETER Script
  Path to the .py file (usually under Tools/Editor/scripts/).
.PARAMETER Map
  Optional map path, passed to the script as the DS_MAP environment variable.
.PARAMETER Render
  Enable rendering (needed for screenshots). Without it the editor runs with -NullRHI.
.PARAMETER FullEditor
  Run the script in the full editor (-ExecutePythonScript) instead of the PythonScript commandlet, for editor
  subsystems the commandlet lacks (mesh merging). The window renders offscreen; the script must end with
  ds.quit_full_editor(). The full editor does not exit on a script error before that, so the run is killed and
  fails after -TimeoutMin minutes.
.PARAMETER TimeoutMin
  Minutes a -FullEditor run may take (default 20).
.EXAMPLE
  .\Tools\Editor\run_editor_script.ps1 -Script Tools\Editor\scripts\sandbox_map.py
#>
param(
    [Parameter(Mandatory)][string]$Script,
    [string]$Map,
    [switch]$Render,
    [switch]$FullEditor,
    [int]$TimeoutMin = 20
)
$ErrorActionPreference = 'Stop'

$Root = Split-Path -Parent (Split-Path -Parent $PSScriptRoot)
$UProject = Join-Path $Root 'DriveSim.uproject'
$UERoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { (Get-ItemProperty 'HKCU:\Software\Epic Games\Unreal Engine\Builds' -Name '5.9' -ErrorAction SilentlyContinue).'5.9' }
$EditorCmd = Join-Path $UERoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$ScriptPath = (Resolve-Path $Script).Path

$LogDir = Join-Path $Root 'Saved\Logs\EditorScripts'
New-Item -ItemType Directory -Force $LogDir | Out-Null
$LogFile = Join-Path $LogDir ("{0}-{1:yyyyMMdd-HHmmss}.log" -f [IO.Path]::GetFileNameWithoutExtension($ScriptPath), (Get-Date))

if ($FullEditor) {
    $EditorArgs = @($UProject, "-ExecutePythonScript=$ScriptPath", '-unattended', '-nop4', '-nosplash', '-NoSound', '-RenderOffscreen', "-abslog=$LogFile")
    $env:DS_FULL_EDITOR = '1'
} else {
    $EditorArgs = @($UProject, '-run=pythonscript', "-script=$ScriptPath", '-unattended', '-nop4', '-nosplash', '-NoSound', "-abslog=$LogFile")
    if ($Render) { $EditorArgs += @('-AllowCommandletRendering', '-RenderOffscreen') } else { $EditorArgs += '-NullRHI' }
    $env:DS_FULL_EDITOR = $null
}

$env:DS_MAP = $Map
Write-Host "Running $([IO.Path]::GetFileName($ScriptPath)) (log: $LogFile)"
if ($FullEditor) {
    $Quoted = $EditorArgs | ForEach-Object { if ($_ -match ' ') { "`"$_`"" } else { $_ } }
    $Proc = Start-Process -FilePath $EditorCmd -ArgumentList $Quoted -PassThru -WindowStyle Hidden
    if (-not $Proc.WaitForExit($TimeoutMin * 60 * 1000)) {
        $Proc.Kill()
        Write-Host "EDITOR TIMED OUT after $TimeoutMin min (did the script reach ds.quit_full_editor()?)" -ForegroundColor Red
        exit 1
    }
    $EditorExit = $Proc.ExitCode
} else {
    & $EditorCmd @EditorArgs | Out-Null
    $EditorExit = $LASTEXITCODE
}

$Lines = Get-Content $LogFile
$Lines | Where-Object { $_ -match '\[ds\]' } | ForEach-Object { Write-Host ($_ -replace '^.*?\[ds\] ', '  ') }
$PyErrors = $Lines | Where-Object { $_ -match 'LogPython: Error|Traceback \(most recent call last\)' }

if ($PyErrors) {
    Write-Host 'PYTHON ERROR:' -ForegroundColor Red
    $Lines | Where-Object { $_ -match 'LogPython: Error' } | ForEach-Object { Write-Host "  $_" -ForegroundColor Red }
    exit 1
}
if ($EditorExit -ne 0) {
    Write-Host "EDITOR FAILED (exit $EditorExit)" -ForegroundColor Red
    exit $EditorExit
}
Write-Host 'OK' -ForegroundColor Green
