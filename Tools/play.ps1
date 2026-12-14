<#
.SYNOPSIS
  Launch DriveSim windowed for a play-test, or close it gracefully.
.EXAMPLE
  .\Tools\play.ps1 -Exec "ds.cam 1,ds.debug.forces 1,ds.robot bump_track kerb_run"
  .\Tools\play.ps1 -Stop
#>
param(
    [string]$Map = '/Game/DriveSim/Maps/ProvingGround',
    [string]$Exec = '',          # console commands run at startup, comma separated
    [int]$ResX = 1600,
    [int]$ResY = 900,
    [switch]$Stop
)
$ErrorActionPreference = 'Stop'
$Root = Split-Path $PSScriptRoot -Parent
$UERoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { (Get-ItemProperty 'HKCU:\Software\Epic Games\Unreal Engine\Builds' -Name '5.9' -ErrorAction SilentlyContinue).'5.9' }
$Editor = Join-Path $UERoot 'Engine\Binaries\Win64\UnrealEditor.exe'

function Stop-Game {
    # Ask the window to close, like clicking X, so the GPU device and swap chain shut down cleanly.
    # A forced kill tears them down abruptly, which can make other displays blink.
    $Procs = @(Get-Process UnrealEditor -ErrorAction SilentlyContinue | Where-Object { $_.MainWindowTitle -like 'DriveSim*' })
    if (-not $Procs) { return }
    $Procs | ForEach-Object { [void]$_.CloseMainWindow() }
    $Deadline = (Get-Date).AddSeconds(30)
    while ((Get-Date) -lt $Deadline -and ($Procs | Where-Object { -not $_.HasExited })) { Start-Sleep -Milliseconds 500 }
    $Procs | Where-Object { -not $_.HasExited } | ForEach-Object {
        Write-Warning "DriveSim (pid $($_.Id)) did not close in 30 s; killing it"
        $_.Kill()
    }
    Write-Host 'DriveSim closed'
}

if ($Stop) { Stop-Game; return }

Stop-Game
$GameArgs = @("`"$Root\DriveSim.uproject`"", $Map, '-game', '-windowed', "-ResX=$ResX", "-ResY=$ResY", '-log')
if ($Exec) { $GameArgs += "-ExecCmds=`"$Exec`"" }
$P = Start-Process -FilePath $Editor -ArgumentList $GameArgs -PassThru
Write-Host "DriveSim started (pid $($P.Id)): $Map"
