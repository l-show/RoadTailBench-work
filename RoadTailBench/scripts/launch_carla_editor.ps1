param(
  [string]$CarlaRoot = "D:\carla0.9.15",
  [string]$VsDevCmd = "",
  [string]$MapName = "",
  [string]$HostName = "localhost",
  [int]$Port = 2000,
  [double]$WaitTimeout = 300,
  [double]$SleepAfterLoad = 3,
  [string]$EditorFlags = "",
  [switch]$CommandPlay,
  [switch]$Visible,
  [switch]$SkipMapLoad
)

$ErrorActionPreference = "Stop"

if (!(Test-Path -LiteralPath $CarlaRoot)) {
  throw "Cannot locate CARLA root: $CarlaRoot"
}

if ([string]::IsNullOrWhiteSpace($VsDevCmd)) {
  $candidates = @(
    "C:\Program Files (x86)\Microsoft Visual Studio\2019\Community\Common7\Tools\VsDevCmd.bat",
    "C:\Program Files (x86)\Microsoft Visual Studio\2019\Professional\Common7\Tools\VsDevCmd.bat",
    "C:\Program Files (x86)\Microsoft Visual Studio\2019\Enterprise\Common7\Tools\VsDevCmd.bat",
    "D:\VS2019IDE\Common7\Tools\VsDevCmd.bat"
  )
  foreach ($candidate in $candidates) {
    if (Test-Path -LiteralPath $candidate) {
      $VsDevCmd = $candidate
      break
    }
  }
}

if ([string]::IsNullOrWhiteSpace($VsDevCmd) -or !(Test-Path -LiteralPath $VsDevCmd)) {
  throw "Cannot locate VS2019 VsDevCmd.bat. Pass -VsDevCmd '<path>\VsDevCmd.bat'."
}

$repoRoot = Resolve-Path (Join-Path $PSScriptRoot "..")
$stamp = Get-Date -Format "yyyyMMdd_HHmmss"
$launchLog = Join-Path $env:TEMP ("roadtailbench_launch_carla_{0}.log" -f $stamp)

$commandPlayLines = ""
if ($CommandPlay) {
  if ([string]::IsNullOrWhiteSpace($MapName)) {
    throw "CommandPlay requires -MapName."
  }
  $commandPlayLines = @"
set ROADTAILBENCH_UE_MAP=$MapName
set ROADTAILBENCH_COMMAND_PLAY=1
set LEADERBOARD_UE_MAP=$MapName
set LEADERBOARD_COMMAND_PLAY=1
set PYTHONPATH=$repoRoot;%PYTHONPATH%
"@
}

$editorFlagLine = ""
if (-not [string]::IsNullOrWhiteSpace($EditorFlags)) {
  $editorFlagLine = $EditorFlags.Trim()
}

$cmd = @"
call "$VsDevCmd" -arch=amd64 -host_arch=amd64
cd /d "$CarlaRoot"
$commandPlayLines
make launch-only ARGS="--editor-flags $editorFlagLine" > "$launchLog" 2>&1
"@

$temp = Join-Path $env:TEMP ("roadtailbench_launch_carla_{0}.cmd" -f $stamp)
Set-Content -LiteralPath $temp -Encoding ASCII -Value $cmd

$process = Start-Process `
  -FilePath "cmd.exe" `
  -ArgumentList "/c `"$temp`"" `
  -WorkingDirectory $CarlaRoot `
  -WindowStyle $(if ($Visible) { "Normal" } else { "Hidden" }) `
  -PassThru

$mapLoadOutput = @()
if ($CommandPlay -and !$SkipMapLoad -and ![string]::IsNullOrWhiteSpace($MapName)) {
  $helper = Join-Path $repoRoot "scripts\carla_control.py"
  $mapLoadOutput += "MAP_LOAD_HELPER=$helper"
  $mapLoadOutput += "MAP_LOAD_WAIT_TIMEOUT=$WaitTimeout"
  try {
    $result = & python $helper `
      --host $HostName `
      --port $Port `
      --timeout $WaitTimeout `
      --wait `
      --map $MapName `
      --sleep-after-load $SleepAfterLoad `
      --print-world 2>&1
    $mapLoadOutput += $result
  } catch {
    $mapLoadOutput += "MAP_LOAD_ERROR=$($_.Exception.Message)"
  }
}

"MAKE_LAUNCH_MODE=VS2019_X64_NATIVE_TOOLS_CMD"
"CMD_SCRIPT=$temp"
"CMD_PID=$($process.Id)"
"LAUNCH_LOG=$launchLog"
"CARLA_ROOT=$CarlaRoot"
"VSDEVCMD=$VsDevCmd"
"EDITOR_FLAGS=$EditorFlags"
if ($CommandPlay) {
  "COMMAND_PLAY=1"
  "MAP=$MapName"
  "PYTHONPATH_ADD=$repoRoot"
  $mapLoadOutput
}
