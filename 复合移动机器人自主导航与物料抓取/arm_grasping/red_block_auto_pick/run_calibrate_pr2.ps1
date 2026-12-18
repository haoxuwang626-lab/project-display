param(
    [switch]$Show
)

$ErrorActionPreference = "Stop"

$testRoot = $PSScriptRoot
$root = Split-Path -Parent $testRoot
Set-Location -LiteralPath $root

$argsList = @(
    "-m", "arm_demo.calibrate_point",
    "--name", "pr2",
    "--approach", "0=1100,1=1200,2=2100,3=1650,4=2000",
    "--lower", "0=1100,1=1200,2=2100,3=1650,4=2000",
    "--verified",
    "--source", "hp60c-sdk",
    "--calibration", ".\test1\calibration_points.json",
    "--color-config", ".\test1\color_thresholds.json",
    "--save-debug", ".\test1\camera_captures\calibration_pr2.jpg"
)

& ".\.venv\Scripts\python.exe" @argsList

if ($Show) {
    Start-Process -FilePath ".\test1\camera_captures\calibration_pr2.jpg"
}
