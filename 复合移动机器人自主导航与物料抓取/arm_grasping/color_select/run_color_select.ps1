param(
    [string]$Color,
    [switch]$Send,
    [switch]$Show
)

$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot

$argsList = @("-m", "arm_demo.color_select")

if ($Color) {
    $argsList += "--color"
    $argsList += $Color
}

if ($Send) {
    $argsList += "--send"
}

if ($Show) {
    $argsList += "--show"
}

& "..\.venv\Scripts\python.exe" @argsList
