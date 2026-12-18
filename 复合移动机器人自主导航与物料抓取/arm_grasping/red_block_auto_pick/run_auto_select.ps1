param(
    [switch]$Send,
    [switch]$Show
)

$ErrorActionPreference = "Stop"
Set-Location -LiteralPath $PSScriptRoot

$argsList = @("-m", "arm_demo.auto_select")

if ($Send) {
    $argsList += "--send"
}

if ($Show) {
    $argsList += "--show"
}

& "..\.venv\Scripts\python.exe" @argsList
