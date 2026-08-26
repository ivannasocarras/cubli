# Build and flash cubli_firmware.
#
#   .\tools\flash.ps1              build + flash to COM4
#   .\tools\flash.ps1 -Port COM7   another port
#   .\tools\flash.ps1 -BuildOnly   compile without touching the board
#
# Why this exists: ESP-IDF's own export.ps1 is broken on this machine. It picks
# the venv name from whatever Python is on PATH (3.14), so it looks for
# idf5.5_py3.14_env, while the installed venv is idf5.5_py3.11_env. This calls
# the correct venv python directly and imports the tool paths from idf_tools.py.

param(
    [string]$Port = "COM4",
    [switch]$BuildOnly
)

# NOT "Stop": idf_tools.py writes a harmless warning to stderr about a missing
# idf_version.txt, and PowerShell 5.1 wraps any native-command stderr line in a
# NativeCommandError - which "Stop" then treats as fatal. Check exit codes
# explicitly instead.
$ErrorActionPreference = "Continue"

$env:IDF_PATH = "$env:USERPROFILE\esp\esp-idf"
$env:IDF_TOOLS_PATH = "$env:USERPROFILE\esp\tools\.espressif"
$py = "$env:IDF_TOOLS_PATH\python_env\idf5.5_py3.11_env\Scripts\python.exe"

if (-not (Test-Path $py)) {
    Write-Host "venv python not found at $py - check the ESP-IDF install"
    exit 1
}

(& $py "$env:IDF_PATH\tools\idf_tools.py" export --format key-value) | ForEach-Object {
    $k, $v = $_ -split '=', 2
    if ($k -eq 'PATH') { $env:PATH = $v -replace '%PATH%', $env:PATH }
    elseif ($k) { Set-Item "env:$k" $v }
}

Set-Location (Join-Path $PSScriptRoot "..")

if ($BuildOnly) {
    & $py "$env:IDF_PATH\tools\idf.py" build
} else {
    & $py "$env:IDF_PATH\tools\idf.py" -p $Port flash
}
