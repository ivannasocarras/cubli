# Build, flash and monitor cubli_firmware.
#
#   .\tools\flash.ps1                   build + flash to COM4
#   .\tools\flash.ps1 -Monitor          build + flash, then open the monitor
#   .\tools\flash.ps1 -MonitorOnly      just open the monitor (no build/flash)
#   .\tools\flash.ps1 -BuildOnly        compile without touching the board
#   .\tools\flash.ps1 -Port COM7 ...    another port
#   .\tools\flash.ps1 -KillMonitors ... close stale monitors holding the port
#
# In the monitor:  Ctrl+T then Ctrl+L starts/stops a clean UTF-8 log file in the
# firmware folder (log.cubli_firmware.<timestamp>.txt).  Ctrl+]  exits.
# Do NOT pipe the monitor to a file - PowerShell writes UTF-16 and the pipe
# fights the monitor for the port. Use Ctrl+T, Ctrl+L instead.
#
# Why this exists: ESP-IDF's own export.ps1 is broken on this machine. It picks
# the venv name from whatever Python is on PATH (3.14), so it looks for
# idf5.5_py3.14_env, while the installed venv is idf5.5_py3.11_env. This calls
# the correct venv python directly and imports the tool paths from idf_tools.py.

param(
    [string]$Port = "COM4",
    [switch]$BuildOnly,
    [switch]$Monitor,
    [switch]$MonitorOnly,
    [switch]$KillMonitors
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

# A leftover monitor from an earlier run keeps the port open, and flashing then
# fails with PermissionError(13). Closing them is the documented fix.
$holders = @(Get-CimInstance Win32_Process | Where-Object {
    $_.CommandLine -match [regex]::Escape($Port) -and $_.CommandLine -match 'monitor'
})
if ($holders.Count -gt 0) {
    if ($KillMonitors) {
        foreach ($h in $holders) {
            Write-Host "closing stale monitor (pid $($h.ProcessId))"
            Stop-Process -Id $h.ProcessId -Force -ErrorAction SilentlyContinue
        }
        Start-Sleep -Milliseconds 800
    } else {
        Write-Host "NOTE: $($holders.Count) process(es) already hold $Port (a monitor from an earlier run)."
        Write-Host "      If this fails with 'Access is denied', re-run with -KillMonitors."
    }
}

(& $py "$env:IDF_PATH\tools\idf_tools.py" export --format key-value) | ForEach-Object {
    $k, $v = $_ -split '=', 2
    if ($k -eq 'PATH') { $env:PATH = $v -replace '%PATH%', $env:PATH }
    elseif ($k) { Set-Item "env:$k" $v }
}

Set-Location (Join-Path $PSScriptRoot "..")

if ($MonitorOnly) {
    & $py "$env:IDF_PATH\tools\idf.py" -p $Port monitor
    exit $LASTEXITCODE
}

if ($BuildOnly) {
    & $py "$env:IDF_PATH\tools\idf.py" build
    exit $LASTEXITCODE
}

if ($Monitor) {
    & $py "$env:IDF_PATH\tools\idf.py" -p $Port flash monitor
} else {
    & $py "$env:IDF_PATH\tools\idf.py" -p $Port flash
}
exit $LASTEXITCODE
