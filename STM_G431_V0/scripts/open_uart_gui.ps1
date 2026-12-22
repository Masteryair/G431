param(
    [string]$PythonExe = ".venv/Scripts/python.exe"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $PythonExe)) {
    throw "Python executable not found: $PythonExe"
}

Push-Location "$PSScriptRoot/.."
try {
    & $PythonExe "gui/controller_gui.py"
}
finally {
    Pop-Location
}
