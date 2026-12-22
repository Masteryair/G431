param(
    [string]$ElfPath = "build/Debug/STM_G431_V0.elf"
)

$ErrorActionPreference = "Stop"

if (-not (Test-Path $ElfPath)) {
    throw "ELF not found: $ElfPath"
}

$stmProg = Get-Command "STM32_Programmer_CLI.exe" -ErrorAction SilentlyContinue
if (-not $stmProg) {
    throw "STM32_Programmer_CLI.exe not found in PATH. Install STM32CubeProgrammer and add it to PATH."
}

Write-Host "Flashing $ElfPath ..."
& $stmProg.Source -c port=SWD mode=UR -w $ElfPath -v -rst

Write-Host "Flash completed."
