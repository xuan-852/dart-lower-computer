param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
Push-Location (Split-Path -Parent $PSScriptRoot)
try {
    $flags = @('-std=c99', '-Wall', '-Wextra', '-Wpedantic', '-Wconversion',
               '-Werror', '-Os', '-ITests/hal_stub', '-IApp', '-IBsp')
    $suites = [ordered]@{
        protocol = @('App/protocol.c', 'Tests/protocol_test.c')
        can_bus  = @('Bsp/can_bus.c', 'Tests/can_bus_test.c')
        firmware = @('App/firmware.c', 'App/protocol.c', 'Bsp/pwm.c', 'Tests/firmware_test.c')
    }
    foreach ($key in $suites.Keys) {
        $sources = $suites[$key]
        $exe = Join-Path ([IO.Path]::GetTempPath()) "dart_down_${key}_$([guid]::NewGuid()).exe"
        try {
            & $Compiler @flags @sources -o $exe
            if ($LASTEXITCODE -ne 0) { throw "$key compile failed" }
            & $exe
            if ($LASTEXITCODE -ne 0) { throw "$key test failed" }
        } finally {
            if (Test-Path -LiteralPath $exe) { Remove-Item -LiteralPath $exe }
        }
    }
} finally {
    Pop-Location
}
