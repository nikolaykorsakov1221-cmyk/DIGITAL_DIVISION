param(
    [ValidateSet('All', 'FormerlyBlocked')][string]$Suite = 'All',
    [ValidateRange(1, 32)][int]$Jobs = 6,
    [string]$ToolchainDirectory = (Join-Path $PSScriptRoot '../../../../tools/w64devkit'),
    [string]$GitDirectory = 'C:/Program Files/ExpressLRS Configurator/dependencies/windows_amd64/PortableGit'
)

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../..')).Path
$compilerBin = (Resolve-Path -LiteralPath (Join-Path $ToolchainDirectory 'bin')).Path
$gitUsrBin = (Resolve-Path -LiteralPath (Join-Path $GitDirectory 'usr/bin')).Path
$gitCmdBin = (Resolve-Path -LiteralPath (Join-Path $GitDirectory 'cmd')).Path
foreach ($program in @('gcc.exe', 'g++.exe', 'make.exe')) {
    if (-not (Test-Path -LiteralPath (Join-Path $compilerBin $program))) {
        throw "Missing compiler tool: $program"
    }
}

$objectDirectory = Join-Path $repoRoot 'obj/test-windows-gcc'
New-Item -ItemType Directory -Path $objectDirectory -Force | Out-Null
# The Windows PE linker uses .rdata where ELF uses .rodata.
$pgScript = [IO.File]::ReadAllText((Join-Path $PSScriptRoot 'unit/pg.ld'))
if (-not $pgScript.Contains('INSERT AFTER .rodata;')) {
    throw 'Unexpected PG linker script; review the Windows section mapping.'
}
[IO.File]::WriteAllText((Join-Path $objectDirectory 'pg-windows.ld'),
    $pgScript.Replace('INSERT AFTER .rodata;', 'INSERT AFTER .rdata;'),
    (New-Object Text.UTF8Encoding($false)))
$logFile = Join-Path $objectDirectory ($Suite.ToLowerInvariant() + '.log')
$reportFile = Join-Path $objectDirectory ($Suite.ToLowerInvariant() + '.json')
$targets = if ($Suite -eq 'All') { @('test') } else {
    @('test_bus_spi_unittest', 'test_dronecan_gnss_unittest',
      'test_dronecan_mag_unittest', 'test_dronecan_nodes_unittest', 'test_msp_reboot_unittest')
}
$makeArguments = @(
    'SHELL=sh', 'CC=gcc', 'CXX=g++',
    'OBJECT_DIR=../../obj/test-windows-gcc', 'USE_COVERAGE=',
    'LDFLAGS=-Wl,-T,../../obj/test-windows-gcc/pg-windows.ld',
    "-j$Jobs", '-k'
) + $targets

$previousPath = $env:PATH
$env:PATH = "$gitUsrBin;$gitCmdBin;$compilerBin;$previousPath"
Push-Location $PSScriptRoot
try {
    # Native compiler warnings must be captured without terminating PowerShell.
    $ErrorActionPreference = 'Continue'
    & (Join-Path $compilerBin 'make.exe') @makeArguments > $logFile 2>&1
    $result = $LASTEXITCODE
    $ErrorActionPreference = 'Stop'
    $logText = Get-Content -LiteralPath $logFile -Raw
    $passedTests = 0
    foreach ($match in [regex]::Matches($logText, '(?m)^\[  PASSED  \]\s+(\d+) tests?')) {
        $passedTests += [int]$match.Groups[1].Value
    }
    $passedPrograms = [regex]::Matches($logText, '(?m)^running test_.*: PASS').Count
    $report = [ordered]@{
        suite = $Suite
        compiler = (& (Join-Path $compilerBin 'gcc.exe') -dumpfullversion)
        platform = 'native Windows x86_64, MinGW GCC'
        make_exit_code = $result
        passed_tests = $passedTests
        passed_programs = $passedPrograms
        status = $(if ($result -eq 0) { 'PASS' } else { 'FAIL' })
        log = $logFile
        command = @('make') + $makeArguments
        completed_utc = [DateTime]::UtcNow.ToString('o')
    }
    $report | ConvertTo-Json -Depth 4 | Set-Content -LiteralPath $reportFile -Encoding UTF8
    Get-Content -LiteralPath $logFile -Tail 35
    Write-Output ($report | ConvertTo-Json -Compress)
} finally {
    Pop-Location
    $env:PATH = $previousPath
}
exit $result

