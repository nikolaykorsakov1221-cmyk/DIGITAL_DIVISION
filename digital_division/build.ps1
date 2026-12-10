param(
    [ValidatePattern('^[A-Z0-9_]+$')][string]$Board = 'SPEDIXF405',
    [ValidateSet('Plan', 'Build', 'Checks', 'Test')][string]$Action = 'Plan',
    [ValidateRange(1, 32)][int]$Jobs = 6,
    [string]$ToolsFile = (Join-Path $PSScriptRoot 'local-tools.json')
)

$ErrorActionPreference = 'Stop'
$repoRoot = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$manifest = Get-Content -LiteralPath (Join-Path $PSScriptRoot "boards/$Board.json") -Raw | ConvertFrom-Json
$toolPaths = Get-Content -LiteralPath $ToolsFile -Raw | ConvertFrom-Json
if ($manifest.board -ne $Board -or $manifest.config -notmatch '^[A-Z0-9_]+$') {
    throw 'Invalid board manifest'
}
if (-not (Test-Path -LiteralPath (Join-Path $repoRoot $manifest.config_header))) {
    throw 'Missing board config. Initialize the pinned src/config submodule first.'
}
function Resolve-ToolDirectory([string]$Value) {
    if (-not [IO.Path]::IsPathRooted($Value)) { $Value = Join-Path $repoRoot $Value }
    return (Resolve-Path -LiteralPath $Value).Path
}
$gitRoot = Resolve-ToolDirectory $toolPaths.git_root
$hostRoot = Resolve-ToolDirectory $toolPaths.host_toolchain
$armRoot = Resolve-ToolDirectory $toolPaths.arm_toolchain
$pythonRoot = Resolve-ToolDirectory $toolPaths.python_root
$make = Join-Path $hostRoot 'bin/make.exe'
foreach ($program in @($make, (Join-Path $gitRoot 'cmd/git.exe'),
    (Join-Path $hostRoot 'bin/gcc.exe'), (Join-Path $hostRoot 'bin/g++.exe'),
    (Join-Path $armRoot 'bin/arm-none-eabi-gcc.exe'), (Join-Path $pythonRoot 'python.exe'))) {
    if (-not (Test-Path -LiteralPath $program)) { throw "Missing tool: $program" }
}
$makeArguments = @('SHELL=sh', "CONFIG=$($manifest.config)",
    ('ARM_SDK_PREFIX=' + ($armRoot.Replace('\', '/') + '/bin/arm-none-eabi-')),
    ('EXTRA_FLAGS=' + (@($manifest.extra_flags) -join ' ')),
    'FC_VERSION_PATCH_LEVEL=1', "FORKNAME=$($manifest.fork_name)", "-j$Jobs")
if ($Action -eq 'Plan') {
    [ordered]@{ board = $Board; config_header = $manifest.config_header;
        make = $make; build_arguments = $makeArguments + @('-ovalidate-deps', 'hex') } |
        ConvertTo-Json -Depth 4
    exit 0
}
$previousPath = $env:PATH
$previousPython = $env:PYTHON
$env:PATH = "$gitRoot/usr/bin;$gitRoot/cmd;$hostRoot/bin;$armRoot/bin;$pythonRoot;$previousPath"
$env:PYTHON = Join-Path $pythonRoot 'python.exe'
Push-Location $repoRoot
try {
    if ($Action -eq 'Test') {
        & (Join-Path $repoRoot 'src/test/run-windows-tests.ps1') -Jobs $Jobs -ToolchainDirectory $hostRoot -GitDirectory $gitRoot
        $result = $LASTEXITCODE
    } else {
        if ($Action -eq 'Build') {
            # Avoid the Windows command length limit in upstream validate-deps.
            # Required pinned submodules must be initialized before this call.
            $makeArguments += @('-ovalidate-deps', 'hex')
        } else {
            $makeArguments += @('checks')
        }
        $logDirectory = Join-Path $repoRoot 'build/digital_division'
        New-Item -ItemType Directory -Path $logDirectory -Force | Out-Null
        $logFile = Join-Path $logDirectory "$Board-$($Action.ToLowerInvariant()).log"
        $ErrorActionPreference = 'Continue'
        & $make @makeArguments > $logFile 2>&1
        $result = $LASTEXITCODE
        $ErrorActionPreference = 'Stop'
        Get-Content -LiteralPath $logFile -Tail 35
        Write-Output "Log: $logFile"
    }
} finally {
    Pop-Location
    $env:PATH = $previousPath
    $env:PYTHON = $previousPython
}
exit $result
