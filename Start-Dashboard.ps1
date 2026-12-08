param(
    [string]$Port = 'COM8',
    [ValidateRange(1, 65535)]
    [int]$HttpPort = 8080,
    [string]$Labels,
    [switch]$Preview
)

$server = Join-Path $PSScriptRoot 'Dashboard/server.py'
$platformIoPython = Join-Path $env:USERPROFILE '.platformio/penv/Scripts/python.exe'
$pythonArgs = @()

if (Test-Path -LiteralPath $platformIoPython -PathType Leaf) {
    $python = $platformIoPython
} elseif (Get-Command py -CommandType Application -ErrorAction SilentlyContinue) {
    $python = 'py'
    $pythonArgs += '-3'
} elseif (Get-Command python -CommandType Application -ErrorAction SilentlyContinue) {
    $python = 'python'
} else {
    throw 'Python 3 is required. Install Python or use the PlatformIO Python environment.'
}

$pythonArgs += @($server, '--http-port', $HttpPort)
if (-not $Preview) { $pythonArgs += @('--port', $Port) }
if ($Labels) { $pythonArgs += @('--labels', $Labels) }

& $python @pythonArgs
exit $LASTEXITCODE
