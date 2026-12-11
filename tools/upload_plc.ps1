<#
.SYNOPSIS
    Build an OpenPLC Editor project and upload it to the runtime on the Pi.

.DESCRIPTION
    Wraps openplc-cli (installed with OpenPLC Editor 4.4.1). The runtime
    account is asked for at the prompt and only lives in this process's
    environment: never in the repository, the command line or the history.

.EXAMPLE
    .\tools\upload_plc.ps1 -Project plc\heartbeat -PiHost 10.215.233.105 -CreateUser
#>
param(
    [Parameter(Mandatory)] [string] $Project,
    [Parameter(Mandatory)] [string] $PiHost,
    # Only on a fresh runtime: creates the first account with the credentials typed.
    [switch] $CreateUser
)

$ErrorActionPreference = 'Stop'
$cli = Join-Path $env:LOCALAPPDATA 'Programs\openplc-cli\openplc-cli.cmd'
if (-not (Test-Path $cli)) { throw "openplc-cli not found: open OpenPLC Editor 4.4.1 once to install it" }
$projectPath = Resolve-Path $Project

$user = Read-Host 'Runtime user'
$secure = Read-Host 'Runtime password' -AsSecureString
$plain = [Runtime.InteropServices.Marshal]::PtrToStringBSTR(
    [Runtime.InteropServices.Marshal]::SecureStringToBSTR($secure))
if ($CreateUser) {
    $again = Read-Host 'Same password again' -AsSecureString
    $plain2 = [Runtime.InteropServices.Marshal]::PtrToStringBSTR(
        [Runtime.InteropServices.Marshal]::SecureStringToBSTR($again))
    if ($plain -ne $plain2) { throw 'The two passwords differ, nothing was sent' }
    $plain2 = $null
}

try {
    $env:OPENPLC_USER = $user
    $env:OPENPLC_PASSWORD = $plain
    $cliArgs = @('upload', $projectPath, '--target', 'OpenPLC Runtime v4', '--host', $PiHost, '--clean', '--yes', '--no-json')
    if ($CreateUser) { $cliArgs += '--create-user' }
    & $cli @cliArgs
    $code = $LASTEXITCODE
} finally {
    Remove-Item Env:OPENPLC_USER, Env:OPENPLC_PASSWORD -ErrorAction SilentlyContinue
    $plain = $null
}
if ($code -ne 0) { Write-Host "ECHEC: openplc-cli upload exited with $code" -ForegroundColor Red }
exit $code
