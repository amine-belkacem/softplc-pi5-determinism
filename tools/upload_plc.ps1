<#
.SYNOPSIS
    Build an OpenPLC Editor project and upload it to the runtime on the Pi.

.DESCRIPTION
    Wraps openplc-cli (installed with OpenPLC Editor 4.4.1). The runtime
    account is asked for at the prompt and only lives in this process's
    environment: never in the repository, the command line or the history.

.EXAMPLE
    .\tools\upload_plc.ps1 -Project plc\heartbeat -PiHost 10.215.233.105 -CreateUser

.EXAMPLE
    .\tools\upload_plc.ps1 -Project plc\production -PiHost 10.215.233.105 -WithOpcUa

    -WithOpcUa also asks for the passwords of the two OPC UA accounts (viewer,
    operator) and uploads a temporary copy of the project with its OPC UA
    server (softplc_lab.opcua_server). The editor format keeps those passwords
    in clear in the project, so the copy is deleted after the upload and they
    never reach the repository; the runtime only receives their hashes.
#>
param(
    [Parameter(Mandatory)] [string] $Project,
    [Parameter(Mandatory)] [string] $PiHost,
    # Only on a fresh runtime: creates the first account with the credentials typed.
    [switch] $CreateUser,
    # Adds the OPC UA server and its two accounts (J4).
    [switch] $WithOpcUa
)

$ErrorActionPreference = 'Stop'
$cli = Join-Path $env:LOCALAPPDATA 'Programs\openplc-cli\openplc-cli.cmd'
if (-not (Test-Path $cli)) { throw "openplc-cli not found: open OpenPLC Editor 4.4.1 once to install it" }
$projectPath = Resolve-Path $Project
$repo = Split-Path -Parent $PSScriptRoot
$python = Join-Path $repo '.venv\Scripts\python.exe'

function Read-Secret([string] $prompt) {
    $secure = Read-Host $prompt -AsSecureString
    return [Runtime.InteropServices.Marshal]::PtrToStringBSTR(
        [Runtime.InteropServices.Marshal]::SecureStringToBSTR($secure))
}

# Saved accounts (tools\with_secrets.ps1 puts them in this process's
# environment); otherwise they are asked at the prompt.
$fromSaved = [bool]($env:OPENPLC_USER -and $env:OPENPLC_PASSWORD -and -not $CreateUser)
if ($fromSaved) {
    $user = $env:OPENPLC_USER
    $plain = $env:OPENPLC_PASSWORD
} else {
    $user = Read-Host 'Runtime user'
    $secure = Read-Host 'Runtime password' -AsSecureString
    $plain = [Runtime.InteropServices.Marshal]::PtrToStringBSTR(
        [Runtime.InteropServices.Marshal]::SecureStringToBSTR($secure))
}
if ($CreateUser) {
    $again = Read-Host 'Same password again' -AsSecureString
    $plain2 = [Runtime.InteropServices.Marshal]::PtrToStringBSTR(
        [Runtime.InteropServices.Marshal]::SecureStringToBSTR($again))
    if ($plain -ne $plain2) { throw 'The two passwords differ, nothing was sent' }
    $plain2 = $null
}

$tempProject = $null
if ($WithOpcUa) {
    if (-not $env:OPCUA_VIEWER_PASSWORD) {
        $env:OPCUA_VIEWER_PASSWORD = Read-Secret 'OPC UA password for "viewer" (read only)'
    }
    if (-not $env:OPCUA_OPERATOR_PASSWORD) {
        $env:OPCUA_OPERATOR_PASSWORD = Read-Secret 'OPC UA password for "operator" (the SCADA)'
    }
    $env:OPCUA_BIND = $PiHost  # 0.0.0.0 ends up on 127.0.1.1 on this Pi
    $tempProject = Join-Path $env:TEMP ("softplc_opcua_" + [guid]::NewGuid().ToString('N'))
    try {
        & $python -m softplc_lab.opcua_server $projectPath $tempProject
        if ($LASTEXITCODE -ne 0) { throw 'could not write the project copy with OPC UA users' }
    } finally {
        Remove-Item Env:OPCUA_VIEWER_PASSWORD, Env:OPCUA_OPERATOR_PASSWORD, Env:OPCUA_BIND -ErrorAction SilentlyContinue
    }
    $projectPath = $tempProject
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
    if ($tempProject -and (Test-Path $tempProject)) { Remove-Item -Recurse -Force $tempProject }
}
if ($code -ne 0) { Write-Host "ECHEC: openplc-cli upload exited with $code" -ForegroundColor Red }
exit $code
