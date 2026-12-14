<#
.SYNOPSIS
    Run a bench command with the saved accounts in its environment only.

.DESCRIPTION
    Reads $HOME\.softplc-pi5-determinism\credentials.clixml (written by
    tools\save_credentials.ps1, encrypted for your Windows account), puts the
    passwords in this process's environment (OPENPLC_USER, OPENPLC_PASSWORD,
    OPCUA_VIEWER_PASSWORD, OPCUA_OPERATOR_PASSWORD), runs the command and
    removes them. They are never printed nor written anywhere else; the
    Python tools (softplc-fuxa-project, softplc-opcua-check,
    softplc-opcua-gateway) take them from there instead of asking.

.EXAMPLE
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\with_secrets.ps1 .venv\Scripts\python.exe -m softplc_lab.fuxa_project --address opc.tcp://172.23.213.105:4840/openplc/opcua --load http://127.0.0.1:1881
#>
$ErrorActionPreference = 'Stop'
$file = Join-Path $HOME '.softplc-pi5-determinism\credentials.clixml'
if (-not (Test-Path $file)) { throw "no saved accounts: run tools\save_credentials.ps1 first" }
if ($args.Count -lt 1) { throw "give the command to run" }

function Get-Plain($cred) { return $cred.GetNetworkCredential().Password }

$saved = Import-Clixml -Path $file
try {
    $env:OPENPLC_USER = $saved.openplc.UserName
    $env:OPENPLC_PASSWORD = Get-Plain $saved.openplc
    $env:OPCUA_VIEWER_PASSWORD = Get-Plain $saved.viewer
    $env:OPCUA_OPERATOR_PASSWORD = Get-Plain $saved.operator
    $command = $args[0]
    $rest = @()
    if ($args.Count -gt 1) { $rest = $args[1..($args.Count - 1)] }
    & $command @rest
    $code = $LASTEXITCODE
} finally {
    Remove-Item Env:OPENPLC_USER, Env:OPENPLC_PASSWORD, Env:OPCUA_VIEWER_PASSWORD, Env:OPCUA_OPERATOR_PASSWORD -ErrorAction SilentlyContinue
    $saved = $null
}
exit $code
