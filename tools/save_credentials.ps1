<#
.SYNOPSIS
    Save the bench accounts once, encrypted for your Windows account only.

.DESCRIPTION
    Asks for the OpenPLC runtime account and the two OPC UA passwords
    (viewer, operator) and writes them to
    $HOME\.softplc-pi5-determinism\credentials.clixml with Export-Clixml:
    the passwords are SecureStrings, encrypted with Windows DPAPI for the
    current user on this PC. Nobody else, and no other PC, can read them.
    The file is outside the repository.

    tools\upload_plc.ps1 -UseSaved and tools\with_secrets.ps1 read it, so
    nothing has to be typed at each upload or SCADA load.

    Run it again to change a password. To forget everything, delete the file.

.EXAMPLE
    powershell -NoProfile -ExecutionPolicy Bypass -File tools\save_credentials.ps1
#>
$ErrorActionPreference = 'Stop'
$dir = Join-Path $HOME '.softplc-pi5-determinism'
$file = Join-Path $dir 'credentials.clixml'
New-Item -ItemType Directory -Force $dir | Out-Null

function Read-Twice([string] $prompt) {
    $a = Read-Host $prompt -AsSecureString
    $b = Read-Host "$prompt (again)" -AsSecureString
    $pa = [Runtime.InteropServices.Marshal]::PtrToStringBSTR([Runtime.InteropServices.Marshal]::SecureStringToBSTR($a))
    $pb = [Runtime.InteropServices.Marshal]::PtrToStringBSTR([Runtime.InteropServices.Marshal]::SecureStringToBSTR($b))
    if ($pa -ne $pb) { throw "the two entries differ, nothing was saved" }
    if (-not $pa) { throw "empty password, nothing was saved" }
    return $a
}

$user = Read-Host 'OpenPLC runtime user'
$openplc = Read-Twice 'OpenPLC runtime password'
$viewer = Read-Twice 'OPC UA password for "viewer"'
$operator = Read-Twice 'OPC UA password for "operator"'

@{
    openplc  = New-Object System.Management.Automation.PSCredential($user, $openplc)
    viewer   = New-Object System.Management.Automation.PSCredential('viewer', $viewer)
    operator = New-Object System.Management.Automation.PSCredential('operator', $operator)
} | Export-Clixml -Path $file

Write-Host "Saved to $file (encrypted for $env:USERNAME on $env:COMPUTERNAME)"
