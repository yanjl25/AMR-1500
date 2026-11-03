param(
    [Parameter(Mandatory=$true)][string]$Draft,
    [Parameter(Mandatory=$true)][string]$InstalledDraft,
    [Parameter(Mandatory=$true)][string]$Rescue,
    [Parameter(Mandatory=$true)][string]$Out,
    [switch]$Execute,
    [switch]$CompleteStartup
)
$ErrorActionPreference = 'Stop'
$otaArgs = @((Join-Path $PSScriptRoot 'ota_flash.py'), '--draft', $Draft,
    '--installed-draft', $InstalledDraft, '--rescue', $Rescue, '--out', $Out)
if ($Execute) { $otaArgs += '--execute' }
if ($CompleteStartup) { $otaArgs += '--complete-startup' }
& python @otaArgs
if ($LASTEXITCODE -ne 0) { throw "OTA maintenance stopped; inspect $Out. Do not retry blindly." }
