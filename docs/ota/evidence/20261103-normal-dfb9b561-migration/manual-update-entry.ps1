param(
    [Parameter(Mandatory=$true)][string]$Draft,
    [string]$InstalledDraft = (Join-Path $PSScriptRoot '迁移草稿'),
    [string]$Rescue = (Join-Path $PSScriptRoot '../../backups/OTA迁移前/2026-11-03-normal-dfb9b561/救援封存包'),
    [switch]$Execute
)
$ErrorActionPreference = 'Stop'
$otaOut = Join-Path $PSScriptRoot ('记录/手动更新-' + (Get-Date -Format 'yyyyMMdd-HHmmss-fff'))
& (Join-Path $PSScriptRoot '工具脚本/tools/flash_ota.ps1') -Draft $Draft -InstalledDraft $InstalledDraft -Rescue $Rescue -Out $otaOut -Execute:$Execute
