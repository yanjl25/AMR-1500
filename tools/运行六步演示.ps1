param(
    [string]$RunId,
    [uint32]$FirstActionId = 0
)
$ErrorActionPreference = 'Stop'
# 此入口保留0.3.0历史Action演示；amr_function_demo.py会在新版SDK下明确退出，
# 不会创建旧运动Publisher。0.4.0请使用配套rk3576/debug只读接机与正式速度Topic。

$repoRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if ([string]::IsNullOrWhiteSpace($RunId)) {
    $RunId = (Get-Date -Format 'yyyyMMdd_HHmmss') + '_' + [Guid]::NewGuid().ToString('N').Substring(0, 6)
}
if ($RunId -notmatch '^[A-Za-z0-9_-]{1,40}$') {
    throw 'RunId只能包含字母、数字、下划线和连字符，长度1至40位。'
}
if ($FirstActionId -eq 0) {
    # Firmware accepts monotonically increasing uint32 business IDs. Unix seconds
    # remain below INT32_MAX until 2038 and advance between completed demo runs.
    $FirstActionId = [uint32][DateTimeOffset]::UtcNow.ToUnixTimeSeconds()
}
if ($FirstActionId -eq 0 -or $FirstActionId -ge 4294967279) {
    throw 'FirstActionId必须在1至4294967278之间。'
}

$datePart = Get-Date -Format 'yyyyMMdd'
$outRelative = "docs/demo-captures/$datePart/demo-$RunId"
$outDirectory = Join-Path $repoRoot ($outRelative -replace '/', '\')
if (Test-Path -LiteralPath $outDirectory) {
    throw "本轮证据目录已存在，为保护旧记录不会覆盖：$outDirectory。请使用新的RunId。"
}
New-Item -ItemType Directory -Path $outDirectory | Out-Null
$transcript = Join-Path $outDirectory 'console-transcript.txt'

Write-Host "演示编号：$RunId"
Write-Host "首个动作编号：$FirstActionId（本轮连续使用6个编号）"
Write-Host "结果目录：$outDirectory"
Write-Host '本程序要求空载、车轮落地、充电器断开、行驶路线和机构全周无遮挡，并确保人员可随时按急停。'
Write-Host '确认现场满足要求后，看到 START 提示再输入 START；其他输入将退出。'
Start-Transcript -LiteralPath $transcript | Out-Null
try {
    & wsl.exe --distribution Ubuntu --user root -- bash '/mnt/e/200 project/45 AMR/firmware/tools/run_function_demo.sh' $RunId $outRelative $FirstActionId
    $demoExitCode = $LASTEXITCODE
} finally {
    Stop-Transcript | Out-Null
}
Write-Host "演示退出码：$demoExitCode"
Write-Host "结果目录：$outDirectory"
exit $demoExitCode
