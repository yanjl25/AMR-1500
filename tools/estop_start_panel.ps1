param(
    [Parameter(Mandatory=$true)][string]$ReadyFile,
    [Parameter(Mandatory=$true)][string]$StartFile,
    [ValidateSet('Emergency','AgentDrop','Direction','TTL','LiftJog','LiftReturnUpper','LiftLowerHome','LiftLowerRepeat','LiftActionHome','LiftActionPosition','LiftActionCancel','LiftExtended','RotateHome','RotatePositions','RotateWork70','RotateWork100','RotateEmergency','RotateAgentDrop','RKIntegration')][string]$Scenario = 'Emergency',
    [ValidateSet('forward','reverse','ccw','cw','arc_ccw','arc_cw')][string]$DirectionCase = 'reverse',
    [ValidateSet(1,3)][int]$PulseSeconds = 1
)
$ErrorActionPreference = 'Stop'
# Interactive bench start panel. It writes only a nonce-bound start request;
# it never sends motor commands, restarts the MCU or clears safety latches.
Add-Type -AssemblyName System.Windows.Forms
Add-Type -AssemblyName System.Drawing
$form = New-Object System.Windows.Forms.Form
$form.Text = '架空轮急停测试：本地倒计时开始'
$form.Size = New-Object System.Drawing.Size(620,330)
$form.StartPosition = 'CenterScreen'
$form.TopMost = $true
$description = New-Object System.Windows.Forms.Label
$description.Location = New-Object System.Drawing.Point(20,20)
$description.Size = New-Object System.Drawing.Size(570,85)
$description.Text = "车轮须架空，急停就近可操作。`r`n速度50mm/s，最多8秒；看到转动约1秒后按住急停。`r`n点击开始后有5秒倒计时，保持到聊天通知释放。`r`n关闭窗口不代替急停；运动时请按物理急停。"
$script:afterStartText = '开始信号已发送，等待运动；看到转动后按住急停。'
if ($Scenario -eq 'RKIntegration') {
    $form.Text = '统一RK联调：架空精简接机检查'
    $description.Text = "车轮架空、托盘空载、充电器断开；全行程和防撞无遮挡，急停可操作。`r`n组合速度50mm/s、50mrad/s最多1秒后STOP；两轴HOME，顶升10→0mm，旋转90→0°。`r`n点击后倒计时5秒，一次顺序完成，不自动重试。`r`n异常立即按物理急停；关闭窗口不能停车。"
    $script:afterStartText = '精简接机检查已启动；请观察各轴顺序动作和停车，异常立即按急停。'
}
if ($Scenario -eq 'RotateHome') {
    $form.Text = '旋转中心回零：首次上电自动找零'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n点击后倒计时5秒，再连接Agent并自动找零：最多5°/s、120秒，结束保持5秒。`r`n磁铁区内起步先顺时针退出，再逆时针扫描两边沿并返回中心；不重复启动。`r`n车轮和顶升静止；异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '首次Agent连接已启动；请观察找零和停车，异常立即按急停。'
}
if ($Scenario -eq 'RotatePositions') {
    $form.Text = '旋转常用角度：空载30°/s分组验证'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n最高30°/s：+90→0→−90→0→+180→0→−180→0；正为俯视逆时针，0°走最短路径。`r`n点击倒计时5秒；每段停稳再继续，组末保持5秒，不自动重试。`r`n车轮和顶升不下发动作；异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '角度组已启动；观察正负方向、90/180°位置和停车，异常立即按急停。'
}
if ($Scenario -eq 'RotateWork70','RotateEmergency') {
    $form.Text = '旋转作业速度：空载70°/s定位与取消'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n70°/s：+180→0→−180→0；再向+180途中约45°自动Cancel，停稳5秒后回0。`r`n点击倒计时5秒，每段停稳再继续，末尾保持5秒，不自动重试。`r`n车轮和顶升不下发动作；异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '70°/s组已启动；观察方向、停车、取消及返回0°，异常立即按急停。'
}
if ($Scenario -eq 'RotateWork100') {
    $form.Text = '旋转速度上限：空载100°/s四段定位'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n最高100°/s：+180→0→−180→0；各段停稳后继续，组末保持5秒。`r`n点击后倒计时5秒；记录实际高速段和终点误差，不自动重试。`r`n车轮和顶升不下发动作；异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '100°/s四段定位已开始；观察方向与停稳，异常立即按急停。'
}
if ($Scenario -eq 'RotateEmergency') {
    $form.Text = '旋转运动急停：30°/s'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n逆时针30°/s，看到【现在按急停】和提示音时按下并保持；未按时最多8秒取消。`r`n点击后倒计时5秒；车轮和顶升不下发动作，不自动重试。`r`n异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '正在起步；看到【现在按急停】后按住按钮。'
    $script:cueShown = $false
}
if ($Scenario -eq 'RotateAgentDrop') {
    $form.Text = '旋转Agent失联：30°/s停车及重连只读验证'
    $description.Text = "托盘空载、车轮架空、充电器断开；旋转全周及防撞无遮挡，急停可操作。`r`n点击倒计时5秒；逆时针30°/s，观察到转动约1秒后自动终止Agent。`r`n正常只观察停车；随后重连15秒仅订阅，不恢复旧动作，不自动重试。`r`n车轮和顶升不下发动作；异常立即按急停，关闭窗口不能停车。"
    $script:afterStartText = '正在验证失联停车；请观察旋转停稳及重连不再运动。'
}
if ($Scenario -eq 'LiftJog') {
    $form.Text = '顶升短程测试：向下微动'
    $description.Text = "托盘空载，下方至少5mm无障碍空间；人员远离夹点，急停可操作。`r`n向下约1mm/s，最长2秒，随后零速采集5秒；车轮和旋转保持静止。`r`n点击后倒计时5秒，请观察托盘方向、停下后有无下滑。`r`n异常立即按急停，关闭窗口不能代替急停。"
    $script:afterStartText = '开始信号已发送；请观察向下微动、停车及保持。'
}
if ($Scenario -eq 'LiftReturnUpper') {
    $form.Text = '顶升短程测试：向上返回上限位'
    $description.Text = "托盘空载，上方空间无遮挡，人员远离夹点，急停可操作。`r`n向上约0.5mm/s，最长5秒或3mm；上限位触发即停车，再采集5秒。`r`n点击后倒计时5秒；请观察向上、触发停车及有无下滑。`r`n车轮和旋转保持静止；异常立即按急停，关闭窗口不能停车。"
    $script:afterStartText = '开始信号已发送；请观察返回上限位及停车保持。'
}
if ($Scenario -eq 'LiftLowerHome') {
    $form.Text = '顶升回零实验：下限位寻边与细寻'
    $description.Text = "托盘空载，全行程无遮挡，人员远离夹点，急停可操作。`r`n约1mm/s下行寻下限位，再退出、细寻约0.5mm/s；全程最多120秒。`r`n点击后倒计时5秒，正常会在下端上下小幅移动后停稳保持。`r`n车轮和旋转保持静止；异常立即按急停，关闭窗口不能停车。"
    $script:afterStartText = '回零实验已开始；观察下行、退出/细寻及停车保持。'
}
if ($Scenario -eq 'LiftLowerRepeat') {
    $form.Text = '顶升重复细寻：下限位3次'
    $description.Text = "托盘空载，下端附近上下空间无遮挡，急停可操作。`r`n约0.5mm/s退出并细寻下限位，固定3次，每次停车保持5秒。`r`n点击后倒计时5秒；全程最多60秒，失败不重试。`r`n车轮和旋转静止；异常立即按急停，关闭窗口不能停车。"
    $script:afterStartText = '重复细寻开始；请观察3次小幅退出/下寻及停车保持。'
}
if ($Scenario -in @('LiftActionHome','LiftActionPosition','LiftActionCancel')) {
    $names = @{LiftActionHome='下端回零';LiftActionPosition='短程定位';LiftActionCancel='移动中取消'}
    $form.Text = '顶升标准Action：' + $names[$Scenario]
    $description.Text = "托盘空载，车轮架空，附近上下空间及防撞无遮挡，急停可操作。`r`n标准Lift Action，速度最多0.5mm/s，定位范围0..5mm；单次目标，不重试。`r`n点击后倒计时5秒；请观察顶升、停车及有无下滑。`r`n车轮和旋转静止；异常立即按急停，关闭窗口不能停车。"
    $script:afterStartText = '标准Action已开始；请观察顶升及停车保持。'
}
if ($Scenario -eq 'LiftExtended') {
    $form.Text = '顶升扩大行程：空载分组验证'
    $description.Text = "托盘空载、车轮架空、充电器断开；全行程及防撞无遮挡，急停可操作。`r`n范围0..65mm；本窗口只执行预检显示的一组，速度档不会自动提高。`r`n点击后倒计时5秒；正常会连续执行已列明目标，每段停车后才继续。`r`n异常立即按物理急停，关闭窗口不能停车。"
    $script:afterStartText = '本组已启动；请观察顶升方向、停车及异响。'
}
if ($Scenario -eq 'AgentDrop') {
    $form.Text = '架空轮Agent掉线测试：本地倒计时开始'
    $description.Text = "车轮须架空，急停就近可操作。`r`n速度50mm/s，最多1秒短脉冲，随后自动终止Agent。`r`n点击后5秒倒计时；正常情况下只观察停车，无需主动按急停。`r`n异常立即按物理急停；关闭窗口不能停车。"
    $script:afterStartText = '开始信号已发送；短脉冲后自动掉线，请观察停车。'
}
if ($Scenario -eq 'Direction') {
    $names = @{forward='前进';reverse='倒车';ccw='左转（俯视逆时针）';cw='右转（俯视顺时针）';arc_ccw='左圆弧前进';arc_cw='右圆弧前进'}
    $directions = @{forward='两轮均向前';reverse='两轮均向后（下缘向车头）';ccw='左轮向后、右轮向前';cw='左轮向前、右轮向后';arc_ccw='两轮向前，右轮较快（约30/70mm/s）';arc_cw='两轮向前，左轮较快（约70/30mm/s）'}
    $form.Text = '架空轮方向测试：' + $names[$DirectionCase]
    $description.Text = "车轮须架空，急停就近可操作。`r`n本轮：$($names[$DirectionCase])，最多$PulseSeconds 秒，随后主动STOP。`r`n观察：$($directions[$DirectionCase])；点击后5秒倒计时。`r`n异常立即按物理急停；关闭窗口不能停车。"
    $script:afterStartText = '开始信号已发送；请观察轮子方向，异常立即按急停。'
}
if ($Scenario -eq 'TTL') {
    $form.Text = '架空轮TTL停车时序：本地倒计时开始'
    $description.Text = "车轮须架空、防撞无遮挡，急停就近可操作。`r`n前进50mm/s，最多1秒刷新，随后停止刷新等待TTL停车。`r`n点击后5秒倒计时；正常流程不发STOP，请观察停转。`r`n异常立即按物理急停；关闭窗口不能停车。"
    $script:afterStartText = '开始信号已发送；短脉冲后停止刷新，请观察TTL停车。'
}
$label = New-Object System.Windows.Forms.Label
$label.Location = New-Object System.Drawing.Point(20,110)
$label.Size = New-Object System.Drawing.Size(570,75)
$label.Font = New-Object System.Drawing.Font('Microsoft YaHei',14)
$label.Text = '等待只读预检就绪，尚未开始运动。'
$button = New-Object System.Windows.Forms.Button
$button.Location = New-Object System.Drawing.Point(20,200)
$button.Size = New-Object System.Drawing.Size(350,60)
$button.Text = '我已站在急停旁，开始5秒倒计时'
$button.Enabled = $false
$cancel = New-Object System.Windows.Forms.Button
$cancel.Location = New-Object System.Drawing.Point(390,200)
$cancel.Size = New-Object System.Drawing.Size(180,60)
$cancel.Text = '关闭窗口'
$form.Controls.AddRange(@($description,$label,$button,$cancel))
$script:countdownUntil = $null
$script:requestSent = $false
$script:currentToken = $null
$script:latestState = $null
$timer = New-Object System.Windows.Forms.Timer
$timer.Interval = 200
$button.Add_Click({
    if ($script:latestState -ne 'ready' -or -not $script:currentToken) { return }
    $script:countdownUntil = (Get-Date).AddSeconds(5)
    $button.Enabled = $false
})
$cancel.Add_Click({ $form.Close() })
$timer.Add_Tick({
    try {
        if (-not (Test-Path -LiteralPath $ReadyFile)) { return }
        $file = Get-Item -LiteralPath $ReadyFile
        # Allow the controller's atomic replacement while this window reads.
        $gateStream = [System.IO.File]::Open($ReadyFile, [System.IO.FileMode]::Open,
            [System.IO.FileAccess]::Read, ([System.IO.FileShare]::ReadWrite -bor [System.IO.FileShare]::Delete))
        $gateReader = New-Object System.IO.StreamReader($gateStream, [System.Text.Encoding]::UTF8)
        try { $state = $gateReader.ReadToEnd() | ConvertFrom-Json }
        finally { $gateReader.Dispose() }
        if ($state.token -and $state.token -ne $script:currentToken) {
            $script:requestSent = $false
            $script:countdownUntil = $null
        }
        $script:latestState = $state.state
        $script:currentToken = $state.token
        if ($state.state -eq 'ready') {
            if (((Get-Date) - $file.LastWriteTime).TotalSeconds -gt 2) {
                $button.Enabled = $false
                $script:countdownUntil = $null
                $label.Text = '预检进程未更新，不能开始。'
                return
            }
            if ($script:countdownUntil) {
                $seconds = [Math]::Ceiling(($script:countdownUntil - (Get-Date)).TotalSeconds)
                if ($seconds -gt 0) { $label.Text = "还有 $seconds 秒开始，请准备按急停。"; return }
                if (Test-Path -LiteralPath $StartFile) { throw '开始文件已存在，请停止此轮核对。' }
                $request = @{token=$script:currentToken;action='start'} | ConvertTo-Json -Compress
                $temporary = $StartFile + '.tmp'
                [System.IO.File]::WriteAllText($temporary,$request,(New-Object System.Text.UTF8Encoding($false)))
                Move-Item -LiteralPath $temporary -Destination $StartFile
                $script:requestSent = $true
                $script:countdownUntil = $null
                $label.Text = $script:afterStartText
                return
            }
            $button.Enabled = -not $script:requestSent
            if (-not $script:requestSent) { $label.Text = if ($Scenario -eq 'LiftExtended') { '本组：' + $state.detail } else { '已就绪：站到急停旁，再点击开始。' } }
        } else {
            $button.Enabled = $false
            $script:countdownUntil = $null
            if ($Scenario -eq 'RotateEmergency' -and $state.state -eq 'estop_cue' -and -not $script:cueShown) {
                [System.Media.SystemSounds]::Exclamation.Play()
                $script:cueShown = $true
            }
            $label.Text = $state.detail
        }
    } catch {
        $button.Enabled = $false
        $script:countdownUntil = $null
        $label.Text = '状态读取异常，不能开始：' + $_.Exception.Message
    }
})
$form.Add_Shown({ $timer.Start(); $form.Activate() })
$form.Add_FormClosed({ $timer.Stop(); $timer.Dispose() })
[void]$form.ShowDialog()
$form.Dispose()
