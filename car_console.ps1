param(
    [string]$PortName = ""
)

$Host.UI.RawUI.WindowTitle = "2024H Car Bluetooth Console"

Write-Host "==========================================" -ForegroundColor Cyan
Write-Host "   2024H 小车蓝牙无线控制台 (9600 bps)    " -ForegroundColor Cyan
Write-Host "==========================================" -ForegroundColor Cyan

$ports = [System.IO.Ports.SerialPort]::GetPortNames()
Write-Host "当前可用串口: $($ports -join ', ')" -ForegroundColor Yellow

if (-not $PortName) {
    $PortName = Read-Host "请输入蓝牙串口号 (例如 COM15 或 COM16, 直接回车默认 COM15)"
    if ([string]::IsNullOrWhiteSpace($PortName)) { $PortName = "COM15" }
}
$PortName = $PortName.Trim().ToUpper()

$serial = New-Object System.IO.Ports.SerialPort $PortName, 9600, ([System.IO.Ports.Parity]::None), 8, ([System.IO.Ports.StopBits]::One)
$serial.ReadTimeout = 50
$serial.WriteTimeout = 500
$serial.NewLine = "`r`n"

try {
    Write-Host "正在连接 $PortName ..." -ForegroundColor Yellow
    $serial.Open()
    Write-Host "连接成功! 蓝牙模块指示灯应已变成慢闪/常亮。" -ForegroundColor Green
} catch {
    Write-Host "打开 $PortName 失败: $($_.Exception.Message)" -ForegroundColor Red
    Write-Host "提示: 如果刚才选的是 COM15, 请重新打开并改试 COM16!" -ForegroundColor Yellow
    Read-Host "按回车退出"
    exit 1
}

Write-Host ""
Write-Host "快捷指令说明 (输入后按回车发送):" -ForegroundColor Cyan
Write-Host "  G        -> 发车 (Go)"
Write-Host "  T        -> 急停 (Stop)"
Write-Host "  M6;      -> 切换模式 (M1;~M6;)"
Write-Host "  P8.5;    -> 改循迹 Kp = 8.5"
Write-Host "  D3.0;    -> 改循迹 Kd = 3.0"
Write-Host "  S20;     -> 改速度 = 20"
Write-Host "  A100;    -> 改 AB 距离 = 100cm"
Write-Host "  B80;     -> 改 BC 距离 = 80cm"
Write-Host "  Q        -> 退出控制台"
Write-Host "------------------------------------------" -ForegroundColor DarkGray

$inputBuf = ""
Write-Host -NoNewline "> "

try {
    while ($true) {
        # 1. 非阻塞读取小车发来的数据
        while ($serial.BytesToRead -gt 0) {
            $rx = $serial.ReadExisting()
            if ($rx) {
                Write-Host "`r[Car] $rx" -ForegroundColor Green
                Write-Host -NoNewline "> $inputBuf"
            }
        }

        # 2. 非阻塞读取键盘输入
        while ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true)
            if ($key.Key -eq [ConsoleKey]::Enter) {
                Write-Host ""
                $cmd = $inputBuf.Trim()
                $inputBuf = ""
                if ($cmd -eq "Q" -or $cmd -eq "q") {
                    throw "UserQuit"
                }
                if ($cmd.Length -gt 0) {
                    $serial.Write($cmd)
                    Write-Host "[Sent] $cmd" -ForegroundColor DarkCyan
                }
                Write-Host -NoNewline "> "
            }
            elseif ($key.Key -eq [ConsoleKey]::Backspace) {
                if ($inputBuf.Length -gt 0) {
                    $inputBuf = $inputBuf.Substring(0, $inputBuf.Length - 1)
                    Write-Host -NoNewline "`b `b"
                }
            }
            elseif ($key.KeyChar -ne "`0") {
                $inputBuf += $key.KeyChar
                Write-Host -NoNewline $key.KeyChar
            }
        }

        Start-Sleep -Milliseconds 20
    }
} catch {
    if ($_.Exception.Message -ne "UserQuit") {
        Write-Host "`n连接中断: $($_.Exception.Message)" -ForegroundColor Red
    }
} finally {
    if ($serial.IsOpen) { $serial.Close() }
    Write-Host "`n串口已关闭。" -ForegroundColor Yellow
}
