<#
.SYNOPSIS
  安装 PEAK PCAN 驱动（CAN 设备驱动 + PCAN-Basic API），供夹爪 X 轴 pcan:51 使用。

.DESCRIPTION
  本仓库不随包分发 PCANBasic.dll，程序运行时按 "exe 目录 -> System32" 的顺序加载它。
  因此小车端必须先安装 PEAK 驱动（内核 pcan_usb.sys + 用户态 PCANBasic.dll）。

  脚本做四件事：
    1. 检测 C:\Windows\System32\PCANBasic.dll 与 drivers\pcan_usb.sys 是否已存在；
    2. 未安装时，用 PEAK 官方安装器静默安装（只装 CAN 设备驱动 + PCAN-Basic API）；
    3. 可选 -CopyDll：把 64 位 PCANBasic.dll 复制到 app\ 兜底（默认不复制，
       避免 app 内旧 DLL 盖住系统里随驱动更新的新版本）；
    4. 校验结果并写日志 install_pcan.log。

  安装器放置位置（任选其一）：
    <脚本目录>\drivers\pcan\*.exe
    <脚本目录>\app\drivers\pcan\*.exe
  也可用 -Setup 显式指定。

.PARAMETER Setup
  PEAK 官方安装器路径，例如 PEAK-Drivers_4.2.1.exe。

.PARAMETER CheckOnly
  只检测不安装，用于现场排查。

.PARAMETER CopyDll
  安装后把 64 位 PCANBasic.dll 复制到 app\，作为系统 DLL 缺失时的兜底。

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File install_pcan.ps1 -CheckOnly

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File install_pcan.ps1
#>
[CmdletBinding()]
param(
    [string]$Setup,
    [switch]$CheckOnly,
    [switch]$CopyDll
)

$ErrorActionPreference = 'Stop'
$script:LogPath = Join-Path $PSScriptRoot 'install_pcan.log'

function Write-Log {
    param([string]$Message)
    $line = '[{0}] {1}' -f (Get-Date -Format 'yyyy-MM-dd HH:mm:ss'), $Message
    Write-Host $line
    try { Add-Content -LiteralPath $script:LogPath -Value $line -Encoding utf8 } catch { }
}

# 32 位 PowerShell 访问 System32 会被 WOW64 重定向到 SysWOW64，用 Sysnative 绕过。
function Get-SystemDirectory {
    if ([Environment]::Is64BitProcess) { Join-Path $env:SystemRoot 'System32' }
    else { Join-Path $env:SystemRoot 'Sysnative' }
}

function Get-DllPath {
    $dir = Get-SystemDirectory
    $native = Join-Path $dir 'PCANBasic.dll'
    if (Test-Path -LiteralPath $native) { return $native }
    # 兜底：从 32 位进程看 Sysnative 不存在时，仍按 System32 试一次。
    $plain = Join-Path $env:SystemRoot 'System32\PCANBasic.dll'
    if (Test-Path -LiteralPath $plain) { return $plain }
    return $native
}

function Test-IsAdmin {
    $identity = [Security.Principal.WindowsIdentity]::GetCurrent()
    $principal = New-Object Security.Principal.WindowsPrincipal($identity)
    return $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)
}

function Test-Pe64 {
    param([string]$Path)
    try {
        $stream = [IO.File]::OpenRead($Path)
        try {
            if ($stream.Length -lt 0x40) { return $false }
            $reader = New-Object IO.BinaryReader($stream)
            $stream.Position = 0x3C
            $peOffset = $reader.ReadInt32()
            if ($peOffset -le 0 -or $peOffset -gt ($stream.Length - 6)) { return $false }
            $stream.Position = $peOffset
            if ($reader.ReadUInt32() -ne 0x00004550) { return $false }
            return ($reader.ReadUInt16() -eq 0x8664)
        } finally { $stream.Dispose() }
    } catch { return $false }
}

function Find-Setup {
    if ($Setup) {
        if (Test-Path -LiteralPath $Setup) { return (Resolve-Path -LiteralPath $Setup).Path }
        throw "指定的安装器不存在：$Setup"
    }
    $dirs = @(
        (Join-Path $PSScriptRoot 'drivers\pcan'),
        (Join-Path $PSScriptRoot 'app\drivers\pcan'),
        (Join-Path $PSScriptRoot 'drivers')
    )
    foreach ($dir in $dirs) {
        if (-not (Test-Path -LiteralPath $dir)) { continue }
        $file = Get-ChildItem -LiteralPath $dir -Filter '*.exe' -File -ErrorAction SilentlyContinue |
            Where-Object { $_.Name -match 'PEAK|PCAN' } |
            Sort-Object LastWriteTime -Descending |
            Select-Object -First 1
        if ($file) { return $file.FullName }
    }
    return $null
}

function Get-FeatureSet {
    param([string]$SetupPath)
    # PEAK-Drivers 4.4.0 起 CAN 设备驱动特性改名 F_DRIVERS；4.2/4.3 为 F_PNP_DVRS。
    $version = (Get-Item -LiteralPath $SetupPath).VersionInfo.ProductVersion
    $useNew = $true
    $parsed = $null
    if ([version]::TryParse(($version -split ' ')[0], [ref]$parsed)) {
        $useNew = ($parsed.Major -gt 4) -or ($parsed.Major -eq 4 -and $parsed.Minor -ge 4)
    }
    if ($useNew) { return 'F_DRIVERS,F_PCANBASIC' }
    return 'F_PNP_DVRS,F_PCANBASIC'
}

function Invoke-PeakInstaller {
    param([string]$SetupPath, [string]$Features)
    $arguments = "/exenoui /qn ADDLOCAL=$Features"
    Write-Log "执行：`"$SetupPath`" $arguments"
    $process = Start-Process -FilePath $SetupPath -ArgumentList $arguments -Wait -PassThru
    Write-Log ("安装器退出码：{0}" -f $process.ExitCode)
    return $process.ExitCode
}

Write-Log '=== PA1664 小车端 PCAN 驱动检查 ==='

$dllPath = Get-DllPath
$driverPath = Join-Path (Get-SystemDirectory) 'drivers\pcan_usb.sys'
$dllExists = Test-Path -LiteralPath $dllPath
$driverExists = Test-Path -LiteralPath $driverPath

Write-Log ("PCANBasic.dll      : {0} -> {1}" -f $dllExists, $dllPath)
Write-Log ("pcan_usb.sys       : {0} -> {1}" -f $driverExists, $driverPath)

if ($dllExists -and $driverExists) {
    Write-Log 'PEAK 驱动已安装，无需重装。'
} elseif ($CheckOnly) {
    Write-Log '检测到驱动缺失（-CheckOnly 模式，不执行安装）。'
    exit 2
} else {
    $setupPath = Find-Setup
    if (-not $setupPath) {
        Write-Log '未找到 PEAK 安装器。请把 PEAK-Drivers_x.x.x.exe 放到 drivers\pcan\ 后重试。'
        Write-Log '下载地址：https://www.peak-system.com/  (Downloads -> PCAN-Basic / PEAK-Drivers)'
        exit 3
    }
    Write-Log "使用安装器：$setupPath"
    if (-not (Test-IsAdmin)) {
        Write-Log '当前不是管理员，正在请求提升权限（会弹一次 UAC）……'
        $featureArgs = '-NoProfile -ExecutionPolicy Bypass -File "{0}"' -f $PSCommandPath
        if ($PSBoundParameters.ContainsKey('Setup')) { $featureArgs += ' -Setup "{0}"' -f $Setup }
        if ($CopyDll) { $featureArgs += ' -CopyDll' }
        $elevated = Start-Process -FilePath 'powershell.exe' -ArgumentList $featureArgs -Verb RunAs -Wait -PassThru
        exit $elevated.ExitCode
    }
    $features = Get-FeatureSet -SetupPath $setupPath
    $exitCode = Invoke-PeakInstaller -SetupPath $setupPath -Features $features
    if ($exitCode -ne 0 -and $exitCode -ne 3010 -and $exitCode -ne 1641) {
        # 特性名与安装器版本不匹配时换另一套名字再试一次。
        $alternative = if ($features -like 'F_DRIVERS*') { 'F_PNP_DVRS,F_PCANBASIC' } else { 'F_DRIVERS,F_PCANBASIC' }
        Write-Log "首次安装失败，改用特性名 $alternative 重试……"
        $exitCode = Invoke-PeakInstaller -SetupPath $setupPath -Features $alternative
    }
    if ($exitCode -ne 0 -and $exitCode -ne 3010 -and $exitCode -ne 1641) {
        Write-Log "PEAK 驱动安装失败，退出码 $exitCode。请手工运行安装器安装 CAN device drivers + PCAN-Basic API。"
        exit $exitCode
    }
    $dllExists = Test-Path -LiteralPath $dllPath
    $driverExists = Test-Path -LiteralPath $driverPath
    Write-Log ("安装后复查：PCANBasic.dll={0}，pcan_usb.sys={1}" -f $dllExists, $driverExists)
    if (-not $dllExists -or -not $driverExists) {
        Write-Log '安装器返回成功但驱动文件仍缺失，请人工检查安装日志。'
        exit 4
    }
}

if ($CopyDll -and $dllExists) {
    $appDir = Join-Path $PSScriptRoot 'app'
    if (-not (Test-Path -LiteralPath $appDir)) {
        Write-Log "未找到 app 目录（$appDir），跳过 DLL 兜底复制。"
    } elseif (-not (Test-Pe64 -Path $dllPath)) {
        Write-Log 'System32 下的 PCANBasic.dll 不是 64 位，跳过复制（程序是 x64，32 位 DLL 加载不了）。'
    } else {
        $hostRunning = Get-Process -Name 'PA1664RobotHost' -ErrorAction SilentlyContinue
        if ($hostRunning) {
            Write-Log 'PA1664RobotHost 正在运行，先结束再复制 DLL。'
            Stop-Process -Name 'PA1664RobotHost' -Force
            Start-Sleep -Milliseconds 500
        }
        Copy-Item -LiteralPath $dllPath -Destination (Join-Path $appDir 'PCANBasic.dll') -Force
        Write-Log "已复制 PCANBasic.dll -> $appDir"
    }
}

try {
    $devices = Get-PnpDevice -ErrorAction Stop | Where-Object { $_.FriendlyName -like '*PCAN*' }
    if ($devices) {
        foreach ($device in $devices) {
            Write-Log ("设备：{0} [{1}]" -f $device.FriendlyName, $device.Status)
        }
    } else {
        Write-Log '当前未识别到 PCAN 设备（适配器未插或未上电时正常）。'
    }
} catch {
    Write-Log '无法查询 PnP 设备列表（系统版本较老时正常），请用设备管理器确认。'
}

Write-Log '完成。若刚装完驱动，请插拔一次 PCAN-USB 适配器。'
exit 0
