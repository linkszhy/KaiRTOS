<#
一键启动 RC_WheelLeg 轮腿机器人的 MuJoCo 仿真查看器。

用法：
    powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1
    powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1 -Seconds 5

脚本做这些事：
1. 找到系统 Python，创建项目自己的 .venv 虚拟环境；
2. 首次运行时安装 requirements.txt 里的 MuJoCo 依赖；
3. 构建或复用 C++ 12-DOF 正运动学 DLL 与控制器 DLL（D11 observe 需要运动学库）；
4. 启动 python -m hal.sim.wheelleg --viewer。
不会修改全局 Python 环境。
#>

param(
    # 可选：只显示指定秒数后自动关闭；默认 0 表示一直显示，直到手动关闭窗口。
    [double]$Seconds = 0,

    # 默认使用统一 C++ 12-DOF 接口；reference/cpp 保留用于旧基线对照。
    [ValidateSet('unified', 'reference', 'cpp')]
    [string]$Controller = 'unified'
)

# 下面每一步都显式检查返回码，失败时由 Stop-WithError 提示并退出。
# 不使用全局 ErrorActionPreference=Stop，避免 Python 的 stderr 被 PowerShell 当成脚本异常。

# 统一的错误退出函数，方便看到失败原因。
function Stop-WithError {
    # 要展示给用户的启动/依赖/构建错误说明。
    param([string]$Message)
    Write-Host ""
    Write-Host "[错误] $Message" -ForegroundColor Red
    Write-Host "请查看上面的错误信息，排除后重新运行："
    Write-Host "  powershell -ExecutionPolicy Bypass -File .\start_wheelleg.ps1"
    exit 1
}

# 切换到脚本所在目录，保证后续相对路径都指向项目根目录。
Set-Location -LiteralPath $PSScriptRoot
. (Join-Path $PSScriptRoot 'wheelleg_venv.ps1')

# 虚拟环境和依赖文件的固定位置。
$VenvDir        = Join-Path $PSScriptRoot '.venv'
$VenvPython     = Join-Path $VenvDir 'Scripts\python.exe'
$Requirements   = Join-Path $PSScriptRoot 'hal\sim\wheelleg\requirements.txt'

# 先检查 requirements.txt 是否存在，避免到安装时才报路径错误。
if (-not (Test-Path -LiteralPath $Requirements)) {
    Stop-WithError "找不到依赖文件：$Requirements"
}

# 找系统 Python。优先使用 Windows 的 py 启动器，其次使用 python/python3。
# 先尝试 Python 3.13/3.12/3.11 这些稳定版本，避免误用 3.14 预览版导致 MuJoCo 二进制不兼容。
$BasePython = $null
$PythonVersionArgs = @()
if (Get-Command py -ErrorAction SilentlyContinue) {
    $BasePython = 'py'
    foreach ($Version in @('3.13', '3.12', '3.11')) {
        & py "-$Version" --version 2>$null | Out-Null
        if ($LASTEXITCODE -eq 0) {
            $PythonVersionArgs = @("-$Version")
            break
        }
    }
    # 没找到上述稳定版本时，回退到 py 启动器默认的 Python 3。
    if ($PythonVersionArgs.Count -eq 0) {
        $PythonVersionArgs = @('-3')
    }
} elseif (Get-Command python -ErrorAction SilentlyContinue) {
    $BasePython = 'python'
} elseif (Get-Command python3 -ErrorAction SilentlyContinue) {
    $BasePython = 'python3'
} else {
    Stop-WithError '没有找到 Python。请先安装 Python 3.9 或更高版本。'
}

# 如果项目里还没有虚拟环境，就用系统 Python 创建一个。
if (-not (Test-Path -LiteralPath $VenvPython)) {
    Write-Host '首次运行：正在创建项目虚拟环境 .venv ...'
    if ($BasePython -eq 'py') {
        & py @PythonVersionArgs -m venv $VenvDir
    } else {
        & $BasePython -m venv $VenvDir
    }
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $VenvPython)) {
        Stop-WithError '创建虚拟环境失败。请确认 Python 安装完整、有磁盘写入权限。'
    }
}

# 修复 uv 虚拟环境可能指向 WindowsApps 临时别名的问题，避免查看器偶发启动失败。
[void](Repair-WheellegVenvHome -VenvDir $VenvDir)

# 检查虚拟环境里能否导入 MuJoCo 和 NumPy。第一次运行通常会在这里触发安装。
Write-Host '检查仿真依赖 ...'
& $VenvPython -c 'import mujoco, numpy' 2>$null | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host '首次运行：正在安装 mujoco 和 numpy（需要联网，可能需要几分钟）...' -ForegroundColor Yellow
    & $VenvPython -m pip install -r $Requirements
    if ($LASTEXITCODE -ne 0) {
        Stop-WithError '安装仿真依赖失败。请检查网络连接和 pip 输出。'
    }
}

# 选择 C++ 控制器时先增量构建 DLL；构建失败不会回退成另一套算法，避免误把
# reference 的结果当作 C++ 控制器的实验数据。
# D11 的 WheelLegModel.observe() 首次读取轮心几何时按需加载运动学库；即使选择
# reference 控制器也需要它，因此两个动态库都在启动前显式准备。
$KinematicsBuilder = Join-Path $PSScriptRoot 'build_wheelleg_kinematics.ps1'
Write-Host '检查 C++ 12-DOF 正运动学动态库 ...'
& powershell.exe -NoProfile -ExecutionPolicy Bypass -File $KinematicsBuilder
if ($LASTEXITCODE -ne 0) {
    Stop-WithError 'C++ 正运动学动态库构建失败，请先修复上面的 g++ 错误。'
}

if ($Controller -ne 'reference') {
    $Builder = Join-Path $PSScriptRoot 'build_wheelleg_controller.ps1'
    Write-Host '检查 C++ 控制器动态库 ...'
    & powershell.exe -NoProfile -ExecutionPolicy Bypass -File $Builder
    if ($LASTEXITCODE -ne 0) {
        Stop-WithError 'C++ 控制器构建失败，请先修复上面的 g++ 错误。'
    }
}

# 启动查看器。关闭 MuJoCo 窗口后脚本结束。
if ($Seconds -lt 0) {
    Stop-WithError '-Seconds 不能小于 0。'
}
$ViewerArgs = @('-m', 'hal.sim.wheelleg', '--controller', $Controller, '--viewer')
if ($Seconds -gt 0) {
    $ViewerArgs += @('--seconds', $Seconds)
}
Write-Host "启动 MuJoCo 查看器（控制器：$Controller）：W/S 前进后退，R 重置站姿。" -ForegroundColor Green
& $VenvPython @ViewerArgs
if ($LASTEXITCODE -ne 0) {
    Stop-WithError 'MuJoCo 仿真退出异常。'
}
