<#
一键运行轮腿机器人的真实 MuJoCo 仿真测试，并在窗口里逐组观看轮腿机器人。

用法：
    powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1
    powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Headless
    powershell -ExecutionPolicy Bypass -File .\run_wheelleg_simulation_tests.ps1 -Viewer

执行内容：
1. 复用或创建项目 .venv，自动修复失效的 WindowsApps 解释器路径，缺少依赖时安装；
2. 构建 C++ 控制器 DLL；
3. 运行观测延迟故障注入、最后物理步跌落判定等真实仿真回归；
4. 运行固定 10 组 Phase-1 实验并写出逐周期 CSV 与汇总；
5. 默认打开 MuJoCo 窗口，按相同的 10 组工况实时驱动轮腿并显示 HUD；
   -Headless 只跑数据测试（CI/服务器）；-Viewer 是默认可视化行为的兼容别名。

脚本设置 KAIRTOS_REQUIRE_SIM_DEPS=1，因此任何依赖导致的 SKIP 都会按失败处理。
#>

param(
    # 只运行无窗口的数据测试和实验，不打开 MuJoCo 可视窗口。
    [switch]$Headless,

    # 兼容旧命令：显式要求打开可视化测试；默认就会打开，-Headless 时不能同时指定。
    [switch]$Viewer
)

$ErrorActionPreference = 'Stop'

function Stop-SimulationTest {
    # 输出可定位的失败原因，并以非零退出码结束整个测试脚本。
    param([string]$Message)
    Write-Host ""
    Write-Host "[失败] $Message" -ForegroundColor Red
    Write-Host '请查看上面的第一处错误信息；修复后重新运行本脚本。'
    exit 1
}

function Invoke-PythonSuite {
    # 运行一个 Python 测试命令并检查返回码；标准输出实时显示在终端。
    param(
        # 显示在终端里的测试阶段标题。
        [string]$Title,
        # 传给虚拟环境 Python 的完整参数数组。
        [string[]]$Arguments
    )
    Write-Host ""
    Write-Host "=== $Title ===" -ForegroundColor Cyan
    & $VenvPython @Arguments
    if ($LASTEXITCODE -eq 101) {
        # 极少数情况下 uv 转发器仍可能遇到瞬时启动错误；修复后重试一次。
        Write-Host 'Python 启动器返回 101，等待 0.5 s 后重试一次 ...' -ForegroundColor Yellow
        Start-Sleep -Milliseconds 500
        & $VenvPython @Arguments
    }
    if ($LASTEXITCODE -ne 0) {
        Stop-SimulationTest "$Title 失败（Python 返回码 $LASTEXITCODE）。"
    }
}

if ($Headless -and $Viewer) {
    Stop-SimulationTest '-Headless 与 -Viewer 不能同时使用。'
}

Set-Location -LiteralPath $PSScriptRoot
. (Join-Path $PSScriptRoot 'wheelleg_venv.ps1')

$VenvDir = Join-Path $PSScriptRoot '.venv'
$VenvPython = Join-Path $VenvDir 'Scripts\python.exe'
$Requirements = Join-Path $PSScriptRoot 'hal\sim\wheelleg\requirements.txt'
if (-not (Test-Path -LiteralPath $Requirements -PathType Leaf)) {
    Stop-SimulationTest "找不到依赖清单：$Requirements"
}

# 若项目还没有虚拟环境，优先用 Windows 的 py 启动器，其次用 PATH 中的 python。
if (-not (Test-Path -LiteralPath $VenvPython -PathType Leaf)) {
    Write-Host '首次运行：正在创建项目虚拟环境 .venv ...'
    if (Get-Command py -ErrorAction SilentlyContinue) {
        $PythonVersionArgs = @('-3')
        foreach ($Version in @('3.13', '3.12', '3.11')) {
            & py "-$Version" --version 2>$null | Out-Null
            if ($LASTEXITCODE -eq 0) {
                $PythonVersionArgs = @("-$Version")
                break
            }
        }
        & py @PythonVersionArgs -m venv $VenvDir
    } elseif (Get-Command python -ErrorAction SilentlyContinue) {
        & python -m venv $VenvDir
    } else {
        Stop-SimulationTest '未找到 Python 3，无法创建仿真测试虚拟环境。'
    }
    if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $VenvPython -PathType Leaf)) {
        Stop-SimulationTest '创建 .venv 失败；请确认 Python 3 可用并且有工作区写权限。'
    }
}

# uv 的 .venv 转发器若指向 WindowsApps 的商店应用别名，第二个子进程可能偶发
# 报 "Unable to create process using ..." 并返回 101。开始任何测试前修正它。
[void](Repair-WheellegVenvHome -VenvDir $VenvDir)

# 缺少任一真实仿真依赖时安装；CI 与脚本要求的“禁止 SKIP”不依赖这一步猜环境。
& $VenvPython -c 'import mujoco, numpy' 2>$null | Out-Null
if ($LASTEXITCODE -ne 0) {
    Write-Host '正在安装 NumPy 和 MuJoCo（首次可能需要几分钟）...' -ForegroundColor Yellow
    & $VenvPython -m pip install --requirement $Requirements
    if ($LASTEXITCODE -ne 0) {
        Stop-SimulationTest '安装 NumPy/MuJoCo 失败，请检查网络后重试。'
    }
}
& $VenvPython -c 'import mujoco, numpy' 2>$null | Out-Null
if ($LASTEXITCODE -ne 0) {
    Stop-SimulationTest '无法导入 NumPy 或 MuJoCo，真实仿真测试不能执行。'
}

# 先构建本项目的 C ABI 动态库；构建失败时不能悄悄改跑旧控制器。
$Builder = Join-Path $PSScriptRoot 'build_wheelleg_controller.ps1'
Write-Host '检查 C++ 控制器动态库 ...'
& powershell.exe -NoProfile -ExecutionPolicy Bypass -File $Builder
if ($LASTEXITCODE -ne 0) {
    Stop-SimulationTest 'C++ 控制器构建失败，无法进行真实仿真测试。'
}
$KinematicsBuilder = Join-Path $PSScriptRoot 'build_wheelleg_kinematics.ps1'
Write-Host '检查 12-DOF 正运动学动态库 ...'
& powershell.exe -NoProfile -ExecutionPolicy Bypass -File $KinematicsBuilder
if ($LASTEXITCODE -ne 0) {
    Stop-SimulationTest '正运动学 C++ 核心构建失败。'
}

# D15 原生回归：直接编译 C++/C ABI 测试并写机器可读报告。
$D15ReportDirectory = Join-Path -Path $PSScriptRoot -ChildPath 'results\wheelleg_body_height'
New-Item -ItemType Directory -Force -Path $D15ReportDirectory | Out-Null
$D15Compiler = Get-Command 'g++' -ErrorAction SilentlyContinue
if ($null -eq $D15Compiler) {
    Stop-SimulationTest '未找到 g++，无法构建 D15 原生回归。'
}
$D15NativeExe = Join-Path -Path $PSScriptRoot -ChildPath 'build\wheelleg_body_height_test.exe'
$D15CompilerArgs = @(
    '-std=c++17', '-O2', '-g',
    '-Wall', '-Wextra', '-Wpedantic', '-Werror',
    '-Iinclude', '-I.',
    'tests\wheelleg_body_height_test.cpp',
    'controllers\wheelleg\kinematics.cpp',
    'controllers\wheelleg\kinematics_c_api.cpp',
    'controllers\wheelleg\trajectory.cpp',
    'controllers\wheelleg\joint_tracking.cpp',
    'controllers\wheelleg\joint_tracking_c_api.cpp',
    'controllers\wheelleg\support_geometry.cpp',
    'controllers\wheelleg\support_geometry_c_api.cpp',
    'controllers\wheelleg\body_height.cpp',
    'controllers\wheelleg\body_height_c_api.cpp',
    '-lm', '-o', $D15NativeExe
)
Write-Host '正在构建 D15 机身高度原生回归（G01–G16 / C ABI）...'
& $D15Compiler.Path @D15CompilerArgs
if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $D15NativeExe -PathType Leaf)) {
    Stop-SimulationTest 'D15 原生回归编译或链接失败。'
}
& $D15NativeExe (Join-Path -Path $D15ReportDirectory -ChildPath 'native_summary.json')
if ($LASTEXITCODE -ne 0) {
    Stop-SimulationTest 'D15 原生 G01–G16 回归失败。'
}

# 明确禁止 SKIP：任何测试脚本发现缺少依赖都必须返回非零，而不是绿色退出。
$env:KAIRTOS_REQUIRE_SIM_DEPS = '1'

Invoke-PythonSuite -Title '真实仿真回归：观测延迟故障注入 + 最后物理步跌落判定' `
    -Arguments @('tests\wheelleg_acceptance_test.py')
Invoke-PythonSuite -Title '真实仿真回归：原始轮腿模型、站立、前进、倒车与观测历史' `
    -Arguments @('tests\wheelleg_sim_test.py')
Invoke-PythonSuite -Title '真实仿真回归：C++ 控制器 / C ABI / 40 ms 延迟 / CSV 诊断' `
    -Arguments @('tests\wheelleg_controller_test.py')
Invoke-PythonSuite -Title '12-DOF 统一接口：RobotConfig/State/Action、旧新对照、拒绝过期帧与真实闭环' `
    -Arguments @('tests\wheelleg_unified_controller_test.py')
Invoke-PythonSuite -Title '可视化状态机回归：分帧物理推进与正式无窗口实验逐项一致' `
    -Arguments @('tests\wheelleg_visual_session_test.py')
Invoke-PythonSuite -Title '12-DOF 正运动学：1000 组随机关节角 × 4 轮与 MuJoCo 交叉验证' `
    -Arguments @('tests\wheelleg_kinematics_test.py')
Invoke-PythonSuite -Title '12-DOF 逆运动学：FK 回代、连续抬轮 100 mm 与关节曲线' `
    -Arguments @('tests\wheelleg_ik_lift_test.py')
Invoke-PythonSuite -Title 'Day 6 末端轨迹：五次多项式、176 点 FL Lift & Return 与约束回归' `
    -Arguments @('tests\wheelleg_trajectory_test.py')
Invoke-PythonSuite -Title 'Day 7 关节跟踪与真实动力学：静态站立、固定/自由机身抬轮' `
    -Arguments @('tests\wheelleg_joint_tracking_test.py')
Invoke-PythonSuite -Title 'D12 整机接触力、质心、支撑多边形与静态稳定裕度' `
    -Arguments @('tests\wheelleg_support_test.py')
Invoke-PythonSuite -Title 'D15 自由机身高度：C ABI / P01–P05 故障回归' `
    -Arguments @('tests\wheelleg_body_height_test.py')
Invoke-PythonSuite -Title 'D15 自由机身高度：H01–H05 五组实测、CSV 与六张 SVG' `
    -Arguments @(
        '-m', 'hal.sim.wheelleg.body_height_experiments',
        '--output', 'results\wheelleg_body_height'
    )
Invoke-PythonSuite -Title '真实 MuJoCo 实验：固定 10 组 Phase-1 工况与验收' `
    -Arguments @(
        '-m', 'hal.sim.wheelleg.experiments',
        '--output', 'results\wheelleg_phase1'
    )

Write-Host ""
Write-Host '全部真实 MuJoCo 仿真测试通过。' -ForegroundColor Green
Write-Host '逐周期 CSV 与汇总目录：results\wheelleg_phase1\'
Write-Host '重点汇总文件：results\wheelleg_phase1\summary.csv'

if (-not $Headless) {
    Write-Host ""
    Write-Host '数据测试全部通过。现在打开 MuJoCo，按 10 组工况实时播放轮腿机器人。' -ForegroundColor Green
    Write-Host '窗口左上角会显示当前工况、目标速度、计时、实测速度和 PASS/FAIL。'
    Write-Host '窗口按键：N 在结果结束后进入下一组，R 从头重播，关闭窗口退出。'
    & $VenvPython -m hal.sim.wheelleg.visual_tests --dwell-s 1.5
    if ($LASTEXITCODE -ne 0) {
        Stop-SimulationTest '真实 MuJoCo 可视化测试未全部完成或存在 FAIL。'
    }
} else {
    Write-Host '已按 -Headless 跳过可视窗口；需要观察轮腿实际运行时去掉 -Headless。'
}
