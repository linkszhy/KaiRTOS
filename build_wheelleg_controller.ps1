<#
在 Windows 上把轮腿 C++ 控制器构建为 build\libwheelleg_velocity.dll。

用法：
    powershell -ExecutionPolicy Bypass -File .\build_wheelleg_controller.ps1
    powershell -ExecutionPolicy Bypass -File .\build_wheelleg_controller.ps1 -Force

Linux/WSL 使用根目录 Makefile 的 wheelleg-controller-lib 目标，产物为 .so。
这个脚本只接受现有的 g++ 工具链，不安装依赖、不修改系统环境；默认只在下述
源文件比 DLL 新时才重新编译。
#>

param(
    # 强制重新编译，即使现有 DLL 已比所有源文件新。
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

# 统一打印构建错误，并以非零退出码结束脚本。
function Stop-Build {
    # 要展示给用户的构建错误说明。
    param([string]$Message)
    Write-Host ""
    Write-Host "[错误] $Message" -ForegroundColor Red
    exit 1
}

Set-Location -LiteralPath $PSScriptRoot

$Compiler = Get-Command 'g++' -ErrorAction SilentlyContinue
if ($null -eq $Compiler) {
    Stop-Build '未找到 g++。请安装 MinGW-w64 并把 g++ 加入 PATH，或改用 Linux/WSL 的 make 目标。'
}

$OutputDirectory = Join-Path $PSScriptRoot 'build'
$Library = Join-Path $OutputDirectory 'libwheelleg_velocity.dll'
$Inputs = @(
    'controllers\wheelleg\velocity.cpp',
    'controllers\wheelleg\velocity_c_api.cpp',
    'controllers\wheelleg\velocity_controller.cpp',
    'controllers\wheelleg\controller_c_api.cpp',
    'controllers\wheelleg\velocity.hpp',
    'controllers\wheelleg\velocity_controller.hpp',
    'controllers\wheelleg\controller.hpp',
    'controllers\wheelleg\motion_command.hpp',
    'controllers\wheelleg\robot_action.hpp',
    'controllers\wheelleg\robot_config.hpp',
    'controllers\wheelleg\robot_topology.hpp',
    'controllers\wheelleg\robot_observation.hpp',
    'controllers\wheelleg\robot_state.hpp',
    'controllers\wheelleg\state_estimator.hpp',
    'include\kairtos\wheelleg_velocity.h',
    'include\kairtos\wheelleg_controller.h',
    'build_wheelleg_controller.ps1'
)
foreach ($InputPath in $Inputs) {
    if (-not (Test-Path -LiteralPath $InputPath -PathType Leaf)) {
        Stop-Build "找不到控制器构建输入：$InputPath"
    }
}

$NeedsBuild = $Force -or -not (Test-Path -LiteralPath $Library -PathType Leaf)
if (-not $NeedsBuild) {
    $LibraryTime = (Get-Item -LiteralPath $Library).LastWriteTimeUtc
    foreach ($InputPath in $Inputs) {
        if ((Get-Item -LiteralPath $InputPath).LastWriteTimeUtc -gt $LibraryTime) {
            $NeedsBuild = $true
            break
        }
    }
}

if (-not $NeedsBuild) {
    Write-Host "C++ 轮腿控制器动态库已是最新：$Library"
    exit 0
}

Write-Host '正在构建 C++ 轮腿控制器（velocity.cpp -> libwheelleg_velocity.dll）...'
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null

# 导出宏只在 Windows DLL 构建时启用；C++ 核心本身不依赖 Python 或 MuJoCo。
$CompilerArguments = @(
    '-std=c++17', '-O2', '-g',
    '-Wall', '-Wextra', '-Wpedantic', '-Werror',
    '-Iinclude', '-I.',
    '-fPIC', '-shared', '-DWHEEL_LEG_VELOCITY_BUILD_DLL',
    '-Wl,--exclude-all-symbols',
    'controllers\wheelleg\velocity.cpp',
    'controllers\wheelleg\velocity_c_api.cpp',
    'controllers\wheelleg\velocity_controller.cpp',
    'controllers\wheelleg\controller_c_api.cpp',
    '-lm', '-o', $Library
)
& $Compiler.Source @CompilerArguments
if ($LASTEXITCODE -ne 0) {
    Stop-Build 'g++ 编译或链接失败，请查看上面的错误信息。'
}
if (-not (Test-Path -LiteralPath $Library -PathType Leaf)) {
    Stop-Build "构建命令已返回，但没有生成 $Library。"
}

Write-Host "构建完成：$Library" -ForegroundColor Green
