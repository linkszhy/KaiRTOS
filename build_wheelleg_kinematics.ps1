<#
在 Windows 上把 12-DOF 正运动学 C++ 核心构建为 build\libwheelleg_kinematics.dll。

用法：
    powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1
    powershell -ExecutionPolicy Bypass -File .\build_wheelleg_kinematics.ps1 -Force

Linux/WSL 使用根目录 Makefile 的 wheelleg-kinematics-lib 目标。
#>

param(
    # 强制重新编译，即使 DLL 已比所有输入新。
    [switch]$Force
)

$ErrorActionPreference = 'Stop'

# 输出失败原因并以非零退出码结束。
function Stop-KinematicsBuild {
    # 面向用户的构建错误说明。
    param([string]$Message)
    Write-Host "[错误] $Message" -ForegroundColor Red
    exit 1
}

Set-Location -LiteralPath $PSScriptRoot
$Compiler = Get-Command 'g++' -ErrorAction SilentlyContinue
if ($null -eq $Compiler) {
    Stop-KinematicsBuild '未找到 g++。请安装 MinGW-w64 并把 g++ 加入 PATH。'
}

$OutputDirectory = Join-Path -Path $PSScriptRoot -ChildPath 'build'
$Library = Join-Path -Path $OutputDirectory -ChildPath 'libwheelleg_kinematics.dll'
$Inputs = @(
    'controllers\wheelleg\kinematics.cpp',
    'controllers\wheelleg\kinematics_c_api.cpp',
    'controllers\wheelleg\kinematics.hpp',
    'controllers\wheelleg\trajectory.cpp',
    'controllers\wheelleg\trajectory.hpp',
    'controllers\wheelleg\joint_tracking.cpp',
    'controllers\wheelleg\joint_tracking_c_api.cpp',
    'controllers\wheelleg\joint_tracking.hpp',
    'controllers\wheelleg\support_geometry.cpp',
    'controllers\wheelleg\support_geometry.hpp',
    'controllers\wheelleg\support_geometry_c_api.cpp',
    'controllers\wheelleg\body_height.cpp',
    'controllers\wheelleg\body_height.hpp',
    'controllers\wheelleg\body_height_c_api.cpp',
    'controllers\wheelleg\leg_geometry.hpp',
    'controllers\wheelleg\robot_config.hpp',
    'controllers\wheelleg\robot_topology.hpp',
    'controllers\wheelleg\robot_state.hpp',
    'include\kairtos\wheelleg_kinematics.h',
    'include\kairtos\wheelleg_trajectory.h',
    'include\kairtos\wheelleg_joint_tracking.h',
    'include\kairtos\wheelleg_controller.h',
    'include\kairtos\wheelleg_support_geometry.h',
    'include\kairtos\wheelleg_body_height.h',
    'build_wheelleg_kinematics.ps1'
)
foreach ($InputPath in $Inputs) {
    if (-not (Test-Path -LiteralPath $InputPath -PathType Leaf)) {
        Stop-KinematicsBuild "找不到正运动学构建输入：$InputPath"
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
    Write-Host "正运动学 DLL 已是最新：$Library"
    exit 0
}

Write-Host '正在构建 12-DOF 正运动学（kinematics.cpp -> libwheelleg_kinematics.dll）...'
New-Item -ItemType Directory -Force -Path $OutputDirectory | Out-Null
$CompilerArguments = @(
    '-std=c++17', '-O2', '-g',
    '-Wall', '-Wextra', '-Wpedantic', '-Werror',
    '-Iinclude', '-I.', '-fPIC', '-shared',
    '-DWHEEL_LEG_KINEMATICS_BUILD_DLL', '-Wl,--exclude-all-symbols',
    'controllers\wheelleg\kinematics.cpp',
    'controllers\wheelleg\kinematics_c_api.cpp',
    'controllers\wheelleg\trajectory.cpp',
    'controllers\wheelleg\joint_tracking.cpp',
    'controllers\wheelleg\joint_tracking_c_api.cpp',
    'controllers\wheelleg\support_geometry.cpp',
    'controllers\wheelleg\support_geometry_c_api.cpp',
    'controllers\wheelleg\body_height.cpp',
    'controllers\wheelleg\body_height_c_api.cpp',
    '-lm', '-o', $Library
)
Write-Host ('使用编译器：' + $Compiler.Path)
& $Compiler.Path @CompilerArguments
if ($LASTEXITCODE -ne 0 -or -not (Test-Path -LiteralPath $Library -PathType Leaf)) {
    Stop-KinematicsBuild '正运动学 g++ 编译或链接失败。'
}
Write-Host ('构建完成：' + $Library) -ForegroundColor Green
