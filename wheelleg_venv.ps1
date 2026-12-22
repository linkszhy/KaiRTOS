<#
修复 uv/商店版 Python 生成的虚拟环境启动器偶发无法创建子进程的问题。

某些 .venv\pyvenv.cfg 的 home 指向
AppData\Local\Microsoft\WindowsApps\PythonSoftwareFoundation.Python... 别名。
该别名由商店应用安装维护，短时间可能无法启动；uv 的 python.exe 转发器读取
home 后创建基础 Python 子进程就会失败，退回 101，并打印
"Unable to create process using ..."。

本函数只处理 .venv/pyvenv.cfg，且只在 home 明确位于 WindowsApps 时动作：
1. 用 Windows py 启动器找到与虚拟环境主次版本一致的稳定 Python；
2. 若它不在 WindowsApps 且文件真实存在，把 home 改写为该解释器目录；
3. 同步写入实际 version_info，并立即用虚拟环境 python.exe 探测一次。
改写失败时恢复原文件内容。不会改系统 Python、全局 PATH 或项目依赖。
#>

function Repair-WheellegVenvHome {
    <#
    .SYNOPSIS
    将虚拟环境的 WindowsApps 基础解释器别名改为稳定安装路径。

    .PARAMETER VenvDir
    项目虚拟环境目录，必须包含 pyvenv.cfg 与 Scripts\python.exe。

    .OUTPUTS
    System.Boolean：本次是否执行了修复。
    #>
    param(
        # 项目 .venv 目录的绝对路径。
        [Parameter(Mandatory = $true)]
        [string]$VenvDir
    )

    $ConfigPath = Join-Path $VenvDir 'pyvenv.cfg'
    $VenvPython = Join-Path $VenvDir 'Scripts\python.exe'
    if (-not (Test-Path -LiteralPath $ConfigPath -PathType Leaf) -or
        -not (Test-Path -LiteralPath $VenvPython -PathType Leaf)) {
        return $false
    }

    $Original = [System.IO.File]::ReadAllText($ConfigPath)
    $HomeMatch = [regex]::Match($Original, '(?m)^home\s*=\s*(.+?)\s*$')
    $VersionMatch = [regex]::Match($Original, '(?m)^version_info\s*=\s*(\d+\.\d+)')
    if (-not $HomeMatch.Success -or -not $VersionMatch.Success) {
        return $false
    }

    $OldHome = $HomeMatch.Groups[1].Value.Trim()
    if ($OldHome -notmatch '\\WindowsApps\\') {
        return $false
    }
    if (-not (Get-Command 'py' -ErrorAction SilentlyContinue)) {
        return $false
    }

    $MinorVersion = $VersionMatch.Groups[1].Value
    $ProbeLines = @(
        & py "-$MinorVersion" -c "import sys; print(sys.executable); print('%d.%d.%d' % sys.version_info[:3])" 2>$null
    )
    $ProbeCode = $LASTEXITCODE
    if ($ProbeCode -ne 0 -or $ProbeLines.Count -lt 2) {
        return $false
    }

    $StablePython = ([string]$ProbeLines[0]).Trim()
    $StableVersion = ([string]$ProbeLines[1]).Trim()
    if ($StablePython -match '\\WindowsApps\\' -or
        -not (Test-Path -LiteralPath $StablePython -PathType Leaf)) {
        return $false
    }
    $StableHome = Split-Path -Parent $StablePython

    $Updated = [regex]::Replace(
        $Original,
        '(?m)^home\s*=\s*.+?$',
        { param($Match) "home = $StableHome" }
    )
    $Updated = [regex]::Replace(
        $Updated,
        '(?m)^version_info\s*=\s*\d+\.\d+(?:\.\d+)?\s*$',
        "version_info = $StableVersion"
    )

    $Utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    try {
        [System.IO.File]::WriteAllText($ConfigPath, $Updated, $Utf8NoBom)
        & $VenvPython -c 'import sys' 2>$null | Out-Null
        if ($LASTEXITCODE -ne 0) {
            throw "虚拟环境修正后的解释器探测失败（退出码 $LASTEXITCODE）。"
        }
    } catch {
        [System.IO.File]::WriteAllText($ConfigPath, $Original, $Utf8NoBom)
        Write-Host "[环境提示] 自动修复 .venv 基础解释器失败，已恢复原配置：$($_.Exception.Message)" -ForegroundColor Yellow
        return $false
    }

    Write-Host "[环境修复] .venv 原指向 WindowsApps 临时别名，改用了稳定的 Python $StableVersion：$StableHome" -ForegroundColor Yellow
    return $true
}
