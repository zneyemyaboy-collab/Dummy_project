# 一键构建 Dummy K230 Studio 安装包。
#   powershell -ExecutionPolicy Bypass -File packaging\build_desktop.ps1 [-Version 1.0.0]
# 产物：build\desktop\DummyK230Studio-Setup-<版本>.exe
#
# 依赖：Python 3.11（py 启动器）、Inno Setup 6（winget install JRSoftware.InnoSetup），
# 以及已生成的 CAD 网格 workbench\assets（先运行一次工作台或 python -m workbench.cad_build）。
param([string]$Version = "1.0.0")
$ErrorActionPreference = "Stop"
$Root = Split-Path -Parent $PSScriptRoot
Set-Location $Root

# 1. 干净的打包虚拟环境：只装运行所需的包，不继承全局 site-packages（体积小、可复现）
$Py = Join-Path $Root ".venv-build\Scripts\python.exe"
if (-not (Test-Path $Py)) {
    py -3.11 -m venv .venv-build
    & $Py -m pip install --upgrade pip
}
& $Py -m pip install -q -r packaging\requirements-build.txt
if ($LASTEXITCODE -ne 0) { throw "安装打包依赖失败" }

# 2. 检查 CAD 网格
foreach ($Design in "dummy_v2b", "dummy_v164") {
    if (-not (Test-Path "workbench\assets\$Design\manifest.json")) {
        throw "缺少 workbench\assets\$Design；请先用 .venv-workbench 运行 python -m workbench.cad_build"
    }
}
if (-not (Test-Path "packaging\dummy_studio.ico")) { & $Py packaging\make_icon.py }

# 3. PyInstaller（文件夹模式）
& $Py -m PyInstaller --noconfirm --clean --distpath build\desktop\dist `
    --workpath build\desktop\work packaging\dummy_studio.spec
if ($LASTEXITCODE -ne 0) { throw "PyInstaller 失败" }
# 开发机上运行过的日志/设置不能打进安装包
Remove-Item -Recurse -Force -ErrorAction SilentlyContinue `
    "build\desktop\dist\DummyK230Studio\_internal\calibration_data\workbench"

# 4. Inno Setup
$Iscc = @("$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe",
          "${env:ProgramFiles(x86)}\Inno Setup 6\ISCC.exe",
          "$env:ProgramFiles\Inno Setup 6\ISCC.exe") | Where-Object { Test-Path $_ } | Select-Object -First 1
if (-not $Iscc) { throw "未找到 Inno Setup 6（winget install JRSoftware.InnoSetup）" }
& $Iscc /Q "/DAppVersion=$Version" packaging\installer.iss
if ($LASTEXITCODE -ne 0) { throw "Inno Setup 失败" }
Get-Item "build\desktop\DummyK230Studio-Setup-$Version.exe" | Select-Object Name, @{n="MB";e={[math]::Round($_.Length/1MB,1)}}
