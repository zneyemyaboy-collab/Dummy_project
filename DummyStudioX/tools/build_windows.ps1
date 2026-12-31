[CmdletBinding()]
param(
 [string]$BuildPython,
 [string]$WebViewLib,
 [switch]$RebuildWeb
)
$ErrorActionPreference='Stop'
$project=Split-Path -Parent $PSScriptRoot
if(-not $BuildPython){
 $BuildPython=Join-Path (Split-Path -Parent $project) 'K230_Dummy_USB\.venv-build\Scripts\python.exe'
}
$oldStage=$env:DSX_BUILD_STAGE
Push-Location -LiteralPath $project
try{
    if($RebuildWeb) {
        Push-Location -LiteralPath 'web'
        try {
            npm.cmd run build
            if ($LASTEXITCODE -ne 0) {throw 'Frontend build failed'}
        } finally {Pop-Location}
    }
    # The installed desktop entry may already be using build\shell.
    & (Join-Path $PSScriptRoot 'build_shell.ps1') -WebViewLib $WebViewLib -PackageStage
    $env:DSX_BUILD_STAGE='1'
    $env:PYINSTALLER_CONFIG_DIR=Join-Path $project 'build\pyinstaller-cache'
    $env:PYTHONIOENCODING='utf-8'
    $env:OPENBLAS_NUM_THREADS='1'
    # Build away from user profiles. Only generated files enter the portable directory.
    $stage=Join-Path $project 'build\app-stage'
    & $BuildPython -B -m PyInstaller -y --distpath $stage --workpath build\pack tools\dummy_studio_x.spec
    if ($LASTEXITCODE -ne 0) {throw 'Windows package failed'}
    $source=(Resolve-Path -LiteralPath (Join-Path $stage 'Dummy Studio X')).Path
    $target=Join-Path $project 'dist\Dummy Studio X'
    New-Item -ItemType Directory -Path $target -Force | Out-Null
    foreach ($entry in (Get-ChildItem -LiteralPath $source -Recurse -File)) {
        $out=Join-Path $target $entry.FullName.Substring($source.Length+1)
        New-Item -ItemType Directory -Path (Split-Path -Parent $out) -Force | Out-Null
        Copy-Item -LiteralPath $entry.FullName -Destination $out -Force
    }
    Write-Output (Join-Path $project 'dist\Dummy Studio X\Dummy Studio X.exe')
} finally { $env:DSX_BUILD_STAGE=$oldStage; Pop-Location }
