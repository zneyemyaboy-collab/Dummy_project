[CmdletBinding()]
param(
    [string]$WebViewLib,
    [switch]$PackageStage,
    [string]$Compiler = "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe"
)
$ErrorActionPreference='Stop'
$project=Split-Path -Parent $PSScriptRoot
if(-not $WebViewLib){
    $WebViewLib=Join-Path (Split-Path -Parent $project) 'K230_Dummy_USB\.venv-build\Lib\site-packages\webview\lib'
}
$dest=if($PackageStage){Join-Path $project 'build\pack-shell'}else{Join-Path $project 'build\shell'}
New-Item -ItemType Directory -Path $dest -Force | Out-Null
$env:TEMP=Join-Path $project 'runtime'
New-Item -ItemType Directory -Path $env:TEMP -Force | Out-Null
$env:TMP=$env:TEMP
$lib1='Microsoft.Web.WebView2.Core.dll'
$lib2='Microsoft.Web.WebView2.WinForms.dll'
foreach($fn in @($lib1,$lib2,'runtimes\win-x64\native\WebView2Loader.dll')){
    Copy-Item -LiteralPath (Join-Path $WebViewLib $fn) -Destination $dest -Force
}
$source=Join-Path $PSScriptRoot 'StudioWindow.cs'
$exe=Join-Path $dest 'StudioWindow.exe'
$icon=Join-Path $PSScriptRoot 'studio.ico'
& $Compiler /nologo /target:winexe /optimize+ /platform:x64 /codepage:65001 "/win32icon:$icon" "/out:$exe" "/r:$dest\$lib1" "/r:$dest\$lib2" /r:System.Windows.Forms.dll /r:System.Drawing.dll $source
if ($LASTEXITCODE -ne 0) { throw 'StudioWindow compilation failed' }
Write-Output $exe
