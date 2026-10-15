; Dummy K230 Studio 安装包（Inno Setup 6）。由 build_desktop.ps1 调用：
;   ISCC.exe /DAppVersion=1.0.0 packaging\installer.iss
; 输入：build\desktop\dist\DummyK230Studio（PyInstaller 产物）
; 输出：build\desktop\DummyK230Studio-Setup-<版本>.exe
;
; 安装到当前用户目录（无需管理员权限）：程序运行时要往 calibration_data 写抓取记录、
; 事件日志和串口设置，装在 Program Files 会没有写权限。

#ifndef AppVersion
  #define AppVersion "1.0.0"
#endif
#define AppName "Dummy K230 Studio"
#define AppExe "DummyK230Studio.exe"
#define Dist "..\build\desktop\dist\DummyK230Studio"

[Setup]
AppId={{6C1F3E52-8B7A-4D3E-9A51-D2A0F3B7C9E4}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher=Dummy K230 Project
DefaultDirName={localappdata}\Programs\{#AppName}
DefaultGroupName={#AppName}
DisableProgramGroupPage=yes
PrivilegesRequired=lowest
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
OutputDir=..\build\desktop
OutputBaseFilename=DummyK230Studio-Setup-{#AppVersion}
SetupIconFile=dummy_studio.ico
UninstallDisplayIcon={app}\{#AppExe}
Compression=lzma2/ultra64
SolidCompression=yes
WizardStyle=modern
CloseApplications=yes
InfoBeforeFile=使用说明.txt

[Languages]
Name: "chs"; MessagesFile: "inno\ChineseSimplified.isl"

[Tasks]
Name: "desktopicon"; Description: "创建桌面快捷方式"; GroupDescription: "附加图标:"

[Files]
; 程序本体：每次升级覆盖
Source: "{#Dist}\{#AppExe}"; DestDir: "{app}"; Flags: ignoreversion
Source: "{#Dist}\_internal\*"; DestDir: "{app}\_internal"; \
  Excludes: "calibration_data\*"; Flags: ignoreversion recursesubdirs createallsubdirs
; 标定数据：只在第一次安装时放入，升级/卸载都不动用户自己的标定和记录
Source: "{#Dist}\_internal\calibration_data\*"; DestDir: "{app}\_internal\calibration_data"; \
  Flags: onlyifdoesntexist uninsneveruninstall recursesubdirs createallsubdirs
; 工程目录之外按 ROOT.parent 读取的文件（packaging/bundle_files.external_files）
Source: "{#Dist}\K230\*"; DestDir: "{app}\K230"; Flags: ignoreversion recursesubdirs createallsubdirs
Source: "使用说明.txt"; DestDir: "{app}"; Flags: ignoreversion

[Icons]
Name: "{group}\{#AppName}"; Filename: "{app}\{#AppExe}"
Name: "{group}\{#AppName}（模拟演示，不连机械臂）"; Filename: "{app}\{#AppExe}"; Parameters: "--sim"
Name: "{group}\使用说明"; Filename: "{app}\使用说明.txt"
Name: "{group}\卸载 {#AppName}"; Filename: "{uninstallexe}"
Name: "{autodesktop}\{#AppName}"; Filename: "{app}\{#AppExe}"; Tasks: desktopicon

[Run]
Filename: "{app}\{#AppExe}"; Parameters: "--sim"; Description: "立即以模拟演示模式运行"; \
  Flags: nowait postinstall skipifsilent unchecked

[Code]
function WebView2Installed(): Boolean;
var
  Version: String;
begin
  Result :=
    RegQueryStringValue(HKLM, 'SOFTWARE\WOW6432Node\Microsoft\EdgeUpdate\Clients\{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}', 'pv', Version) or
    RegQueryStringValue(HKCU, 'Software\Microsoft\EdgeUpdate\Clients\{F3017226-FE2A-4295-8BDF-00C3A9A7E4C5}', 'pv', Version);
  Result := Result and (Version <> '') and (Version <> '0.0.0.0');
end;

procedure CurStepChanged(CurStep: TSetupStep);
begin
  if (CurStep = ssPostInstall) and not WebView2Installed() then
    MsgBox('这台电脑没有检测到 Microsoft Edge WebView2 运行时。' + #13#10 +
           '程序仍可运行，但会改用浏览器显示界面。' + #13#10 +
           '如需独立窗口，请到微软官网安装 “WebView2 Runtime”（Windows 11 已自带）。',
           mbInformation, MB_OK);
end;
