; VibeReverb - Windows installer (Inno Setup 6).
;
; Build the Release configuration first (cmake --build build/vs2026 --config Release),
; then compile this script:  ISCC.exe installer\VibeReverb.iss
; The installer is written to build\installer\VibeReverb-<version>-Setup.exe.
;
; It installs, each as an optional component:
;   - the VST3 bundle in  C:\Program Files\Common Files\VST3
;   - the CLAP plug-in in C:\Program Files\Common Files\CLAP
;   - the standalone app in C:\Program Files\VibeOrgan\VibeReverb, with a Start menu entry
; plus the user guide, the patent notes and the licence. These are the standard
; folders that Windows hosts scan; they need administrator rights.

#define AppName      "VibeReverb"
#define AppVersion   "1.5.0"
#define AppPublisher "VibeOrgan"
#define AppURL       "https://github.com/pemaceelectro-cmd/VibeReverb"
#define OutDir       "..\build\vs2026\out"

[Setup]
; A fixed id, so that later versions upgrade this one in place.
AppId={{6B1F3C2E-7D4A-4E58-9B0C-2A9F5E6D1C47}
AppName={#AppName}
AppVersion={#AppVersion}
AppVerName={#AppName} {#AppVersion}
AppPublisher={#AppPublisher}
AppPublisherURL={#AppURL}
AppSupportURL={#AppURL}/issues
AppUpdatesURL={#AppURL}/releases
DefaultDirName={autopf}\{#AppPublisher}\{#AppName}
DefaultGroupName={#AppPublisher}\{#AppName}
DisableProgramGroupPage=yes
LicenseFile=..\LICENSE
OutputDir=..\build\installer
OutputBaseFilename={#AppName}-{#AppVersion}-Setup
SetupIconFile=..\plugin\resources\VibeReverb.ico
UninstallDisplayIcon={app}\{#AppName}.exe
Compression=lzma2/max
SolidCompression=yes
WizardStyle=modern
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
MinVersion=10.0
PrivilegesRequired=admin
VersionInfoVersion={#AppVersion}
VersionInfoCompany={#AppPublisher}
VersionInfoDescription={#AppName} installer

[Types]
Name: "full";   Description: "All formats"
Name: "custom"; Description: "Choose the formats"; Flags: iscustom

[Components]
Name: "vst3"; Description: "VST3 plug-in";   Types: full custom
Name: "clap"; Description: "CLAP plug-in";   Types: full custom
Name: "app";  Description: "Standalone app"; Types: full custom

[Files]
; VST3 bundle (the whole folder: binary and resources).
Source: "{#OutDir}\{#AppName}.vst3\*"; DestDir: "{commoncf64}\VST3\{#AppName}.vst3"; Components: vst3; \
  Flags: ignoreversion recursesubdirs createallsubdirs
Source: "{#OutDir}\{#AppName}.clap"; DestDir: "{commoncf64}\CLAP"; Components: clap; Flags: ignoreversion
Source: "{#OutDir}\{#AppName}.exe";  DestDir: "{app}"; Components: app; Flags: ignoreversion
; Documents, always installed.
Source: "..\docs\USER_GUIDE.md"; DestDir: "{app}"; DestName: "User guide.md"; Flags: ignoreversion
Source: "..\docs\PATENTS.md";    DestDir: "{app}"; DestName: "Patents.md";    Flags: ignoreversion
Source: "..\LICENSE";            DestDir: "{app}"; DestName: "LICENSE.txt";   Flags: ignoreversion
Source: "..\README.md";          DestDir: "{app}"; DestName: "README.md";     Flags: ignoreversion

[Icons]
Name: "{group}\{#AppName}";            Filename: "{app}\{#AppName}.exe"; Components: app
Name: "{group}\{#AppName} user guide"; Filename: "{#AppURL}/blob/main/docs/USER_GUIDE.md"
Name: "{group}\Uninstall {#AppName}";  Filename: "{uninstallexe}"

[Run]
Filename: "{app}\{#AppName}.exe"; Description: "Start the standalone app"; Components: app; \
  Flags: nowait postinstall skipifsilent unchecked

[Messages]
FinishedLabel=Setup has installed [name] on your computer.%n%nRescan the plug-ins in your host (DAW) to find VibeReverb.
