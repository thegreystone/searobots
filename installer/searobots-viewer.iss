; SeaRobots Viewer Windows installer (Inno Setup 6).
;
; Expects the native build output (signed in release builds) staged under installer\app\:
;   installer\app\searobots-viewer.exe
;   installer\app\*.dll
;
; Local build example:
;   scripts\build-native -BuildInstaller
; Release signing + installer build:
;   scripts\sign-release -Tag v0.1.5

#ifndef MyVersion
  #define MyVersion "0.1.5"
#endif

[Setup]
; Stable AppId — do NOT change so upgrades install cleanly over earlier versions.
AppId={{7E4A2D8B-5C19-4F63-8A2E-9D3C7B1F4E60}
AppName=SeaRobots Viewer
AppVersion={#MyVersion}
AppVerName=SeaRobots Viewer {#MyVersion}
AppPublisher=Marcus Hirt
AppPublisherURL=https://searobots.hirt.se/
AppSupportURL=https://github.com/thegreystone/searobots/issues
AppUpdatesURL=https://github.com/thegreystone/searobots/releases
DefaultDirName={autopf}\SeaRobots Viewer
DefaultGroupName=SeaRobots Viewer
DisableWelcomePage=no
DisableProgramGroupPage=yes
LicenseFile=..\LICENSE
OutputDir=Output
OutputBaseFilename=searobots-viewer-{#MyVersion}-windows-x86_64-setup
SetupIconFile=searobots.ico
UninstallDisplayIcon={app}\searobots-viewer.exe
Compression=lzma2
SolidCompression=yes
WizardStyle=modern dark
WizardBackColor=#061521
WizardImageFile=wizard-sidebar.png
WizardSmallImageFile=wizard-small.png
WizardImageBackColor=#040f19
WizardSmallImageBackColor=#061521
ArchitecturesAllowed=x64compatible
ArchitecturesInstallIn64BitMode=x64compatible
PrivilegesRequiredOverridesAllowed=dialog
ChangesAssociations=yes

[Languages]
Name: "english"; MessagesFile: "compiler:Default.isl"

[Messages]
WelcomeLabel1=Welcome to SeaRobots Viewer
WelcomeLabel2=This will install [name/ver] on your computer.%n%nSeaRobots Viewer replays .srl autonomous submarine combat logs in 3D and runs live matches locally with no Java installation required.

[Tasks]
Name: "fileassoc"; Description: "Associate .srl combat log files with SeaRobots Viewer"; GroupDescription: "File associations:"
Name: "desktopicon"; Description: "Create a desktop shortcut"; GroupDescription: "Additional icons:"; Flags: unchecked

[Files]
; Splash artwork placed first with dontcopy + noencryption so InitializeWizard extracts it instantaneously.
Source: "splash.png"; Flags: dontcopy noencryption
Source: "app\searobots-viewer.exe"; DestDir: "{app}"; Flags: ignoreversion
Source: "app\*.dll"; DestDir: "{app}"; Flags: ignoreversion
Source: "..\replays\headless-d.srl"; DestDir: "{app}\samples"; Flags: ignoreversion

[Icons]
Name: "{group}\SeaRobots Viewer"; Filename: "{app}\searobots-viewer.exe"
Name: "{group}\Sample Combat Log"; Filename: "{app}\searobots-viewer.exe"; Parameters: """{app}\samples\headless-d.srl"""
Name: "{group}\Uninstall SeaRobots Viewer"; Filename: "{uninstallexe}"
Name: "{autodesktop}\SeaRobots Viewer"; Filename: "{app}\searobots-viewer.exe"; Tasks: desktopicon

[Registry]
; HKA resolves to HKLM for administrative installs and HKCU for per-user installs.
Root: HKA; Subkey: "Software\Classes\.srl"; ValueType: string; ValueName: ""; ValueData: "SeaRobots.Replay"; Flags: uninsdeletevalue; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\.srl\OpenWithProgids"; ValueType: string; ValueName: "SeaRobots.Replay"; ValueData: ""; Flags: uninsdeletevalue; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\SeaRobots.Replay"; ValueType: string; ValueName: ""; ValueData: "SeaRobots Combat Log"; Flags: uninsdeletekey; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\SeaRobots.Replay\DefaultIcon"; ValueType: string; ValueName: ""; ValueData: "{app}\searobots-viewer.exe,0"; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\SeaRobots.Replay\shell\open"; ValueType: string; ValueName: "FriendlyAppName"; ValueData: "SeaRobots Viewer"; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\SeaRobots.Replay\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\searobots-viewer.exe"" ""%1"""; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\Applications\searobots-viewer.exe"; ValueType: string; ValueName: "FriendlyAppName"; ValueData: "SeaRobots Viewer"; Flags: uninsdeletekey; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\Applications\searobots-viewer.exe\SupportedTypes"; ValueType: string; ValueName: ".srl"; ValueData: ""; Tasks: fileassoc
Root: HKA; Subkey: "Software\Classes\Applications\searobots-viewer.exe\shell\open\command"; ValueType: string; ValueName: ""; ValueData: """{app}\searobots-viewer.exe"" ""%1"""; Tasks: fileassoc

[Run]
Filename: "{app}\searobots-viewer.exe"; Parameters: """{app}\samples\headless-d.srl"""; Description: "Launch SeaRobots Viewer (sample combat log)"; Flags: nowait postinstall skipifsilent

[Code]
type
  TMsg = record
    hwnd: HWND;
    message: UINT;
    wParam: LongInt;
    lParam: LongInt;
    time: DWORD;
    pt: TPoint;
  end;

const
  GWL_EXSTYLE = -20;
  WS_EX_LAYERED = $00080000;
  WS_EX_TOOLWINDOW = $00000080;
  LWA_ALPHA = $00000002;
  PM_REMOVE = $0001;
  SPLASH_FADE_IN_MS = 240;
  SPLASH_HOLD_MS = 1500;
  SPLASH_FADE_OUT_MS = 200;

var
  SplashDismissed: Boolean;

function GetWindowLong(hWnd: HWND; nIndex: Integer): LongInt;
  external 'GetWindowLongW@user32.dll stdcall';
function SetWindowLong(hWnd: HWND; nIndex: Integer; dwNewLong: LongInt): LongInt;
  external 'SetWindowLongW@user32.dll stdcall';
function SetLayeredWindowAttributes(hWnd: HWND; crKey: DWORD; bAlpha: Byte; dwFlags: DWORD): BOOL;
  external 'SetLayeredWindowAttributes@user32.dll stdcall';
function PeekMessage(var lpMsg: TMsg; hWnd: HWND; wMsgFilterMin, wMsgFilterMax, wRemoveMsg: UINT): BOOL;
  external 'PeekMessageW@user32.dll stdcall';
function TranslateMessage(const lpMsg: TMsg): BOOL;
  external 'TranslateMessage@user32.dll stdcall';
function DispatchMessage(const lpMsg: TMsg): LongInt;
  external 'DispatchMessageW@user32.dll stdcall';
function GetTickCount: DWORD;
  external 'GetTickCount@kernel32.dll stdcall';

procedure PumpMessages;
var
  Msg: TMsg;
begin
  while PeekMessage(Msg, 0, 0, 0, PM_REMOVE) do begin
    TranslateMessage(Msg);
    DispatchMessage(Msg);
  end;
end;

procedure SplashDismissClick(Sender: TObject);
begin
  SplashDismissed := True;
end;

procedure SplashKeyPress(Sender: TObject; var Key: Char);
begin
  if (Key = #27) or (Key = #13) or (Key = ' ') then
    SplashDismissed := True;
end;

procedure SiteLinkClick(Sender: TObject);
var
  ErrorCode: Integer;
begin
  ShellExecAsOriginalUser('open', 'https://searobots.hirt.se/', '', '', SW_SHOWNORMAL, ewNoWait, ErrorCode);
end;

procedure ShowSplashScreen;
var
  SplashForm: TForm;
  SplashImage: TBitmapImage;
  SplashPath: String;
  ExStyle: LongInt;
  StartTick, Elapsed: DWORD;
  Alpha: Integer;
begin
  ExtractTemporaryFile('splash.png');
  SplashPath := ExpandConstant('{tmp}\splash.png');
  if not FileExists(SplashPath) then
    Exit;

  SplashDismissed := False;
  SplashForm := TForm.Create(nil);
  try
    SplashForm.BorderStyle := bsNone;
    SplashForm.FormStyle := fsStayOnTop;
    SplashForm.Color := $190F04;
    SplashForm.ClientWidth := ScaleX(640);
    SplashForm.ClientHeight := ScaleY(360);
    SplashForm.Position := poScreenCenter;
    SplashForm.KeyPreview := True;
    SplashForm.OnKeyPress := @SplashKeyPress;
    SplashForm.OnClick := @SplashDismissClick;

    SplashImage := TBitmapImage.Create(SplashForm);
    SplashImage.Parent := SplashForm;
    SplashImage.Left := 0;
    SplashImage.Top := 0;
    SplashImage.Width := SplashForm.ClientWidth;
    SplashImage.Height := SplashForm.ClientHeight;
    SplashImage.Stretch := True;
    SplashImage.Cursor := crHand;
    SplashImage.OnClick := @SplashDismissClick;
    SplashImage.PngImage.LoadFromFile(SplashPath);

    ExStyle := GetWindowLong(SplashForm.Handle, GWL_EXSTYLE);
    SetWindowLong(SplashForm.Handle, GWL_EXSTYLE, ExStyle or WS_EX_LAYERED or WS_EX_TOOLWINDOW);
    SetLayeredWindowAttributes(SplashForm.Handle, 0, 0, LWA_ALPHA);

    SplashForm.Show;
    SplashForm.Update;

    StartTick := GetTickCount;
    while not SplashDismissed do begin
      Elapsed := GetTickCount - StartTick;
      if Elapsed >= SPLASH_FADE_IN_MS then
        Break;
      Alpha := (Integer(Elapsed) * 255) div SPLASH_FADE_IN_MS;
      if Alpha > 255 then
        Alpha := 255;
      SetLayeredWindowAttributes(SplashForm.Handle, 0, Alpha, LWA_ALPHA);
      PumpMessages;
      Sleep(12);
    end;
    SetLayeredWindowAttributes(SplashForm.Handle, 0, 255, LWA_ALPHA);

    StartTick := GetTickCount;
    while (not SplashDismissed) and ((GetTickCount - StartTick) < SPLASH_HOLD_MS) do begin
      PumpMessages;
      Sleep(15);
    end;

    StartTick := GetTickCount;
    while True do begin
      Elapsed := GetTickCount - StartTick;
      if Elapsed >= SPLASH_FADE_OUT_MS then
        Break;
      Alpha := 255 - ((Integer(Elapsed) * 255) div SPLASH_FADE_OUT_MS);
      if Alpha < 0 then
        Alpha := 0;
      SetLayeredWindowAttributes(SplashForm.Handle, 0, Alpha, LWA_ALPHA);
      PumpMessages;
      Sleep(12);
    end;

    SplashForm.Close;
  finally
    SplashForm.Free;
  end;
end;

procedure InitializeWizard;
var
  SiteLink: TNewStaticText;
begin
  SiteLink := TNewStaticText.Create(WizardForm);
  SiteLink.Parent := WizardForm;
  SiteLink.Caption := 'searobots.hirt.se';
  SiteLink.Cursor := crHand;
  SiteLink.OnClick := @SiteLinkClick;
  if not HighContrastActive then begin
    SiteLink.StyleElements := SiteLink.StyleElements - [seFont];
    SiteLink.Font.Color := StrToColor('#87e8e2');
  end;
  SiteLink.Left := WizardForm.ClientWidth - WizardForm.CancelButton.Left - WizardForm.CancelButton.Width;
  SiteLink.Top := WizardForm.CancelButton.Top + ((WizardForm.CancelButton.Height - SiteLink.Height) div 2);

  if not WizardSilent then
    ShowSplashScreen;
end;
