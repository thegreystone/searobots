# Native Windows build driver for SeaRobots Viewer:
#   1. Auto-discovers Visual Studio C++ tools (via vswhere) and loads vcvars64.bat.
#   2. Auto-discovers Oracle GraalVM for JDK 25 (via GRAALVM_HOME or C:\Java\JDKs\graalvm-jdk-25*).
#   3. Compiles searobots-viewer.rc -> searobots-viewer.res with the current POM version.
#   4. Runs `mvn package -Pnative -DskipTests` (or `-Pnative,native-console` when -Console is set).
#   5. Stages searobots-viewer.exe + companion DLLs into installer\app\ and packs a portable .zip.
#   6. Optionally compiles the Inno Setup installer (-BuildInstaller).
#
# Usage:
#   .\scripts\build-native.ps1
#   .\scripts\build-native.ps1 -BuildInstaller
#   .\scripts\build-native.ps1 -Console

[CmdletBinding()]
param(
    [switch]$BuildInstaller,
    [switch]$Console,
    [string]$Iscc
)

# Use 'Continue' around native commands because Maven and native-image write progress to stderr;
# check $LASTEXITCODE explicitly after external tool invocations.
$ErrorActionPreference = 'Continue'

Set-Location (Join-Path $PSScriptRoot '..')

# ── 1. Locate Visual Studio C++ environment via vswhere ──────────────────────
$vswhere = "${env:ProgramFiles(x86)}\Microsoft Visual Studio\Installer\vswhere.exe"
$vcvars = $null
if (Test-Path $vswhere) {
    $vsInstall = & $vswhere -latest -products * -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath | Select-Object -First 1
    if ($vsInstall) {
        $candidate = Join-Path $vsInstall 'VC\Auxiliary\Build\vcvars64.bat'
        if (Test-Path $candidate) {
            $vcvars = $candidate
        }
    }
}
if (-not $vcvars) {
    Write-Host "Could not locate vcvars64.bat via vswhere.exe." -ForegroundColor Red
    Write-Host "Install Visual Studio (2022 or newer) with the 'Desktop development with C++' workload." -ForegroundColor Yellow
    exit 1
}

# ── 2. Locate GraalVM 25 ─────────────────────────────────────────────────────
$graalPath = $null
if ($env:GRAALVM_HOME -and (Test-Path (Join-Path $env:GRAALVM_HOME 'bin\native-image.cmd'))) {
    $graalPath = $env:GRAALVM_HOME
}
if (-not $graalPath -and (Test-Path 'C:\Java\JDKs')) {
    $graal = Get-ChildItem 'C:\Java\JDKs' -Directory -Filter 'graalvm-jdk-25*' -ErrorAction SilentlyContinue |
             Sort-Object Name -Descending |
             Select-Object -First 1
    if ($graal) {
        $graalPath = $graal.FullName
    }
}
if (-not $graalPath) {
    Write-Host "No GraalVM 25 installation found (checked `$env:GRAALVM_HOME and C:\Java\JDKs\graalvm-jdk-25*)." -ForegroundColor Red
    Write-Host "Install Oracle GraalVM for JDK 25 and set GRAALVM_HOME or extract under C:\Java\JDKs\." -ForegroundColor Yellow
    exit 1
}
Write-Host "Found GraalVM at $graalPath"

Write-Host "Loading Visual Studio x64 build environment ($vcvars)..."
$lines = & cmd /d /c "`"$vcvars`" >nul && set"
foreach ($line in $lines) {
    if ($line -match '^([^=]+)=(.*)$') {
        Set-Item -Path "env:$($Matches[1])" -Value $Matches[2]
    }
}

$env:JAVA_HOME    = $graalPath
$env:GRAALVM_HOME = $graalPath
$env:PATH         = "$graalPath\bin;$env:PATH"

# ── 3. Read project version and refresh Win32 .res ───────────────────────────
[xml]$pom = Get-Content 'pom.xml'
$version = $pom.project.version
$cleanVer = ($version -split '-')[0]
$verParts = $cleanVer.Split('.')
$verMajor = if ($verParts.Length -gt 0) { [int]$verParts[0] } else { 0 }
$verMinor = if ($verParts.Length -gt 1) { [int]$verParts[1] } else { 0 }
$verPatch = if ($verParts.Length -gt 2) { [int]$verParts[2] } else { 0 }

$rcCmd = Get-Command rc.exe -ErrorAction SilentlyContinue
if ($rcCmd) {
    Write-Host "Compiling Win32 version/icon resource for version $version..."
    & $rcCmd.Source /nologo `
        "/dSEAROBOTS_VER_MAJOR=$verMajor" `
        "/dSEAROBOTS_VER_MINOR=$verMinor" `
        "/dSEAROBOTS_VER_PATCH=$verPatch" `
        "/dSEAROBOTS_VER_STR=\`"$version\`"" `
        /fo 'searobots-viewer\src\windows\searobots-viewer.res' `
        'searobots-viewer\src\windows\searobots-viewer.rc'
    if ($LASTEXITCODE -ne 0) {
        Write-Host "rc.exe failed (exit $LASTEXITCODE)" -ForegroundColor Red
        exit $LASTEXITCODE
    }
}

# ── 4. Build GraalVM Native Image ────────────────────────────────────────────
$profiles = if ($Console) { 'native,native-console' } else { 'native' }
Write-Host "=== Building SeaRobots Viewer ($version, profiles: $profiles) ==="
& mvn -B package "-P$profiles" -DskipTests
if ($LASTEXITCODE -ne 0) {
    Write-Host "Maven native build failed (exit $LASTEXITCODE)" -ForegroundColor Red
    exit $LASTEXITCODE
}

# ── 5. Stage bundle into installer\app\ and create portable .zip ─────────────
$targetDir = 'searobots-viewer\target'
$exePath   = Join-Path $targetDir 'searobots-viewer.exe'
if (-not (Test-Path $exePath)) {
    Write-Host "Expected native executable not found at $exePath" -ForegroundColor Red
    exit 1
}

$stageDir = 'installer\app'
if (Test-Path $stageDir) {
    Remove-Item -Recurse -Force $stageDir
}
New-Item -ItemType Directory -Force $stageDir | Out-Null
Copy-Item -Force $exePath $stageDir
Copy-Item -Force (Join-Path $targetDir '*.dll') $stageDir

$zipPath = Join-Path $targetDir "searobots-viewer-$version-windows-x86_64.zip"
if (Test-Path $zipPath) {
    Remove-Item -Force $zipPath
}
Compress-Archive -Path (Join-Path $stageDir '*') -DestinationPath $zipPath -Force
Write-Host "Portable bundle: $zipPath"

# ── 6. Optional local Inno Setup installer build ─────────────────────────────
if ($BuildInstaller) {
    if (-not $Iscc) {
        $isccCandidates = @(
            'C:\Program Files (x86)\Inno Setup 6\ISCC.exe',
            "$env:LOCALAPPDATA\Programs\Inno Setup 6\ISCC.exe"
        )
        $Iscc = $isccCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
        if (-not $Iscc) {
            $cmd = Get-Command iscc -ErrorAction SilentlyContinue
            if ($cmd) { $Iscc = $cmd.Source }
        }
    }
    if (-not $Iscc -or -not (Test-Path $Iscc)) {
        Write-Host "Inno Setup 6 (ISCC.exe) not found. Install via 'winget install JRSoftware.InnoSetup' or https://jrsoftware.org/isdl.php" -ForegroundColor Red
        exit 1
    }
    Write-Host "=== Building Inno Setup installer ==="
    & $Iscc "/DMyVersion=$version" 'installer\searobots-viewer.iss'
    if ($LASTEXITCODE -ne 0) {
        Write-Host "Inno Setup compiler failed (exit $LASTEXITCODE)" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    Write-Host "Installer built: installer\Output\searobots-viewer-$version-windows-x86_64-setup.exe" -ForegroundColor Green
}
