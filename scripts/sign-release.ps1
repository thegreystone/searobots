# Windows Authenticode code-signing + Inno Setup packaging for SeaRobots Viewer (Certum SimplySign).
#
# Supports two modes:
#
#   1. Post-release mode (-Tag vX.Y.Z):
#      - Downloads unsigned searobots-viewer-<ver>-windows-x86_64.zip from the GitHub release.
#      - Signs searobots-viewer.exe and any unsigned SubstrateVM shim DLLs (java.dll, jvm.dll)
#        with your Certum SimplySign cert, while preserving Oracle's valid signatures on JDK DLLs.
#      - Repacks the signed portable searobots-viewer-<ver>-windows-x86_64.zip.
#      - Builds the Inno Setup installer around the *signed* binaries so installed files in
#        Program Files are all Authenticode-signed (including Smart App Control DLL checks).
#      - Signs searobots-viewer-<ver>-windows-x86_64-setup.exe.
#      - Uploads both the signed .zip (clobbering the unsigned one) and the signed -setup.exe
#        to the GitHub release.
#
#   2. Local mode (-Local):
#      - Signs the locally built searobots-viewer\target\ native binaries in installer\app\,
#        packs a signed portable .zip, builds the Inno Setup installer, and signs the installer
#        locally without touching GitHub Releases.
#
# Why signing happens locally rather than in CI:
#   Certum cloud code-signing requires SimplySign Desktop + mobile OTP approval, which has no
#   clean unattended path on headless GitHub-hosted Windows runners. Building the installer here
#   around already-signed binaries ensures the installed files on user machines are signed too.
#
# Preconditions:
#   - SimplySign Desktop logged in (certificate visible in Cert:\CurrentUser\My).
#   - Inno Setup 6 installed (C:\Program Files (x86)\Inno Setup 6 or %LOCALAPPDATA%\Programs\Inno Setup 6).
#   - Windows SDK signtool.exe installed (auto-detected under Windows Kits 10).
#   - gh CLI authenticated against thegreystone/searobots (for -Tag mode).
#   - $env:CERTUM_SIGN_THUMBPRINT set to the SHA1 thumbprint of the Certum
#     cert (or -Thumbprint passed).

[CmdletBinding(DefaultParameterSetName = 'Release')]
param(
    [Parameter(Mandatory, ParameterSetName = 'Release')]
    [string]$Tag,

    [Parameter(Mandatory, ParameterSetName = 'Local')]
    [switch]$Local,

    [string]$Thumbprint = $env:CERTUM_SIGN_THUMBPRINT,

    [string]$SignTool,

    [string]$Iscc,

    [string]$TimestampUrl = 'http://time.certum.pl'
)

$ErrorActionPreference = 'Stop'

Set-Location (Join-Path $PSScriptRoot '..')

if (-not $Thumbprint) {
    throw "No certificate thumbprint specified. Set `$env:CERTUM_SIGN_THUMBPRINT or pass -Thumbprint."
}
$Thumbprint = ($Thumbprint -replace '\s', '').ToUpperInvariant()

if (-not $SignTool) {
    $SignTool = Get-ChildItem 'C:\Program Files (x86)\Windows Kits\10\bin' -Recurse -Filter signtool.exe -ErrorAction SilentlyContinue |
        Where-Object { $_.FullName -match '\\x64\\' } |
        Sort-Object FullName -Descending |
        Select-Object -First 1 -ExpandProperty FullName
    if (-not $SignTool) {
        throw "signtool.exe not found under 'C:\Program Files (x86)\Windows Kits\10\bin'. Install the Windows SDK or pass -SignTool."
    }
}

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
    if (-not $Iscc) {
        throw "Inno Setup 6 compiler (ISCC.exe) not found. Install Inno Setup 6 (winget install JRSoftware.InnoSetup, or https://jrsoftware.org/isdl.php) or pass -Iscc."
    }
}
elseif (-not (Test-Path $Iscc)) {
    throw "Inno Setup compiler not found at '$Iscc'."
}

# Verify SimplySign Desktop is authenticated before doing any work.
$cert = Get-ChildItem Cert:\CurrentUser\My | Where-Object { $_.Thumbprint -eq $Thumbprint }
if (-not $cert) {
    throw "Certificate $Thumbprint not found in Cert:\CurrentUser\My. Open SimplySign Desktop and log in (OTP from mobile app), then retry."
}

function Invoke-SignAndVerify([string]$path, [string]$label) {
    Write-Host ""
    Write-Host "Signing $label..."
    & $SignTool sign /tr $TimestampUrl /td sha256 /fd sha256 /sha1 $Thumbprint $path
    if ($LASTEXITCODE -ne 0) {
        throw "signtool failed for $label (exit $LASTEXITCODE)"
    }

    $sig = Get-AuthenticodeSignature $path
    if ($sig.Status -ne 'Valid') {
        throw "Signature on $label is $($sig.Status): $($sig.StatusMessage)"
    }
    if (-not $sig.TimeStamperCertificate) {
        throw "Signature on $label has no counter-signature timestamp -- without it, the signature expires with the certificate."
    }
    Write-Host "  Subject:    $($sig.SignerCertificate.Subject)"
    Write-Host "  Timestamp:  $($sig.TimeStamperCertificate.Subject)"
}

function Sign-StageDirectory([string]$dir) {
    $exe = Join-Path $dir 'searobots-viewer.exe'
    if (-not (Test-Path $exe)) {
        throw "searobots-viewer.exe not found in '$dir'."
    }
    Invoke-SignAndVerify $exe 'searobots-viewer.exe'

    # Sign any unsigned companion DLLs (SubstrateVM generates unsigned java.dll and jvm.dll shims,
    # while Oracle's AWT/freetype/fontmanager DLLs already carry Oracle's valid signature).
    Get-ChildItem $dir -Filter '*.dll' | Sort-Object Name | ForEach-Object {
        $existing = Get-AuthenticodeSignature $_.FullName
        if ($existing.Status -eq 'Valid' -and $existing.TimeStamperCertificate) {
            Write-Host "Keeping existing valid signature on $($_.Name) ($($existing.SignerCertificate.Subject))"
        }
        else {
            Invoke-SignAndVerify $_.FullName $_.Name
        }
    }
}

if ($Local) {
    [xml]$pom = Get-Content 'pom.xml'
    $version = $pom.project.version
}
else {
    $version = $Tag -replace '^v', ''
}

$zipName   = "searobots-viewer-$version-windows-x86_64.zip"
$setupName = "searobots-viewer-$version-windows-x86_64-setup.exe"
$stageDir  = 'installer\app'

$workdir = New-Item -ItemType Directory -Path (Join-Path $env:TEMP "searobots-sign-$version-$(Get-Random)") -Force
Write-Host "Working in: $workdir"

try {
    if (Test-Path $stageDir) {
        Remove-Item -Recurse -Force $stageDir
    }
    New-Item -ItemType Directory -Force $stageDir | Out-Null

    if ($Local) {
        $targetDir = 'searobots-viewer\target'
        if (-not (Test-Path (Join-Path $targetDir 'searobots-viewer.exe'))) {
            throw "Local native build not found at $targetDir\searobots-viewer.exe. Run .\scripts\build-native.ps1 first."
        }
        Copy-Item -Force (Join-Path $targetDir 'searobots-viewer.exe') $stageDir
        Copy-Item -Force (Join-Path $targetDir '*.dll') $stageDir
        $signedZipOut = Join-Path $targetDir $zipName
    }
    else {
        Write-Host "Downloading unsigned $zipName from GitHub release $Tag..."
        gh release download $Tag --pattern $zipName --dir $workdir
        if ($LASTEXITCODE -ne 0) {
            throw "gh release download failed for $zipName (exit $LASTEXITCODE)"
        }
        $downloadedZip = Join-Path $workdir $zipName
        Expand-Archive -Path $downloadedZip -DestinationPath $stageDir -Force
        $signedZipOut = $downloadedZip
    }

    # ── Sign executable + unsigned shim DLLs ─────────────────────────────────
    Sign-StageDirectory $stageDir

    # ── Repack portable .zip with signed binaries ────────────────────────────
    Write-Host ""
    Write-Host "Packing signed portable archive $zipName..."
    if (Test-Path $signedZipOut) {
        Remove-Item -Force $signedZipOut
    }
    Compress-Archive -Path (Join-Path $stageDir '*') -DestinationPath $signedZipOut -Force

    # ── Build Inno Setup installer wrapping the signed binaries ──────────────
    Write-Host ""
    Write-Host "Building Inno Setup installer wrapping signed binaries..."
    & $Iscc "/DMyVersion=$version" 'installer\searobots-viewer.iss'
    if ($LASTEXITCODE -ne 0) {
        throw "Inno Setup compiler failed (exit $LASTEXITCODE)"
    }
    $setupBuilt = Join-Path 'installer\Output' $setupName
    if (-not (Test-Path $setupBuilt)) {
        throw "Inno Setup finished, but '$setupBuilt' was not found."
    }

    # ── Sign the installer itself ────────────────────────────────────────────
    Invoke-SignAndVerify $setupBuilt $setupName

    if (-not $Local) {
        Write-Host ""
        Write-Host "Uploading signed artifacts back to GitHub release $Tag..."
        gh release upload $Tag $signedZipOut --clobber
        if ($LASTEXITCODE -ne 0) {
            throw "gh release upload failed for $zipName (exit $LASTEXITCODE)"
        }
        gh release upload $Tag $setupBuilt --clobber
        if ($LASTEXITCODE -ne 0) {
            throw "gh release upload failed for $setupName (exit $LASTEXITCODE)"
        }

        Write-Host ""
        Write-Host "Done. Release $Tag now has:" -ForegroundColor Green
        Write-Host "  - $zipName    (portable bundle with signed binaries)"
        Write-Host "  - $setupName  (signed installer wrapping signed binaries)"
    }
    else {
        Write-Host ""
        Write-Host "Done. Local signed artifacts:" -ForegroundColor Green
        Write-Host "  - $signedZipOut"
        Write-Host "  - $setupBuilt"
    }
}
finally {
    Remove-Item -Recurse -Force $workdir -ErrorAction SilentlyContinue
}
