@echo off
setlocal EnableExtensions DisableDelayedExpansion

rem Launches the interactive SeaRobots Hollywood Explosion Lab (or runs --capture / --video batch modes).
rem Builds searobots-viewer unless --skip-build is passed.

for %%I in ("%~dp0..") do set "REPO_ROOT=%%~fI"
set "VIEWER_TARGET=%REPO_ROOT%\searobots-viewer\target"

set "SKIP_BUILD=0"
set "HAS_VIDEO=0"
set "HAS_FFMPEG=0"
set "LAB_ARGS="

:parse_args
if "%~1"=="" if [%1]==[] goto :args_done
if /i "%~1"=="--skip-build" (
    set "SKIP_BUILD=1"
    shift
    goto :parse_args
)
if /i "%~1"=="--video" set "HAS_VIDEO=1"
if /i "%~1"=="--ffmpeg" set "HAS_FFMPEG=1"
set LAB_ARGS=%LAB_ARGS% "%~1"
shift
goto :parse_args

:args_done
set "JAVA_EXE="
if defined JAVA_HOME (
    set "JH=%JAVA_HOME:"=%"
    call :resolve_java_home
)
if not defined JAVA_EXE (
    for /f "delims=" %%J in ('where java.exe 2^>nul') do (
        if not defined JAVA_EXE set "JAVA_EXE=%%J"
    )
)
if not defined JAVA_EXE (
    >&2 echo Error: Java 25 or newer was not found. Set JAVA_HOME or add java.exe to PATH.
    exit /b 1
)

if "%SKIP_BUILD%"=="1" goto :find_jar

set "MVN_CMD="
if exist "%REPO_ROOT%\mvnw.cmd" (
    set "MVN_CMD=%REPO_ROOT%\mvnw.cmd"
) else (
    for /f "delims=" %%M in ('where mvn.cmd 2^>nul') do (
        if not defined MVN_CMD set "MVN_CMD=%%M"
    )
)
if defined MVN_CMD goto :run_build
>&2 echo Error: Maven (mvn.cmd) was not found on PATH. Install Maven 3.9+ or pass --skip-build.
exit /b 1

:run_build
echo Building SeaRobots Viewer...
pushd "%REPO_ROOT%"
call "%MVN_CMD%" package -DskipTests -pl searobots-viewer -am
set "MVN_EXIT=%ERRORLEVEL%"
popd
if not "%MVN_EXIT%"=="0" exit /b %MVN_EXIT%

:find_jar
set "VIEWER_JAR="
if exist "%VIEWER_TARGET%" (
    for /f "delims=" %%F in ('dir /b /o-d "%VIEWER_TARGET%\searobots-viewer-*-standalone.jar" 2^>nul') do (
        if not defined VIEWER_JAR set "VIEWER_JAR=%VIEWER_TARGET%\%%F"
    )
)
if not defined VIEWER_JAR (
    >&2 echo Error: Could not find searobots-viewer-*-standalone.jar in "%VIEWER_TARGET%".
    exit /b 1
)

rem -- Locate ffmpeg if rendering a video (the same search as showreel.cmd) --
if "%HAS_VIDEO%"=="0" goto :run
if "%HAS_FFMPEG%"=="1" goto :run

set "FOUND_FFMPEG="
if defined FFMPEG (
    set "FFMPEG_UNQUOTED=%FFMPEG:"=%"
    call :check_env_ffmpeg
)
if defined FOUND_FFMPEG goto :run

for /f "delims=" %%F in ('where ffmpeg.exe 2^>nul') do (
    if not defined FOUND_FFMPEG set "FOUND_FFMPEG=%%F"
)
if defined FOUND_FFMPEG goto :run

rem Check common Windows package manager install locations (e.g. winget before terminal restart)
if defined LOCALAPPDATA if exist "%LOCALAPPDATA%\Microsoft\WinGet\Links\ffmpeg.exe" (
    set "FOUND_FFMPEG=%LOCALAPPDATA%\Microsoft\WinGet\Links\ffmpeg.exe"
)
if not defined FOUND_FFMPEG if defined USERPROFILE if exist "%USERPROFILE%\scoop\shims\ffmpeg.exe" (
    set "FOUND_FFMPEG=%USERPROFILE%\scoop\shims\ffmpeg.exe"
)
if not defined FOUND_FFMPEG if defined ProgramData if exist "%ProgramData%\chocolatey\bin\ffmpeg.exe" (
    set "FOUND_FFMPEG=%ProgramData%\chocolatey\bin\ffmpeg.exe"
)
if not defined FOUND_FFMPEG if defined LOCALAPPDATA if exist "%LOCALAPPDATA%\Microsoft\WinGet\Packages" (
    for /d %%D in ("%LOCALAPPDATA%\Microsoft\WinGet\Packages\*FFmpeg*") do (
        if not defined FOUND_FFMPEG (
            for /f "delims=" %%F in ('dir /b /s "%%D\ffmpeg.exe" 2^>nul') do (
                if not defined FOUND_FFMPEG set "FOUND_FFMPEG=%%F"
            )
        )
    )
)

if not defined FOUND_FFMPEG goto :warn_no_ffmpeg
set "FFMPEG=%FOUND_FFMPEG%"
echo Found ffmpeg: "%FOUND_FFMPEG%"
goto :run

:warn_no_ffmpeg
>&2 echo Warning: ffmpeg was not found on PATH or in FFMPEG.
>&2 echo The explosion reel will be written as PNG frames instead of an MP4 video.
>&2 echo Install ffmpeg with: winget install Gyan.FFmpeg
>&2 echo Or pass --ffmpeg PATH or set the FFMPEG environment variable.
>&2 echo.

:run
if not defined EXPLOSION_JVM_OPTS set "EXPLOSION_JVM_OPTS=-XX:+UseZGC -Xmx3g"
"%JAVA_EXE%" %EXPLOSION_JVM_OPTS% -cp "%VIEWER_JAR%" se.hirt.searobots.viewer.ExplosionScene %LAB_ARGS%
exit /b %ERRORLEVEL%

:resolve_java_home
if not defined JH exit /b 0
if "%JH:~-1%"=="\" set "JH=%JH:~0,-1%"
if exist "%JH%\bin\java.exe" set "JAVA_EXE=%JH%\bin\java.exe"
exit /b 0

:check_env_ffmpeg
if not defined FFMPEG_UNQUOTED exit /b 0
if exist "%FFMPEG_UNQUOTED%" (
    set "FOUND_FFMPEG=%FFMPEG_UNQUOTED%"
) else (
    >&2 echo Warning: FFMPEG environment variable points to a missing file: "%FFMPEG_UNQUOTED%".
)
exit /b 0
