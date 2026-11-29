@echo off
setlocal
if exist "%~dp0build_windows\RtlSdrTvSpectrum.exe" (
    cd /d "%~dp0build_windows"
    start "" "%~dp0build_windows\RtlSdrTvSpectrum.exe"
) else if exist "%~dp0build_windows\Release\RtlSdrTvSpectrum.exe" (
    cd /d "%~dp0build_windows\Release"
    start "" "%~dp0build_windows\Release\RtlSdrTvSpectrum.exe"
) else (
    echo Executable not found. Running build_windows.bat first...
    call "%~dp0build_windows.bat"
    if exist "%~dp0build_windows\RtlSdrTvSpectrum.exe" (
        cd /d "%~dp0build_windows"
        start "" "%~dp0build_windows\RtlSdrTvSpectrum.exe"
    )
)
endlocal
