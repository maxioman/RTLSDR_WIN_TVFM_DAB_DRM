# Windows Build Script for RTL-SDR TV, Spectrum, DAB+ & DRM Analyser
# Auto-detects CMake/MSVC/MinGW/MSYS2, or bootstraps portable WinLibs GCC + CMake + Ninja
# into %LOCALAPPDATA%\RtlSdrToolchain (outside OneDrive) if no compiler is installed.

$ErrorActionPreference = "Stop"

Write-Host "=== Building RTL-SDR TV, Spectrum, DAB+ & DRM Analyser (Windows) ===" -ForegroundColor Cyan

function Add-ToPathIfExists([string]$dir) {
    if ($dir -and (Test-Path $dir)) {
        if (-not ($env:PATH -split ';' | Where-Object { $_ -ieq $dir })) {
            $env:PATH = "$dir;$env:PATH"
        }
        return $true
    }
    return $false
}

# 1. Search standard Windows toolchain locations before bootstrapping
$portableRoot = Join-Path $env:LOCALAPPDATA "RtlSdrToolchain"
$candidateBins = @(
    (Join-Path $portableRoot "mingw64\bin"),
    "C:\Program Files\CMake\bin",
    "C:\msys64\ucrt64\bin",
    "C:\msys64\mingw64\bin",
    "C:\mingw64\bin",
    "C:\Program Files\Microsoft Visual Studio\2022\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin",
    "C:\Program Files\Microsoft Visual Studio\2022\BuildTools\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin",
    "C:\Program Files (x86)\Microsoft Visual Studio\2022\BuildTools\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin"
)

foreach ($bin in $candidateBins) {
    if (-not (Get-Command cmake -ErrorAction SilentlyContinue)) {
        Add-ToPathIfExists $bin | Out-Null
    }
}

# Also check if a C++ compiler exists alongside cmake
$hasCompiler = (Get-Command g++ -ErrorAction SilentlyContinue) -or
               (Get-Command cl -ErrorAction SilentlyContinue) -or
               (Test-Path "C:\Program Files\Microsoft Visual Studio\2022") -or
               (Test-Path "C:\Program Files (x86)\Microsoft Visual Studio\2022")

# 2. If cmake or compiler is missing, bootstrap portable WinLibs MinGW-w64 + CMake + Ninja
if (-not (Get-Command cmake -ErrorAction SilentlyContinue) -or -not $hasCompiler) {
    $portableBin = Join-Path $portableRoot "mingw64\bin"
    if (-not (Test-Path (Join-Path $portableBin "cmake.exe"))) {
        Write-Host "CMake / C++ compiler not found in PATH." -ForegroundColor Yellow
        Write-Host "Downloading portable WinLibs MinGW-w64 (GCC + CMake + Ninja) to $portableRoot ..." -ForegroundColor Cyan

        New-Item -ItemType Directory -Path $portableRoot -Force | Out-Null
        $zipPath = Join-Path $portableRoot "winlibs.zip"
        $url = "https://github.com/brechtsanders/winlibs_mingw/releases/download/16.2.0posix-23.1.3-14.0.0-ucrt-r3/winlibs-x86_64-posix-seh-gcc-16.2.0-mingw-w64ucrt-14.0.0-r3.zip"

        & curl.exe -L --progress-bar -o $zipPath $url
        if ($LASTEXITCODE -ne 0 -or -not (Test-Path $zipPath)) {
            Write-Host "ERROR: Failed to download portable WinLibs toolchain." -ForegroundColor Red
            exit 1
        }

        Write-Host "Extracting toolchain (this takes ~15-30 seconds)..." -ForegroundColor Cyan
        Add-Type -AssemblyName System.IO.Compression.FileSystem
        [System.IO.Compression.ZipFile]::ExtractToDirectory($zipPath, $portableRoot)
        Remove-Item $zipPath -Force -ErrorAction SilentlyContinue
    }

    Add-ToPathIfExists $portableBin | Out-Null
}

$cmake = Get-Command cmake -ErrorAction SilentlyContinue
if (-not $cmake) {
    Write-Host "ERROR: cmake still not found after toolchain setup." -ForegroundColor Red
    exit 1
}

Write-Host "Using CMake: $($cmake.Source)" -ForegroundColor DarkCyan

$buildDir = "build_windows"
$genArgs = @()

if (Get-Command ninja -ErrorAction SilentlyContinue) {
    $genArgs = @("-G", "Ninja")
} elseif (Get-Command mingw32-make -ErrorAction SilentlyContinue) {
    $genArgs = @("-G", "MinGW Makefiles")
}

# If an existing CMakeCache points to a different or stale compiler path, clean the cache cleanly
$cacheFile = Join-Path $buildDir "CMakeCache.txt"
if (Test-Path $cacheFile) {
    $cachedCompiler = Select-String -Path $cacheFile -Pattern "^CMAKE_CXX_COMPILER:FILEPATH=(.+)$" | ForEach-Object { $_.Matches[0].Groups[1].Value }
    $currentGxx = Get-Command g++ -ErrorAction SilentlyContinue
    $stale = ($cachedCompiler -and -not (Test-Path $cachedCompiler))
    $mismatch = ($cachedCompiler -and $currentGxx -and ((Resolve-Path $cachedCompiler -ErrorAction SilentlyContinue).Path -ine $currentGxx.Source))
    if ($stale -or $mismatch) {
        Write-Host "Cleaning CMake cache for new compiler toolchain..." -ForegroundColor Yellow
        Remove-Item $buildDir -Recurse -Force
    }
}

& cmake -B $buildDir -S . @genArgs -DCMAKE_BUILD_TYPE=Release
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

& cmake --build $buildDir --config Release --parallel
if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

Write-Host ""
Write-Host "=== Build Succeeded! ===" -ForegroundColor Green
if (Test-Path "$buildDir\Release\RtlSdrTvSpectrum.exe") {
    Write-Host "Executable: .\$buildDir\Release\RtlSdrTvSpectrum.exe"
} else {
    Write-Host "Executable: .\$buildDir\RtlSdrTvSpectrum.exe"
}
