# Build (if needed) with g++ and launch F1 Hotlap on Windows. Extra arguments are passed to the game.
# If g++ isn't on PATH, a portable MinGW-w64 g++ (WinLibs) is downloaded into tools\ - no admin
# rights or installer needed. SDL2's MinGW development files are downloaded there too.
# Run with:  powershell -ExecutionPolicy Bypass -File run.ps1
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'  # the progress bar makes Invoke-WebRequest very slow
[Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12  # Windows PowerShell 5.1

Set-Location $PSScriptRoot

$gccUrl = 'https://github.com/brechtsanders/winlibs_mingw/releases/download/16.2.0posix-23.1.3-14.0.0-ucrt-r3/winlibs-x86_64-posix-seh-gcc-16.2.0-mingw-w64ucrt-14.0.0-r3.zip'
$sdlUrl = 'https://github.com/libsdl-org/SDL/releases/download/release-2.32.10/SDL2-devel-2.32.10-mingw.zip'
$tools = Join-Path $PSScriptRoot 'tools'
$src = 'src\main.cpp'
$bin = 'build\f1_hotlap.exe'  # save files live next to the binary, so keep it in build\

# Download a zip and unpack it into tools\<name>. A half-finished download or unpack is
# never left under the final name, so an interrupted run just starts that step again.
function Get-Zip([string]$url, [string]$name) {
    $dest = Join-Path $tools $name
    if (Test-Path $dest) { return $dest }
    New-Item -ItemType Directory -Force $tools | Out-Null
    $zip = Join-Path $tools "$name.zip"
    $tmp = "$dest.part"
    Write-Host "Downloading $name from $url"
    Invoke-WebRequest -Uri $url -OutFile "$zip.part" -UseBasicParsing
    Move-Item -Force "$zip.part" $zip
    Write-Host "Unpacking $name"
    if (Test-Path $tmp) { Remove-Item -Recurse -Force $tmp }
    Add-Type -AssemblyName System.IO.Compression.FileSystem  # much faster than Expand-Archive
    [IO.Compression.ZipFile]::ExtractToDirectory($zip, $tmp)
    Move-Item $tmp $dest
    Remove-Item $zip
    return $dest
}

# Use g++ from PATH if there is one, otherwise a downloaded copy.
$gpp = Get-Command g++ -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty Source
if (-not $gpp) {
    $gcc = Get-Zip $gccUrl 'mingw'
    $gpp = Get-ChildItem $gcc -Recurse -Filter g++.exe | Where-Object { $_.Directory.Name -eq 'bin' } |
        Select-Object -First 1 -ExpandProperty FullName
    if (-not $gpp) { throw "g++.exe not found in $gcc - delete that folder and run again" }
}
$gccBin = Split-Path $gpp
$env:PATH = "$gccBin;$env:PATH"  # g++ runs helper programs and DLLs from its own folder

$sdlRoot = Get-Zip $sdlUrl 'SDL2'
$sdl = Get-ChildItem $sdlRoot -Recurse -Directory -Filter x86_64-w64-mingw32 | Select-Object -First 1 -ExpandProperty FullName
if (-not $sdl) { throw "SDL2 files not found in $sdlRoot - delete that folder and run again" }

# Rebuild when the binary is missing or older than the source or this script.
$binTime = if (Test-Path $bin) { (Get-Item $bin).LastWriteTime } else { [datetime]::MinValue }
if ((Get-Item $src).LastWriteTime -gt $binTime -or (Get-Item $PSCommandPath).LastWriteTime -gt $binTime) {
    Write-Host "Building $bin with $gpp"
    New-Item -ItemType Directory -Force build | Out-Null
    # _USE_MATH_DEFINES: MinGW hides M_PI under -std=c++17. Static libgcc/libstdc++ so the
    # game doesn't need the compiler's DLLs; SDL2main supplies WinMain for SDL's main().
    & $gpp -std=c++17 -O2 -Wall -Wextra -D_USE_MATH_DEFINES "-I$sdl\include\SDL2" $src -o $bin `
        "-L$sdl\lib" -lmingw32 -lSDL2main -lSDL2 -static-libgcc -static-libstdc++
    if ($LASTEXITCODE -ne 0) { throw "Build failed" }
}

# The game needs SDL2.dll, and with posix-thread g++ builds also libwinpthread-1.dll, next to it.
foreach ($dll in @("$sdl\bin\SDL2.dll", "$gccBin\libwinpthread-1.dll")) {
    if ((Test-Path $dll) -and -not (Test-Path (Join-Path 'build' (Split-Path $dll -Leaf)))) {
        Copy-Item $dll build
    }
}

& ".\$bin" @args
exit $LASTEXITCODE
