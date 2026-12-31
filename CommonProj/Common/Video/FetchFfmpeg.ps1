# Downloads a pinned FFmpeg build once and copies it next to the application.
param(
    [Parameter(Mandatory)]
    [string]$OutputDirectory
)

$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$release = 'autobuild-2026-11-30-12-45'
$package = 'ffmpeg-n9.1-7-gb19b76de55-win64-gpl-shared-9.1'
$checksum = '65b78c3dd8e2885e1ac98f8ff39ae04fde4d88e9373fe30f24b87a4644ff3df4'

$destination = Join-Path $OutputDirectory 'ffmpeg'
$stamp = Join-Path $destination "$package.stamp"
if (Test-Path $stamp)
{
    return
}

$cache = Join-Path $env:LOCALAPPDATA 'AGONY\ffmpeg'
$extracted = Join-Path $cache $package

if (-not (Test-Path (Join-Path $extracted 'bin\ffmpeg.exe')))
{
    New-Item -ItemType Directory -Force $cache | Out-Null
    $archive = Join-Path $cache "$package.zip"

    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    Invoke-WebRequest -UseBasicParsing "https://github.com/BtbN/FFmpeg-Builds/releases/download/$release/$package.zip" -OutFile $archive

    if ((Get-FileHash $archive -Algorithm SHA256).Hash -ne $checksum)
    {
        Remove-Item $archive
        throw 'FFmpeg archive checksum mismatch.'
    }

    Expand-Archive $archive $cache -Force
    Remove-Item $archive
}

New-Item -ItemType Directory -Force $destination | Out-Null
Copy-Item (Join-Path $extracted 'bin\ffmpeg.exe'), (Join-Path $extracted 'bin\*.dll'), (Join-Path $extracted 'LICENSE.txt') $destination -Force
New-Item -ItemType File -Force $stamp | Out-Null
