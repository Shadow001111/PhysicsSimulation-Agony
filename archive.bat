@echo off
setlocal
cd /d "%~dp0"

set "rarPath=%ProgramFiles%\WinRAR\Rar.exe"
set "archiveName=AGONY.rar"
set "sourceFolders=App2D App3D Lib2D\PS_AGONY2D Lib3D\PS_AGONY3D CommonProj"
set "excludedFiles=-x*.vcxproj -x*.filters -x*.user"
set "excludedFolders=-x*\x64 -x*\x64\* -x*\x86 -x*\x86\*"

if exist "%archiveName%" del "%archiveName%"

"%rarPath%" a -m5 -ed "%archiveName%" %sourceFolders% %excludedFiles% %excludedFolders%

if errorlevel 1 (
    echo Archiving failed or finished with warnings.
    pause
)