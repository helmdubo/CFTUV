@echo off
setlocal
set "FIELD_BLENDER=%ProgramFiles%\Blender Foundation\Blender 4.5\blender.exe"
if exist "%FIELD_BLENDER%" goto run
for /f "delims=" %%B in ('where blender.exe 2^>nul') do set "FIELD_BLENDER=%%B"
if not exist "%FIELD_BLENDER%" (
  echo Blender 4.5 was not found. Set its path in this launcher.
  pause
  exit /b 1
)
:run
set "FIELD_TEMP=%TEMP%\CFTUV-building-002"
if not exist "%FIELD_TEMP%" mkdir "%FIELD_TEMP%"
if exist "%FIELD_TEMP%\" (
  set "TEMP=%FIELD_TEMP%"
  set "TMP=%FIELD_TEMP%"
)
start "" "%FIELD_BLENDER%" --factory-startup "%~dp0building_002_weighted_normals.blend" --python "%~dp0controls.py"
