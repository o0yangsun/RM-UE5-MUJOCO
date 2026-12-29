@echo off
setlocal
set "PY=%RM_PYTHON%"
if not defined PY if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if not defined PY if exist "%USERPROFILE%\anaconda3\envs\rmuc2027\python.exe" set "PY=%USERPROFILE%\anaconda3\envs\rmuc2027\python.exe"
if not defined PY set "PY=python"
pushd "%~dp0"
if not exist "ue\RMUe\Content\RMTraining\field25.bin" (
  "%PY%" -B -X utf8 tools\bake_field.py
  if errorlevel 1 goto fail
)
for %%T in (controller_checks arm_alignment handling_checks resource_checks assembly_checks practice_checks chassis_checks practice_loopback core_clearance heavy_checks match_checks drill_checks opponent_checks sync_checks arm_exchange) do (
  "%PY%" -B -X utf8 "verify\%%T.py"
  if errorlevel 1 goto fail
)
echo All current checks passed.
popd
pause
exit /b 0
:fail
popd
pause
exit /b 1
