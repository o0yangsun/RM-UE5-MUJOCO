@echo off
setlocal
set "PY=%RM_PYTHON%"
if not defined PY if exist "%~dp0.venv\Scripts\python.exe" set "PY=%~dp0.venv\Scripts\python.exe"
if not defined PY if exist "%USERPROFILE%\anaconda3\envs\rmuc2027\python.exe" set "PY=%USERPROFILE%\anaconda3\envs\rmuc2027\python.exe"
if not defined PY set "PY=python"
"%PY%" -B -X utf8 "%~dp0tools\build_ue.py" %*
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" pause
exit /b %RC%
