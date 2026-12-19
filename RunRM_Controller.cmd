@echo off
call "%~dp0RunRM.cmd" --controller %*
exit /b %ERRORLEVEL%
