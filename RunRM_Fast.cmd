@echo off
call "%~dp0RunRM.cmd" --fast %*
exit /b %ERRORLEVEL%
