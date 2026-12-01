@echo off
rem Start cad2as (Windows). Double-click this file.
cd /d "%~dp0"
if exist .venv\Scripts\python.exe goto start
set PY=
for %%v in (3.11 3.12 3.13 3.10) do if not defined PY (py -%%v -c "import sys" >nul 2>&1 && set PY=py -%%v)
if not defined PY goto nopy
echo First start: installing the CAD kernel (about 400 MB, a few minutes).
%PY% -m venv .venv || goto fail
.venv\Scripts\python -m pip install -q --upgrade pip
.venv\Scripts\python -m pip install -q -r requirements.txt || goto fail
:start
.venv\Scripts\python -m cad2as %*
pause
exit /b
:nopy
echo cad2as needs Python 3.10 to 3.13. Install it from python.org and start this again.
pause
exit /b 1
:fail
rmdir /s /q .venv
echo Installing failed. Check the internet connection and start this again.
pause
exit /b 1
