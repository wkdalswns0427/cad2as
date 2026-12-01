@echo off
rem Start cad2as (Windows). Double-click this file.
setlocal
cd /d "%~dp0"
if exist .venv\Scripts\python.exe goto start
set PY=
echo Looking for Python 3.10 to 3.13 ...
for %%v in (3.11 3.12 3.13 3.10) do call :try py -%%v
for %%v in (3.11 3.12 3.13 3.10) do call :try python%%v
call :try python
call :try python3
for %%v in (311 312 313 310) do (
  call :try "%LocalAppData%\Programs\Python\Python%%v\python.exe"
  call :try "%ProgramFiles%\Python%%v\python.exe"
  call :try "%SystemDrive%\Python%%v\python.exe"
)
if not defined PY goto nopy
echo Using %PY%
echo First start: installing the CAD kernel (about 400 MB, a few minutes).
call %PY% -m venv .venv || goto fail
.venv\Scripts\python -m pip install -q --upgrade pip
.venv\Scripts\python -m pip install -q -r requirements.txt || goto fail
:start
rem Windows may refuse to load the CAD kernel (Smart App Control). Then try the older build once.
.venv\Scripts\python -c "import OCP.Bnd" >nul 2>&1 && goto run
echo The CAD kernel does not load. Trying the older build 7.9.3.1 ...
.venv\Scripts\python -m pip install -q cadquery-ocp-novtk==7.9.3.1 || goto nokernel
.venv\Scripts\python -c "import OCP.Bnd" || goto nokernel
echo The older build loads.
:run
.venv\Scripts\python -m cad2as %*
pause
exit /b
:nokernel
echo.
echo The CAD kernel could not be started. The reason is in the lines above.
echo If it says "Application Control policy has blocked this file", Windows does not trust
echo this build either: use cad2as on the Mac and open a STEP file exported from Inventor.
echo If it is a download error, check the internet connection and start this again.
pause
exit /b 1
:nopy
echo.
echo No usable Python found. cad2as needs 64-bit (x64) Python 3.10, 3.11, 3.12 or 3.13.
echo Newer, 32-bit and ARM64 versions are not used.
echo.
echo Found on this PC:
py --list 2>nul <nul
where python 2>nul
echo.
echo Get it at https://www.python.org/downloads/windows/
echo Take the newest 3.12 or 3.13 that has "Windows installer (64-bit)" and tick
echo "Add python.exe to PATH". Then start this file again.
pause
exit /b 1
:fail
rmdir /s /q .venv
echo Installing failed. Check the internet connection and start this again.
pause
exit /b 1

rem Keep the first Python that has the right version and is 64-bit (x64), the only kind the CAD kernel is built for.
:try
if defined PY exit /b 0
call %* -c "import sys,sysconfig; sys.exit(not ((3,10) <= sys.version_info[:2] <= (3,13) and sysconfig.get_platform() == 'win-amd64'))" >nul 2>&1 <nul && set PY=%*
exit /b 0
