@echo off
setlocal
set "GIT=C:\Users\a5220\AppData\Local\Programs\Git\cmd\git.exe"
cd /d "D:\allen\FW" || goto fail

echo [1/2] Fetching from GitHub...
"%GIT%" fetch origin
if errorlevel 1 goto fail

echo [2/2] Merging latest code into local...
"%GIT%" pull --no-rebase origin main
if errorlevel 1 goto fail

echo.
echo [OK] Download done. Local code is up to date.
pause
exit /b 0

:fail
echo.
echo [ERROR] Download failed, see messages above.
pause
exit /b 1
