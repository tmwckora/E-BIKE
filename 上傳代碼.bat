@echo off
setlocal
set "GIT=C:\Users\a5220\AppData\Local\Programs\Git\cmd\git.exe"
cd /d "D:\allen\FW" || goto fail

echo [1/3] Staging changes...
"%GIT%" add -A

"%GIT%" diff --cached --quiet
if errorlevel 1 goto commit
echo No changes to commit.
goto push

:commit
echo [2/3] Committing...
"%GIT%" commit -m "auto update %date%"
if errorlevel 1 goto fail

:push
echo [3/3] Pushing to GitHub...
"%GIT%" push origin main
if errorlevel 1 goto fail

echo.
echo [OK] Upload done.
pause
exit /b 0

:fail
echo.
echo [ERROR] Upload failed, see messages above.
pause
exit /b 1
