@echo off
rem Live shooter tuning with NO gamepad.
rem Start "Shooter Empirical Runner" on the robot first. Then run this on the PC (on the hub's WiFi or USB):
rem it opens shooter_settings.txt in Notepad. Change numbers, SAVE, CLOSE Notepad: they're sent to the hub and
rem the runner uses them within half a second. Press Enter to edit again, Q + Enter to quit.
setlocal
set "ADB=%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe"
if not exist "%ADB%" (
  echo Could not find adb at %ADB%
  echo Is Android Studio's SDK somewhere else? Find platform-tools\adb.exe and drag it here, then Enter:
  set /p "ADB="
)
set "ADB=%ADB:"=%"
set "F=%USERPROFILE%\MICHAEL-files\shooter_settings.txt"
if not exist "%USERPROFILE%\MICHAEL-files" set "F=%~dp0shooter_settings.txt"
if not exist "%F%" (
  > "%F%" echo # Shooter Empirical Runner numbers. Change, SAVE, CLOSE Notepad: they go to the robot.
  >> "%F%" echo RPM = 3000
  >> "%F%" echo P = 0.0005
  >> "%F%" echo I = 0.0002
  >> "%F%" echo D = 0
  >> "%F%" echo KV = 0.000166667
  >> "%F%" echo KS = 0
  >> "%F%" echo # NO ENCODER: POWER is the speed, 0.0 to 1.0. (With an encoder POWER is ignored.)
  >> "%F%" echo POWER = 0.5
  >> "%F%" echo # no encoder + 2 motors fighting? set FLIP2 = 1
  >> "%F%" echo FLIP2 = 0
)
"%ADB%" connect 192.168.43.1:5555 >nul 2>&1
:loop
echo.
echo Opening %F% ... change numbers, SAVE, then CLOSE Notepad.
notepad "%F%"
"%ADB%" push "%F%" /sdcard/FIRST/shooter_settings.txt
if errorlevel 1 (
  echo.
  echo SEND FAILED. Is the PC on the hub's WiFi ^(or USB^)? Is the robot on?
) else (
  echo SENT. Look at the robot screen: "from PC: loaded ... numbers".
)
set "ANS="
set /p "ANS=Enter = edit again, Q + Enter = quit: "
if /i "%ANS%"=="q" exit /b
goto loop
