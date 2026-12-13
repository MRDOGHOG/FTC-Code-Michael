@echo off
rem Live shooter tuning with NO gamepad.
rem Start "Shooter Empirical Runner" on the robot first. Then run this on the PC (on the hub's WiFi or USB):
rem it opens shooter_settings.txt in Notepad. Change numbers, SAVE (Ctrl+S), then press Enter in this window:
rem they're sent to the hub and the runner uses them within half a second. Repeat as often as you like.
setlocal
set "ADB=%LOCALAPPDATA%\Android\Sdk\platform-tools\adb.exe"
if not exist "%ADB%" (
  echo Could not find adb at %ADB%
  echo Is Android Studio's SDK somewhere else? Find platform-tools\adb.exe and drag it here, then Enter:
  set /p "ADB="
)
set "ADB=%ADB:"=%"
rem The numbers file lives right next to this .bat (so it works in any folder, on anyone's PC).
set "F=%~dp0shooter_settings.txt"
if not exist "%F%" (
  > "%F%" echo # Shooter Empirical Runner numbers. Change, SAVE, then press Enter in the black window to send.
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
echo Opening %F% in Notepad.
start "" notepad "%F%"
:send
echo.
echo Change numbers in Notepad and SAVE (Ctrl+S). You can leave Notepad open.
set "ANS="
set /p "ANS=Then press Enter here to send to the robot (Q + Enter = quit): "
if /i "%ANS%"=="q" exit /b
"%ADB%" push "%F%" /sdcard/FIRST/shooter_settings.txt
if errorlevel 1 (
  echo.
  echo SEND FAILED. Is the PC on the hub's WiFi ^(or USB^)? Is the robot on?
  "%ADB%" connect 192.168.43.1:5555
) else (
  echo SENT. Look at the robot screen: "from PC: loaded ... numbers".
)
goto send
