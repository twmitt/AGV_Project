@echo off
set "SW=D:\SolidWorks 2022\SOLIDWORKS\SLDWORKS.exe"
if not exist "%SW%" (
  echo SolidWorks 2022 not found: %SW%
  pause
  exit /b 1
)
start "" "%SW%" "%~dp0AGV_Cainiao_HighReach.SLDASM"
