@echo off
title Radar 2026 Python Visualizers

echo ===================================================
echo Make sure Radar_2026.exe is running in another window!
echo ===================================================

timeout /t 2 /nobreak >nul

echo Launching Python visualizers...

start "SDR Detect" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" SDRdetectMod.py"
start "DS Visualiser" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" DS-Visualiser1.py"
start "SDR Data" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" SDRdataF.py"
start "PRadar Map" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" PRadarMF.py"
start "PR Graphs" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" PRgraphs.py"

:: New Validation Tools
start "Radar Logger" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" RadarLogger.py"
start "Sim Validation" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" Validation_Sim.py"

echo.
echo All visualizers launched.
pause