@echo off
title Radar & Cyprus ADS-B Monitoring Suite (Validation Build)
color 0A

echo ===================================================
echo Starting Multi-SDR Radar & Live ADS-B Validation Suite
echo ===================================================
echo.

echo Launching Live ADS-B Collector (Cyprus Bounding Box)...
start "Cyprus ADS-B Collector" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" ADSB_Live_Collector.py"

timeout /t 2 /nobreak >nul

echo Launching Radar CSV Logger (New JSON Format)...
start "Radar CSV Logger" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" RadarLogger.py"

timeout /t 2 /nobreak >nul

echo Launching SDR/Radar Detection Visualizer...
start "SDR Detection Module" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" SDRdetectMod.py"

timeout /t 2 /nobreak >nul

echo Launching Validation Simulation Viewer...
start "Validation Simulation" cmd /k "cd /d %~dp0 && "C:\ProgramData\anaconda3\python.exe" Validation_Sim.py"

echo.
echo All monitoring, logging, and visualization modules have been launched successfully!
echo.
echo NOTE: The C backend (PRadar.exe) must be running first so that 
echo RadarLogger.py and visualization tools can connect to ports 5051/5052.
echo.
echo Keep them running while your radar operates.
echo.
pause