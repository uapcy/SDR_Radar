@echo off
title NEMESIS Passive Radar System Launcher
echo ===================================================
echo   LAUNCHING COMPLETE NEMESIS PASSIVE RADAR SYSTEM
echo ===================================================
echo.

cd /d C:\Users\georg\Desktop\Radar_2026

:: 1. Εκκίνηση του C Backend (Radar_2026.exe)
echo [1/6] Starting C Backend (Radar_2026.exe)...
start "" "Radar_2026.exe"
timeout /t 3 >nul

:: 2. Εκκίνηση του ADS-B Live Collector
echo [2/6] Starting Cyprus Live ADS-B Collector...
start "" C:\programdata\anaconda3\python.exe Rd_ADSB_Live_Collector.py
timeout /t 2 >nul

:: 3. Εκκίνηση του ADS-B Calibrator
echo [3/6] Starting ADS-B Biases Calibrator...
start "" C:\programdata\anaconda3\python.exe Rd_adsb_calibrator.py
timeout /t 2 >nul

:: 4. Εκκίνηση της Python Γέφυρας
echo [4/6] Starting Python Radar Bridge...
start "" C:\programdata\anaconda3\python.exe Rd_radar_bridge.py
timeout /t 2 >nul

:: 5. Εκκίνηση του Web Server
echo [5/6] Starting Web Server...
start "" C:\programdata\anaconda3\python.exe -m http.server 8000
timeout /t 2 >nul

:: 6. Εκκίνηση του Evaluation
echo [6/6] Starting Evaluation...
start "" C:\programdata\anaconda3\python.exe Rd_evaluate_and_save.py

:: Άνοιγμα του Browser
start http://localhost:8000/index.html

echo.
echo ===================================================
echo   ALL 6 SERVICES LAUNCHED SUCCESSFULLY!
echo ===================================================
pause