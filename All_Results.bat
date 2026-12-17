@echo off
title Radar Validation Results Generator
color 0B

echo ===================================================
echo Generating All Radar Validation Results
echo ===================================================
echo.
echo Make sure the Radar Logger has finished collecting data
echo (i.e. you have a radar_log_3d_<timestamp>.csv file).
echo.

echo [1/4] Running ADSB_Compare_Local.py...
echo ---------------------------------------------------
"C:\ProgramData\anaconda3\python.exe" ADSB_Compare_Local.py
echo.
echo ---------------------------------------------------
echo Finished ADSB_Compare_Local.py. Press any key to continue...
pause >nul
echo.

echo [2/4] Running Radar_Error_Table.py...
echo ---------------------------------------------------
"C:\ProgramData\anaconda3\python.exe" Radar_Error_Table.py
echo.
echo ---------------------------------------------------
echo Finished Radar_Error_Table.py. Press any key to continue...
pause >nul
echo.

echo [3/4] Running validation_metrics.py...
echo ---------------------------------------------------
"C:\ProgramData\anaconda3\python.exe" validation_metrics.py
echo.
echo ---------------------------------------------------
echo Finished validation_metrics.py. Press any key to continue...
pause >nul
echo.

echo [4/4] Running long_lat_analysis.py...
echo ---------------------------------------------------
"C:\ProgramData\anaconda3\python.exe" long_lat_analysis.py
echo.
echo ---------------------------------------------------
echo Finished long_lat_analysis.py.
echo.

echo ===================================================
echo ALL RESULTS GENERATED SUCCESSFULLY!
echo ===================================================
echo.
echo Check your folder for the following output files:
echo  - radar_adsb_matched_report.xlsx[cite: 13]
echo  - radar_adsb_filtered_error_table.xlsx[cite: 13]
echo  - validation_metrics.xlsx[cite: 13]
echo  - figureA_range_agreement.png[cite: 13]
echo  - figureB_position_error_map.png[cite: 13]
echo.
echo Press any key to exit.
pause >nul