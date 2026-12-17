@echo off
setlocal EnableDelayedExpansion

if not defined CUDA_PATH (
    set "CUDA_PATH=C:\Program Files\NVIDIA GPU Computing Toolkit\CUDA\v12.8"
)

echo [BUILD] Compiling cuda_accel.cu -> cuda_accel.obj ...
nvcc -O3 -arch=sm_86 -c cuda_accel.cu -o cuda_accel.obj ^
   -I"." -I"C:\vcpkg\installed\x64-windows\include" -I"C:\Program Files\SDRplay\API\inc"
if errorlevel 1 (
    echo [ERROR] nvcc compilation failed.
    exit /b 1
)

echo [BUILD] Compiling and linking Radar_2026.exe ...
cl /nologo /W4 /Ox /TC /D_CRT_SECURE_NO_WARNINGS /D_USE_MATH_DEFINES ^
   /I"." /I"%CUDA_PATH%\include" /I"C:\vcpkg\installed\x64-windows\include" ^
   /I"C:\Program Files\SDRplay\API\inc" ^
   main1.c configuration.c sdr_manager3.c globals.c data_validator.c ^
   simulated_data8.c json_outputDS.c sockets1-1.c ambiguity3.c detection.c ^
   Geodetic_ECEF.c MUSIC_algorithm.c UKF_tracking.c modules2DS2.c utils.c ^
   music_calibration.c ^
   /link /LIBPATH:"%CUDA_PATH%\lib\x64" /LIBPATH:"C:\vcpkg\installed\x64-windows\lib" ^
   /LIBPATH:"C:\Program Files\SDRplay\API\x64" ^
   cuda_accel.obj cudart.lib cufft.lib gsl.lib gslcblas.lib cjson.lib fftw3.lib sdrplay_api.lib ws2_32.lib ^
   /OUT:Radar_2026.exe
if errorlevel 1 (
    echo [ERROR] cl compile/link failed.
    exit /b 1
)

echo [BUILD] Success: Radar_2026.exe built.
endlocal