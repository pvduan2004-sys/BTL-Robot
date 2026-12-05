@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "PROJDIR=%CD%"
set "MATLAB_EXE=matlab"
if exist "C:\Program Files\MATLAB\R2025a\bin\matlab.exe" set "MATLAB_EXE=C:\Program Files\MATLAB\R2025a\bin\matlab.exe"
if exist "C:\Program Files\MATLAB\R2024b\bin\matlab.exe" if "%MATLAB_EXE%"=="matlab" set "MATLAB_EXE=C:\Program Files\MATLAB\R2024b\bin\matlab.exe"
if exist "C:\Program Files\MATLAB\R2024a\bin\matlab.exe" if "%MATLAB_EXE%"=="matlab" set "MATLAB_EXE=C:\Program Files\MATLAB\R2024a\bin\matlab.exe"
echo Đang khởi chạy Mô phỏng Gắp vật thể thông minh UR5e - 3D Nhẹ (Không cần Unreal Engine)...
start "" "%MATLAB_EXE%" -sd "%PROJDIR%" -r "runBinPickingLight3D"
