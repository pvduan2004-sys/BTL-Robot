@echo off
chcp 65001 >nul
cd /d "%~dp0"
echo Đang khởi động máy chủ cục bộ cho Trình xem 3D UR5e 60 FPS...
start "" /B python -m http.server 8765 --bind 127.0.0.1
timeout /t 1 /nobreak >nul
start "" "http://127.0.0.1:8765/viewer3d/index.html"
