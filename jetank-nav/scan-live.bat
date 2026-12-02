@echo off
rem JETANK 4-sonar scan server. Double-click, then press Play in UE (or open http://127.0.0.1:8765/).
cd /d "%~dp0"
python run.py scan-live %*
pause
