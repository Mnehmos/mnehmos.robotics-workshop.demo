@echo off
setlocal
cd /d "%~dp0"
if not exist ".venv\Scripts\python.exe" (
  where uv >nul 2>nul
  if errorlevel 1 (
    echo Python setup needed. See README.md for installation instructions.
    pause
    exit /b 1
  )
  uv sync --frozen --extra dev --extra video
  if errorlevel 1 (
    pause
    exit /b 1
  )
)
".venv\Scripts\python.exe" scripts\run_demo.py %*
if errorlevel 1 pause
