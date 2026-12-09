@echo off
setlocal
echo ========================================================
echo Building Space VDE 3D UI Visualizer (Windows / MinGW)
echo ========================================================

set "SCRIPT_DIR=%~dp0"
if "%SCRIPT_DIR:~-1%"=="\" set "SCRIPT_DIR=%SCRIPT_DIR:~0,-1%"

where gcc >nul 2>&1
if %errorlevel% neq 0 (
    if exist "C:\msys64\mingw64\bin\gcc.exe" (
        echo Adding C:\msys64\mingw64\bin to PATH...
        set "PATH=C:\msys64\mingw64\bin;%PATH%"
    ) else if exist "C:\tools\mingw64\bin\gcc.exe" (
        echo Adding C:\tools\mingw64\bin to PATH...
        set "PATH=C:\tools\mingw64\bin;%PATH%"
    )
)

cmake -S "%SCRIPT_DIR%" -B "%SCRIPT_DIR%\build_win" -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
if %errorlevel% neq 0 (
    echo [ERROR] CMake configure failed!
    pause
    exit /b %errorlevel%
)

cmake --build "%SCRIPT_DIR%\build_win" -j
if %errorlevel% neq 0 (
    echo [ERROR] Build failed!
    pause
    exit /b %errorlevel%
)

echo.
echo [SUCCESS] UI build completed successfully!
echo Executable created at:
echo   %SCRIPT_DIR%\build_win\vde_sim.exe
pause
