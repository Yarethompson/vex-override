@echo off
cd /d "%~dp0.."

set "PROS=pros"
where pros >nul 2>nul
if errorlevel 1 (
  set "PROS="
  for /r "%APPDATA%\Code\User\globalStorage\sigbots.pros" %%f in (pros.exe) do if exist "%%f" set "PROS=%%f"
)
if not defined PROS (
  echo No encontre pros.exe. Abre la terminal integrada de PROS y corre el script desde ahi.
  pause
  exit /b 1
)

call :subir autonomos\goal_derecho.cpp   1 Derecho   alien || goto error
call :subir autonomos\goal_izquierdo.cpp 2 Izquierdo pizza || goto error
call :subir autonomos\autonomo_60s.cpp   3 Skills60  power || goto error

type autonomos\goal_izquierdo.cpp > src\main.cpp
echo.
echo LISTO: Derecho (slot 1), Izquierdo (slot 2), Skills60 (slot 3)
echo src\main.cpp quedo con el Izquierdo.
pause
exit /b 0

:subir
echo.
echo Subiendo %3 al slot %2
type %1 > src\main.cpp || exit /b 1
call "%PROS%" make clean >nul
call "%PROS%" make || exit /b 1
call "%PROS%" upload --slot %2 --name "%3" --icon %4 || exit /b 1
exit /b 0

:error
echo.
echo ERROR: revisa el mensaje de arriba.
type autonomos\goal_izquierdo.cpp > src\main.cpp
pause
exit /b 1