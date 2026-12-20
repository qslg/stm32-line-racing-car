@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
set "PY=python"
set "OPT="
if exist "..\.venv\Scripts\python.exe" (
    set "PY=..\.venv\Scripts\python.exe"
) else (
    python -V >nul 2>&1 || (
        set "PY=py"
        set "OPT=-3"
    )
)
"%PY%" %OPT% -V >nul 2>&1 || (
    echo Install Python 3 and enable PATH, then try again.
    goto fail
)
if not exist "bt_auto_tuner.py" (
    echo Extract the entire repository first. Keep this launcher in ml_demo.
    goto fail
)
set "CHECK=import numpy, matplotlib.pyplot"
if "%~1"=="" set "CHECK=%CHECK%, serial.tools.list_ports"
"%PY%" %OPT% -X utf8 -c "%CHECK%" || (
    echo Check the dependencies. From the ml_demo directory run:
    echo "%PY%" %OPT% -m pip install -r ..\requirements.txt
    goto fail
)
"%PY%" %OPT% -X utf8 "bt_auto_tuner.py" %*
set "RESULT=%ERRORLEVEL%"
goto done

:fail
set "RESULT=1"
:done
popd
if "%~1"=="" pause
exit /b %RESULT%
