@echo off
setlocal EnableDelayedExpansion

set WEBOTS_HOME=C:\Program Files\Webots
echo Webots home: %WEBOTS_HOME%

:: Проверяем существование Webots
if not exist "%WEBOTS_HOME%" (
    echo ERROR: Webots not found at %WEBOTS_HOME%
    pause
    exit /b 1
)

:: Устанавливаем пути к DLL
set PATH=%WEBOTS_HOME%\msys64\mingw64\bin;%WEBOTS_HOME%\lib\controller\java;%WEBOTS_HOME%\bin;%PATH%

echo.
echo Building project with Gradle...
call gradlew build

echo.
echo Running controller...
java -Djava.library.path="%WEBOTS_HOME%\lib\controller\java" -cp "build\libs\*;%WEBOTS_HOME%\lib\controller\java\Controller.jar" dev.aaur1s.robots_mts.MainKt

echo.
if %errorlevel% neq 0 (
    echo Application finished with error code %errorlevel%
) else (
    echo Application finished successfully
)

pause
endlocal