@echo off
setlocal
pushd "%~dp0" || exit /b 1

set "TOOL=C:\avr-gcc\bin"
if not exist "%TOOL%\avr-gcc.exe" goto missing
if not exist "%TOOL%\avr-objcopy.exe" goto missing

set "PATH=%TOOL%;%PATH%"
if not exist "build" mkdir "build" || goto fail

"%TOOL%\avr-gcc.exe" -mmcu=atmega128 -std=gnu11 -Os -Wall -Wextra -o "build\triangle.elf" main.c || goto fail
"%TOOL%\avr-objcopy.exe" -O ihex -R .eeprom "build\triangle.elf" "build\triangle.hex" || goto fail

echo Build succeeded: "%CD%\build\triangle.hex"
popd
pause
exit /b 0

:missing
echo Error: avr-gcc or avr-objcopy not found in %TOOL%
goto fail

:fail
echo Build failed.
popd
pause
exit /b 1
