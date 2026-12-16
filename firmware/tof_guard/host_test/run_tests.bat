@echo off
rem Build and run the host tests with MSVC (Visual Studio Build Tools, x64), then
rem check that the sketch parses against stub Arduino / RMTT headers.
setlocal
set "VCVARS=%ProgramFiles(x86)%\Microsoft Visual Studio\2019\BuildTools\VC\Auxiliary\Build\vcvars64.bat"
if not exist "%VCVARS%" (
  for /f "usebackq delims=" %%i in (`"%ProgramFiles(x86)%\Microsoft Visual Studio\Installer\vswhere.exe" -latest -products * -property installationPath`) do set "VCVARS=%%i\VC\Auxiliary\Build\vcvars64.bat"
)
call "%VCVARS%" >nul || exit /b 1
cd /d "%~dp0"
if not exist out mkdir out
cl /nologo /EHsc /W4 /std:c++14 /D_CRT_SECURE_NO_WARNINGS /Fe:out\guard_tests.exe /Fo:out\ test_main.cpp || exit /b 1
pushd out
.\guard_tests.exe || (popd & exit /b 1)
popd
echo --- sketch syntax check against stubs (not a build for the board)
cl /nologo /Zs /EHsc /W3 /std:c++14 /I stubs /I ..\objectpilot_guard /TP ..\objectpilot_guard\objectpilot_guard.ino || exit /b 1
echo sketch parses
