@echo off
rem run_e2e_tests.bat - Executes E2E tests for the SECS companion node.
cd /d "%~dp0"
python test_runner.py
exit /b %errorlevel%
