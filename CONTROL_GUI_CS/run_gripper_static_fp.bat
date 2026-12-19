@echo off
cd /d "%~dp0ControlGui.Wpf"
dotnet run -- --gripper-static-fp
pause
