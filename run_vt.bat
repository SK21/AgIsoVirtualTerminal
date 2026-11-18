@echo off
REM ============================================================
REM  Run AgIsoVirtualTerminal (SK21 fork with SLCAN support)
REM  CAN adapter + COM port are selected inside the app:
REM  hardware config dialog -> SLCAN -> enter COM port
REM ============================================================

start "" "%~dp0build\AgISOVirtualTerminal_artefacts\Release\AgISOVirtualTerminal.exe"
