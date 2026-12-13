@echo off
rem Sim launch configurations on Windows: the same as launch.sh, run by plain python (there is no mjpython here).
rem   viewer  normal view: HUD, head-camera inset, history chart, scene tabs, follow camera; opens on Ego (Beni's
rem           own Ego mode from its firmware) in the furnished room with a seated person to look at
rem   dev     debugger view: MuJoCo's stock viewer and panels (for debugging)
rem   twin    normal view opened on the live scene: mirrors / drives the real Beni (tools/nav/run_teleop.py)
rem   board   normal view opened on the board scene: the x5emu board drives the body. Not at a lowered priority
rem           (start /low, start /belownormal, a scheduled task at its default priority): the viewer refuses to
rem           start (beni_view.not_niced)
rem   draw    the board scene drawn here for a board on another machine: the viewer, and the robot's camera
rem           pictures made on this machine's graphics card (board_pictures.py). The board's machine runs the board
rem           link (launch.sh host there) and connects to both; its key file is a copy of x5emu run\link.key,
rem           here %BENI_LINK_KEY% (default D:\beni\link.key)
rem   bench   headless bench Beni on udp 127.0.0.1:19007 for beni_bridge.py / the beni SDK
rem Needs: third_party\open-beni (git clone https://github.com/Mondo-Robotics/open-beni),
rem        .venv-sim (python -m venv .venv-sim, then .venv-sim\Scripts\pip install mujoco onnxruntime numpy MNN),
rem        %USERPROFILE%\beni-firmware\fw\0300\mondo_fs (or BENI_FW): Beni's firmware, its /md partition extracted,
rem        captures\traces (tools/topic_trace.py output).
setlocal
for %%I in ("%~dp0..\..") do set "ROOT=%%~fI"
set "PY=%ROOT%\.venv-sim\Scripts\python.exe"
set "OB=%ROOT%\third_party\open-beni"
set "TR=%ROOT%\captures\traces"
rem Beni's own firmware, its /md partition extracted: its policies and joint, motor, head and jump figures
if defined BENI_FW (set "FW=%BENI_FW%") else (set "FW=%USERPROFILE%\beni-firmware\fw\0300\mondo_fs")
rem the furnished room with a seated person (soundboard\sim\sim_robot.py), for Ego to find and look at
set ROOM=--scene "%ROOT%\soundboard\sim\sim_robot.py" --seated
rem The board scene's emulator on this PC: its folder, and the table of the TCP ports it offers its sockets on
rem (x5emu boot.sh's X5_PORTS; tools\sim\boardsock.py). The board link connects to them by itself, as it does to the
rem unix sockets on the Mac, and again whenever the board has been restarted.
if not defined BENI_X5EMU set "BENI_X5EMU=D:\beni\x5emu"
if not defined X5_PORTS set "X5_PORTS=%BENI_X5EMU%\run\ports.json"
rem X5_HOST: the machine the board runs on, when it is not this PC (the Mac: x5emu lab\netsock.py offers the board's
rem sockets on its LAN address). Set it to nothing for a board on this PC.
if not defined X5_HOST set "X5_HOST=192.168.10.186"
rem BENI_JOINTS=1: the board's motor controllers are beside the board (x5emu lab\escdev.py on the board's machine); this
rem sim is the body behind them and does not open the three motor lines.
if not defined BENI_JOINTS set "BENI_JOINTS=1"
set "MODE=%~1"
if not defined MODE set "MODE=viewer"
if /i "%MODE%"=="viewer" "%PY%" "%ROOT%\tools\sim\beni_view.py" --open-beni "%OB%" --beni-firmware "%FW%" --traces "%TR%" %ROOM% & goto :done
if /i "%MODE%"=="dev"    "%PY%" "%ROOT%\tools\sim\beni_view.py" --open-beni "%OB%" --beni-firmware "%FW%" --traces "%TR%" %ROOM% --dev & goto :done
if /i "%MODE%"=="twin"   "%PY%" "%ROOT%\tools\sim\beni_view.py" --open-beni "%OB%" --beni-firmware "%FW%" --traces "%TR%" --start live & goto :done
if /i "%MODE%"=="board"  "%PY%" "%ROOT%\tools\sim\beni_view.py" --open-beni "%OB%" --traces "%TR%" %ROOM% --start board & goto :done
if /i "%MODE%"=="draw" goto :draw
if /i "%MODE%"=="bench"  "%PY%" "%ROOT%\tools\sim\beni_sim.py" --open-beni "%OB%" --beni-firmware "%FW%" & goto :done
echo usage: %~nx0 [viewer^|dev^|twin^|board^|draw^|bench] 1>&2
exit /b 2
:draw
if not defined BENI_LINK_KEY set "BENI_LINK_KEY=D:\beni\link.key"
set "BENI_BOARD_LINK=listen"
set "X5_PORTS="
start "beni pictures" /b "%PY%" "%ROOT%\tools\sim\board_pictures.py" --key "%BENI_LINK_KEY%" >> "%ROOT%\..\pictures.log" 2>&1
"%PY%" "%ROOT%\tools\sim\beni_view.py" --open-beni "%OB%" --traces "%TR%" %ROOM% --start board
:done
exit /b %ERRORLEVEL%
