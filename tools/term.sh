#!/bin/sh
# Start a long-lived command in Terminal, in ONE tab shared by every launch (custom title "beni").
# The command runs as a background job of that tab's shell, so the tab stays at its prompt and takes the next one.
# The window is created only if no "beni" tab exists. Never `open -a Terminal x.command`: that opens a window per launch.
#   tools/term.sh "cd ~/Developer/beni-re/x5emu && python3 lab/a350dev.py >> run/a350dev.log 2>&1"
[ -n "$1" ] || { echo "usage: term.sh COMMAND" >&2; exit 2; }
# zsh lowers a background job's priority by 5 (BG_NICE); the board and the sim must run at full priority
osascript - "unsetopt bg_nice 2>/dev/null; ( $1 ) &" <<'OSA'
on run argv
  set cmd to item 1 of argv
  tell application "Terminal"
    repeat with x in windows
      try
        set ts to tabs of x
      on error
        set ts to {}
      end try
      repeat with t in ts
        try
          if custom title of t is "beni" then
            do script cmd in t
            return "beni tab"
          end if
        end try
      end repeat
    end repeat
    set t to do script cmd
    set custom title of t to "beni"
    return "new beni window"
  end tell
end run
OSA
