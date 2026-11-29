#!/bin/sh
# sudo askpass helper: a macOS password dialog, for runs with no terminal
# (pis/flash.sh sets SUDO_ASKPASS to this when stdin is not a TTY).
exec osascript -e 'text returned of (display dialog "sudo needs your Mac password to write the Raspberry Pi SD card image (pis/flash.sh)." default answer "" with hidden answer with title "Flash Pi card" buttons {"Cancel","OK"} default button "OK")'
