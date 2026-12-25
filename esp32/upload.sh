#!/bin/bash
# Compile an ESP32 program, upload it and open the Serial Monitor. Run it on the Raspberry Pi or the laptop.
# Usage: ./upload.sh motor_pid_tuning        Leave the monitor with Ctrl + ]
cd "$(dirname "$0")" || exit 1
sketch=${1%/}
board=esp32:esp32:esp32:UploadSpeed=115200
[ -f "$sketch/$sketch.ino" ] || { echo "Usage: ./upload.sh motor_pid_tuning"; exit 1; }
port=$(ls /dev/ttyUSB* /dev/ttyACM* 2>/dev/null | head -1)
[ -n "$port" ] || { echo "ESP32 not found. Check the USB cable."; exit 1; }
echo "Compiling. The first time takes a few minutes ..."
~/bin/arduino-cli compile -b "$board" "$sketch" || { echo "COMPILE FAILED. Nothing was uploaded."; exit 1; }
read -rp "Disconnect the 12 V battery, then press Enter to upload "
~/bin/arduino-cli upload -b "$board" -p "$port" "$sketch" \
  || { echo "UPLOAD FAILED. Try again and hold the BOOT button while it says Connecting."; exit 1; }
echo "DONE. When you see the menu, connect the battery. Wheels must be in the air."
/usr/bin/python3 -m serial.tools.miniterm "$port" 115200
