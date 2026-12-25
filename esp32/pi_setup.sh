#!/bin/bash
# Run ONCE on the Raspberry Pi or the laptop: installs the tools that compile and upload ESP32 programs.
# This downloads about 750 MB, so use Wi-Fi, not mobile data.
# Version 2.0.17 is chosen on purpose: smallest download, and the program is written for it.
set -e
/usr/bin/python3 -c "import serial" && command -v curl > /dev/null || sudo apt-get install -y python3-serial curl
[ "$(uname -m)" = x86_64 ] && kind=64bit || kind=ARM64      # laptop or Raspberry Pi
mkdir -p ~/bin
if [ ! -x ~/bin/arduino-cli ]; then
  curl -fL https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_$kind.tar.gz | tar -xz -C ~/bin arduino-cli
fi
[ -f ~/.arduino15/arduino-cli.yaml ] || ~/bin/arduino-cli config init
~/bin/arduino-cli config set board_manager.additional_urls https://espressif.github.io/arduino-esp32/package_esp32_index.json
~/bin/arduino-cli config set network.connection_timeout 600s
~/bin/arduino-cli core update-index
~/bin/arduino-cli core install esp32:esp32@2.0.17
echo "READY. Now run: ./upload.sh motor_pid_tuning"
