#!/bin/sh
# Compile motor_drv8833.dts, install it to /boot and swap it in for motor_gpio.dtbo in extlinux.conf.
# Run with sudo, then reboot. extlinux.conf is backed up first.
set -e
cd "$(dirname "$0")"
CONF=/boot/extlinux/extlinux.conf
dtc -@ -I dts -O dtb -o /boot/motor_drv8833.dtbo motor_drv8833.dts
cp "$CONF" "$CONF.bak-$(date +%Y%m%d-%H%M%S)"
# drop every motor_gpio.dtbo entry, add motor_drv8833.dtbo once (other overlays, e.g. the camera, stay)
sed -i -E '/^\s*OVERLAYS /{s#,?/boot/motor_gpio\.dtbo##g; s#,?/boot/motor_drv8833\.dtbo##g; s#$#,/boot/motor_drv8833.dtbo#; s#OVERLAYS ,#OVERLAYS #}' "$CONF"
grep -n "OVERLAYS" "$CONF"
echo "Installed. Reboot, then: cd ~/embedded-final/scripts && python3 drive.py"
