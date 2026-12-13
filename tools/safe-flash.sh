#!/bin/sh
# Flash with the motor supply still connected: stop the motor through the
# UART bridge (tools/uart-bridge.sh), check that the firmware reports STOP,
# flash an image whose outputs stay off at boot, then restart the demo.
# Halting the core while PWM runs freezes the bridge on one voltage vector,
# which is what must never happen; with the outputs off, the floating PWM
# pins during the flash are safe on the FRDM-MC-LVPMSM (4.7k pull-downs on
# the low-side inputs, the FAN7888's own pull-downs and shoot-through
# prevention).
# Usage: tools/safe-flash.sh IMAGE.bin   (UART_DIR: where uart.in / uart.log are)
set -e
D=${UART_DIR:-$(dirname "$0")}
IMG=$1
[ -p "$D/uart.in" ] || { echo "no UART bridge at $D (tools/uart-bridge.sh)"; exit 1; }
n=$(wc -l < "$D/uart.log")
printf 's' > "$D/uart.in"
sleep 3
printf '?' > "$D/uart.in"
sleep 1
last=$(tail -n +"$((n + 1))" "$D/uart.log" | grep -a '^STOP\|^FAULT' | tail -1)
case "$last" in
STOP*|FAULT*) echo "outputs off: ${last%%|*}" ;;
*) echo "the firmware did not report STOP or FAULT: not flashing"; exit 1 ;;
esac
${PROBE:-python3 ../dsp56800ex-open-toolchain/tools/dsc-probe} flash 0 "$IMG"
# The board needs a few seconds after the flash (and the bridge reopens the
# port): send d until the firmware answers "demo on".
for k in 1 2 3 4 5; do
    sleep 3
    n=$(wc -l < "$D/uart.log")
    printf 'd' > "$D/uart.in"
    sleep 1
    if tail -n +"$((n + 1))" "$D/uart.log" | grep -aq '^demo on'; then
        echo "flashed; demo started"
        exit 0
    fi
    if tail -n +"$((n + 1))" "$D/uart.log" | grep -aq '^demo off'; then
        printf 'd' > "$D/uart.in"      # it was on already: back on
        echo "flashed; demo started"
        exit 0
    fi
done
echo "flashed, but the demo did not confirm: send d"
exit 1
