#!/bin/sh
# Own the EVK's UART and share it: everything the board prints is appended
# to uart.log; anything written to the FIFO uart.in is sent to the board.
# The reader reopens the port when it goes away (USB replug, power cycle):
# nobody reading makes the probe's buffer fill, which can stall the probe.
D=${UART_DIR:-$(dirname "$0")}; P=${1:-/dev/mc56f-uart}
[ -p "$D/uart.in" ] || mkfifo "$D/uart.in"
(
    while :; do
        if [ -e "$P" ]; then
            stty -F "$P" 115200 cs8 -cstopb -parenb raw -echo clocal 2>/dev/null && cat "$P" >> "$D/uart.log"
        fi
        sleep 1
    done
) &
while :; do
    if [ -e "$P" ]; then cat "$D/uart.in" > "$P"; else sleep 1; fi
done
