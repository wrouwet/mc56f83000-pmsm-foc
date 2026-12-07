#!/bin/sh
# Own the EVK's UART and share it: everything the board prints is appended
# to uart.log; anything written to the FIFO uart.in is sent to the board.
D=${UART_DIR:-$(dirname "$0")}; P=${1:-/dev/mc56f-uart}
[ -p "$D/uart.in" ] || mkfifo "$D/uart.in"
stty -F "$P" 115200 cs8 -cstopb -parenb raw -echo clocal
cat "$P" >> "$D/uart.log" &
while :; do cat "$D/uart.in" > "$P"; done
