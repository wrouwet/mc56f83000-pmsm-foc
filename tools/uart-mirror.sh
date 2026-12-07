#!/bin/sh
# Mirror of the EVK UART (see uart-bridge.sh): shows the board's output and
# sends your keys to it: r run, s stop, + / - speed, m mode, c clear, ? status.
# Ctrl-C quits (the bridge keeps running).
D=${UART_DIR:-$(dirname "$0")}
echo "MC56F83000-EVK UART mirror - keys go to the board (r s + - m c ?), Ctrl-C quits"
tail -n 40 -f "$D/uart.log" | tr -d '\r' &
T=$!
trap 'stty sane; kill $T; exit' INT TERM
stty -icanon -echo min 1
while :; do
  c=$(dd bs=1 count=1 2>/dev/null)
  [ "$(printf '%s' "$c" | od -An -tu1 | tr -d ' ')" = "3" ] && break
  printf '%s' "$c" > "$D/uart.in"
done
stty sane; kill $T
