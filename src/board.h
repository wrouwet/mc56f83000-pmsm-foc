/* Board support: 100 MHz core clock, a 32-bit cycle
 * counter, and console output to the UART and to a RAM log the host reads
 * back with the probe. */
#ifndef BENCH_BOARD_H
#define BENCH_BOARD_H
#include <stdint.h>

#define CORE_HZ 100000000UL

void board_init(void);          /* PLL to 100 MHz, UART 115200, cycle counter */
uint32_t cycles(void);          /* core cycles since board_init(), wraps after 42.9 s */
int printf(const char *fmt, ...);

#endif
