/**
  ******************************************************************************
  * @file    retarget.c
  * @brief   Disable ARM semihosting for MC_02 (STM32H723VGT6).
  *
  * Why this file exists
  * --------------------
  * With the full ARM C library (MicroLIB unchecked), C++ library helpers such
  * as std::__libcpp_verbose_abort reference __stderr, pulling in _initio()
  * during __rt_lib_init. _initio() opens stdin/stdout/stderr via _sys_open(),
  * which executes BKPT #0xAB (ARM semihosting) three times before main().
  * Without a semihosting host, standalone boot faults before reaching main(),
  * and a J-Link debug session stops three times on BKPT #0xAB.
  *
  * __use_no_semihosting prevents any semihosting library variant from being
  * linked in. _sys_exit, _ttywrch, __stdout, __stderr, fputc, and fgetc
  * satisfy the non-semihosting C runtime symbols without blocking any UART.
  *
  * Toolchain: ARM Compiler 6 (armclang) / Keil MDK
  ******************************************************************************
  */

#include <stdio.h>

/* No semihosting code may be linked in. */
__asm(".global __use_no_semihosting\n\t");

/* Required by __use_no_semihosting. */
void _sys_exit(int x)
{
    (void)x;
}

void _ttywrch(int ch)
{
    (void)ch;
}

/* Stream objects the C library expects to find (avoids stdio_streams.o / _initio). */
FILE __stdout;
FILE __stderr;

/* Non-blocking discard: MC_02 uses SEGGER RTT / Watch rather than UART printf. */
int fputc(int ch, FILE *f)
{
    (void)f;
    return ch;
}

int fgetc(FILE *f)
{
    (void)f;
    return -1;
}
