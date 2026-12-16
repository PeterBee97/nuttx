/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <stdint.h>
#include <nuttx/serial/uart_ram.h>
#include <arch/chip/chip.h>

void arm64_earlyserialinit(void)
{
}

void arm64_serialinit(void)
{
  uart_ram_register("/dev/console",
                   (struct uart_rambuf_s *)(AMP_SHARED_BASE + 0x1000),
                   false);
}

void up_putc(int ch)
{
  struct uart_rambuf_s *tx = (void *)(AMP_SHARED_BASE + 0x1000);
  unsigned int write = atomic_read(&tx->wroff);
  unsigned int next = (write + 1) % CONFIG_RAM_UART_BUFSIZE;
  if (next != atomic_read(&tx->rdoff))
    {
      tx->buffer[write] = ch;
      atomic_set(&tx->wroff, next);
    }
}
