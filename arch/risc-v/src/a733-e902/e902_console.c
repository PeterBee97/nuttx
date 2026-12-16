/* SPDX-License-Identifier: Apache-2.0 */
#include <nuttx/config.h>
#include <nuttx/fs/fs.h>
#include <nuttx/semaphore.h>
#include <nuttx/irq.h>
#include <errno.h>
#include <fcntl.h>
#include <arch/chip/e902_bell.h>

/* Each ring is final console backing. 32-bit elements support the Arm
 * device mapping without unaligned access or cache-line zero operations. */
struct console_ring
{
  volatile uint32_t data[256];
  volatile uint32_t write, read;
};
static struct console_ring * const tx = (void *)0x40032000;
static struct console_ring * const rx = (void *)(0x40032000 + 1032);
static sem_t rxsem = SEM_INITIALIZER(0);
static sem_t txsem = SEM_INITIALIZER(0);

static void barrier(void)
{
  __asm__ volatile("fence iorw, iorw" ::: "memory");
}

static int console_interrupt(int irq, void *ctx, void *arg)
{
  int value;
  (void)irq; (void)ctx; (void)arg;
  nxsem_get_value(&rxsem, &value);
  if (value <= 0) nxsem_post(&rxsem);
  nxsem_get_value(&txsem, &value);
  if (value <= 0) nxsem_post(&txsem);
  return 0;
}

static ssize_t console_read(struct file *file, char *buf, size_t n)
{
  if (!n) return 0;
  for (;;)
    {
      barrier();
      unsigned r = rx->read, w = rx->write;
      if (r >= 256 || w >= 256) return -EIO;
      if (r != w)
        {
          size_t done = 0;
          do
            {
              buf[done++] = rx->data[r];
              r = (r + 1) % 256;
            }
          while (done < n && r != w);
          barrier();
          rx->read = r;
          return done;
        }
      if (file->f_oflags & O_NONBLOCK) return -EAGAIN;
      int rc = nxsem_wait(&rxsem);
      if (rc) return rc;
    }
}

static ssize_t console_write(struct file *file, const char *buf, size_t n)
{
  size_t done = 0;
  (void)file;
  while (done < n)
    {
      barrier();
      unsigned w = tx->write, r = tx->read;
      if (w >= 256 || r >= 256) return done ? done : -EIO;
      unsigned next = (w + 1) % 256;
      if (next == r)
        {
          int rc = nxsem_wait(&txsem);
          if (rc) return done ? done : rc;
          continue;
        }
      tx->data[w] = (unsigned char)buf[done++];
      barrier();
      tx->write = next;
    }
  return done;
}

static const struct file_operations console_ops =
{
  .read = console_read,
  .write = console_write,
};

void e902_console_initialize(void)
{
  e902_bell_attach(1, console_interrupt, NULL);
  register_driver("/dev/console", &console_ops, 0666, NULL);
}

void up_lowputc(int ch)
{
  unsigned w = tx->write;
  unsigned next = (w + 1) % 256;
  if (w < 256 && next != tx->read)
    {
      tx->data[w] = (unsigned char)ch;
      barrier();
      tx->write = next;
    }
}

void up_putc(int ch) { up_lowputc(ch); }
void riscv_earlyserialinit(void) {}
void riscv_serialinit(void) { e902_console_initialize(); }
