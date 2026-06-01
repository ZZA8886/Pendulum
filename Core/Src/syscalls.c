#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>
#include "usart.h"

#undef errno
extern int errno;

int _close(int file)
{
  (void)file;
  return -1;
}

int _fstat(int file, struct stat *st)
{
  (void)file;
  st->st_mode = S_IFCHR;
  return 0;
}

int _isatty(int file)
{
  (void)file;
  return 1;
}

int _lseek(int file, int ptr, int dir)
{
  (void)file;
  (void)ptr;
  (void)dir;
  return 0;
}

int _read(int file, char *ptr, int len)
{
  (void)file;
  (void)ptr;
  (void)len;
  return 0;
}

int _write(int file, char *ptr, int len)
{
  int index;

  (void)file;

  if ((ptr == NULL) || (len <= 0))
  {
    return 0;
  }

  if (huart6.Instance != USART6)
  {
    return len;
  }

  for (index = 0; index < len; index++)
  {
    if (ptr[index] == '\n')
    {
      uint8_t cr = '\r';
      (void)HAL_UART_Transmit(&huart6, &cr, 1U, HAL_MAX_DELAY);
    }

    (void)HAL_UART_Transmit(&huart6, (uint8_t *)&ptr[index], 1U, HAL_MAX_DELAY);
  }

  return len;
}

void *_sbrk(ptrdiff_t incr)
{
  extern char end;
  extern char _estack;
  static char *heap_end;
  char *prev_heap_end;

  if (heap_end == 0)
  {
    heap_end = &end;
  }

  prev_heap_end = heap_end;

  if ((heap_end + incr) > &_estack)
  {
    errno = ENOMEM;
    return (void *)-1;
  }

  heap_end += incr;
  return prev_heap_end;
}
