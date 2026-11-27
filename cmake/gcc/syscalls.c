/**
 * Minimal newlib syscall stubs for bare-metal/FreeRTOS STM32F407 build.
 * Avoids GNU ld "is not implemented and will always fail" warnings under GCC 12+.
 */

#include <errno.h>
#include <sys/stat.h>
#include <sys/times.h>
#include <unistd.h>

__attribute__((weak)) int __io_putchar(int ch)
{
    (void)ch;
    return ch;
}

__attribute__((weak)) int __io_getchar(void)
{
    return 0;
}

int _getpid(void)
{
    return 1;
}

int _kill(int pid, int sig)
{
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

void _exit(int status)
{
    _kill(status, -1);
    while (1)
    {
    }
}

__attribute__((weak)) int _read(int file, char *ptr, int len)
{
    (void)file;
    int i;
    for (i = 0; i < len; i++)
    {
        *ptr++ = (char)__io_getchar();
    }
    return len;
}

__attribute__((weak)) int _write(int file, char *ptr, int len)
{
    (void)file;
    int i;
    for (i = 0; i < len; i++)
    {
        __io_putchar(*ptr++);
    }
    return len;
}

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
