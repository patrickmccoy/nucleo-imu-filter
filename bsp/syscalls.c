// Minimal newlib system calls for a bare-metal target.
// stdout/stderr go to USART2 (ST-LINK virtual COM port); there is no stdin or filesystem.

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <sys/stat.h>
#include <sys/types.h>

#undef errno
extern int errno;

void bsp_uart_write(const char* data, size_t len);  // bsp/uart.cpp

int _write(int fd, const char* buf, int len) {
    if (fd != 1 && fd != 2) {
        errno = EBADF;
        return -1;
    }
    bsp_uart_write(buf, (size_t)len);
    return len;
}

int _read(int fd, char* buf, int len) {
    (void)fd;
    (void)buf;
    (void)len;
    return 0;  // EOF
}

// Heap for newlib's malloc: from the end of .bss up to the reserved main stack.
extern char end;           // linker script
extern char __heap_limit;  // linker script

void* _sbrk(ptrdiff_t incr) {
    static char* heap_end = &end;
    char* prev = heap_end;
    if (heap_end + incr > &__heap_limit) {
        errno = ENOMEM;
        return (void*)-1;
    }
    heap_end += incr;
    return prev;
}

int _close(int fd) {
    (void)fd;
    return -1;
}

int _fstat(int fd, struct stat* st) {
    (void)fd;
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int fd) {
    (void)fd;
    return 1;
}

int _lseek(int fd, int ptr, int dir) {
    (void)fd;
    (void)ptr;
    (void)dir;
    return 0;
}

int _getpid(void) { return 1; }

int _kill(int pid, int sig) {
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

void _exit(int status) {
    (void)status;
    __asm volatile("bkpt #0");
    for (;;) {
    }
}
