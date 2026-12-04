#include <stdio.h>
#include <stdlib.h>
#include <errno.h>
#include <signal.h>
#include <sys/stat.h>

extern int errno;
static char * stack_ptr __asm("sp");

#define SYSCALLS_WRITE  uart1_write
#define SYSCALLS_READ   uart1_read
#define SYSCALLS_AVAILABLE  uart1_available

__attribute__((weak)) int _write(int file, char *ptr, int len) {
    extern int SYSCALLS_WRITE(const char *buf, int len);
    if(file != 1){
        return 0;
    }
	return SYSCALLS_WRITE(ptr, len);;
}

__attribute__((weak)) int _read(int file, char *ptr, int len) {
    extern int SYSCALLS_READ(char *buf, int len);
    extern int SYSCALLS_AVAILABLE(void);
    if(file == 0){
        while(SYSCALLS_AVAILABLE() == 0);
        SYSCALLS_READ(ptr, 1);
        return 1;
    }
    return SYSCALLS_READ(ptr, len);
}

int _getpid(void) { return 1; }
int _kill(int pid, int sig){(void)pid; (void)sig; errno = EINVAL; return -1; }
int _close(int file) {(void)file; return -1;}
int _fstat(int file, struct stat *st) {(void)file;	st->st_mode = S_IFCHR; return 0; }
int _isatty(int file){ (void)file; return 1; }
int _lseek(int file, int ptr, int dir){(void)file; (void)ptr; (void)dir; return 0; }
int _open(char *path, int flags, ...) {	/* Pretend like we always fail */ (void)path; (void)flags; return -1; }

char *_sbrk(int incr)
{
	extern char end asm("end");
	static char *heap_end;
	char *prev_heap_end;

	if (heap_end == 0)
		heap_end = &end;

	prev_heap_end = heap_end;
	if (heap_end + incr > stack_ptr)
	{
		errno = ENOMEM;
		return (char *) -1;
	}

	heap_end += incr;

	return (char *) prev_heap_end;
}
