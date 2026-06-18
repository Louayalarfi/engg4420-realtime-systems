#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>
#include <unistd.h>

int _close(int fd) {
  (void)fd;
  errno = ENOSYS;
  return -1;
}

int _fstat(int fd, struct stat *st) {
  (void)fd;
  if (st) st->st_mode = S_IFCHR;      // report a TTY-like device
  return 0;
}

int _isatty(int fd) {
  (void)fd;
  return 1;
}

off_t _lseek(int fd, off_t offset, int whence) {
  (void)fd; (void)offset; (void)whence;
  errno = ENOSYS;
  return (off_t)-1;
}

int _read(int fd, char *ptr, int len) {
  (void)fd; (void)ptr; (void)len;
  errno = ENOSYS;
  return -1;
}

int _kill(pid_t pid, int sig) {
  (void)pid; (void)sig;
  errno = ENOSYS;
  return -1;
}

pid_t _getpid(void) {
  return 1;
}
