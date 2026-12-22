#ifndef SERIAL_DEV_H
#define SERIAL_DEV_H

// #include <termios.h>

#include <unistd.h>
#include <fcntl.h>
#include <sys/signal.h>
#include <sys/types.h>
#include <sys/time.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <asm/ioctls.h>
#include <linux/serial.h>
#include <asm/termbits.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <string.h>
#include <unistd.h>
#include <semaphore.h>
#include <sys/mman.h>
#include <signal.h>
#include <pthread.h>
#include <sched.h> // for sched_yield()
#include <assert.h>
#include <sys/resource.h>
#include <math.h>
#include <dirent.h>
#include <sys/time.h>
#include <errno.h>
#include <string.h>
#include <stdint.h>
#include <sys/signal.h>
// #include <termios.h>
#include <ctype.h>
#include "netapi.h"
#include "serial_dev.h"
#include <math.h>
#include <sys/select.h>
//#include <stropts.h>
#define _POSIX_SOURCE 1         //POSIX compliant source

/*
 * Very useful serial interface - you might wanna use it
 * if you want to change the sickd or customise it
 */


  int sd_setup(char *dn);
  // int sd_kill();
  // int sd_set_blocking();
  // int sd_set_nonblocking();
  // int sd_get_options();
  // int sd_set_options();
  // int sd_set_speed(int speed);
  // int sd_get_speed();
  ssize_t sd_write(char *stringdata);
  ssize_t sd_read(size_t len);
  ssize_t sd_writen(char *buf, size_t count);
  ssize_t sd_readn(char *buf, size_t count);
  // int sd_setflags(int flags);
  // int sd_getflags(int flags);
  // int sd_iflush();
  // int sd_oflush();
  int sd_ioflush();

#endif
