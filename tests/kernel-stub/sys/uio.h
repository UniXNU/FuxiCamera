#ifndef STUB_SYS_UIO_H
#define STUB_SYS_UIO_H
#include <stdint.h>
enum uio_rw { UIO_READ, UIO_WRITE };
enum uio_seg { UIO_USERSPACE = 0, UIO_SYSSPACE = 2 };
#endif
