#ifndef STUB_SYS_VNODE_H
#define STUB_SYS_VNODE_H
#include <stdint.h>
#include <sys/uio.h>
#define IO_NODELOCKED 0x0008
typedef struct stub_vnode *vnode_t;
typedef struct stub_vfs_context *vfs_context_t;
typedef struct stub_ucred *kauth_cred_t;
typedef struct stub_proc *proc_t;
typedef char *caddr_t;
/* No file exists on the host. */
static inline vfs_context_t vfs_context_kernel(void) { return nullptr; }
static inline kauth_cred_t  vfs_context_ucred(vfs_context_t) { return nullptr; }
static inline proc_t        vfs_context_proc(vfs_context_t) { return nullptr; }
static inline int vnode_open(const char *, int, int, int, vnode_t *, vfs_context_t) { return 2; }
static inline int vnode_close(vnode_t, int, vfs_context_t) { return 0; }
static inline int vn_rdwr(enum uio_rw, vnode_t, caddr_t, int, int64_t, enum uio_seg, int, kauth_cred_t, int *, proc_t) { return 5; }
#endif
