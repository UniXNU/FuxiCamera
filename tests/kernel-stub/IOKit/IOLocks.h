#ifndef STUB_IOKIT_IOLOCKS_H
#define STUB_IOKIT_IOLOCKS_H
struct IOLock;
struct IOSimpleLock;
typedef int IOInterruptState;

IOLock *IOLockAlloc(void);
void IOLockFree(IOLock *lk);
void IOLockLock(IOLock *lk);
void IOLockUnlock(IOLock *lk);

IOSimpleLock *IOSimpleLockAlloc(void);
void IOSimpleLockFree(IOSimpleLock *lk);
void IOSimpleLockLock(IOSimpleLock *lk);
void IOSimpleLockUnlock(IOSimpleLock *lk);
IOInterruptState IOSimpleLockLockDisableInterrupt(IOSimpleLock *lk);
void IOSimpleLockUnlockEnableInterrupt(IOSimpleLock *lk, IOInterruptState state);
#endif
