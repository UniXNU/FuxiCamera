#ifndef STUB_KERN_THREAD_H
#define STUB_KERN_THREAD_H
#include <IOKit/IOLib.h>
typedef void *thread_t;
typedef int kern_return_t;
#ifndef KERN_SUCCESS
#define KERN_SUCCESS 0
#endif
typedef void (*thread_continue_t)(void *, int);
kern_return_t kernel_thread_start(thread_continue_t continuation, void *parameter, thread_t *new_thread);
void          thread_set_thread_name(thread_t thread, const char *name);
kern_return_t thread_terminate(thread_t thread);
void          thread_deallocate(thread_t thread);
#endif
