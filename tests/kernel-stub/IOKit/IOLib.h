#ifndef STUB_IOKIT_IOLIB_H
#define STUB_IOKIT_IOLIB_H
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>

typedef int32_t IOReturn;
typedef uint32_t IOOptionBits;
typedef uint64_t IOByteCount;
typedef uint64_t addr64_t;
typedef uint64_t mach_vm_address_t;
typedef uint64_t io_user_reference_t;
typedef uint32_t UInt32;
typedef uint32_t mach_port_t;
typedef void *task_t;
typedef void *event_t;
typedef int32_t OSReturn;

static constexpr IOReturn kIOReturnSuccess      = 0;
static constexpr IOReturn kIOReturnError        = static_cast<IOReturn>(0xE00002BCU);
static constexpr IOReturn kIOReturnNoMemory     = static_cast<IOReturn>(0xE00002BDU);
static constexpr IOReturn kIOReturnNoResources  = static_cast<IOReturn>(0xE00002BEU);
static constexpr IOReturn kIOReturnNoDevice     = static_cast<IOReturn>(0xE00002C0U);
static constexpr IOReturn kIOReturnBadArgument  = static_cast<IOReturn>(0xE00002C2U);
static constexpr IOReturn kIOReturnUnsupported  = static_cast<IOReturn>(0xE00002C7U);
static constexpr IOReturn kIOReturnVMError      = static_cast<IOReturn>(0xE00002C8U);
static constexpr IOReturn kIOReturnIOError      = static_cast<IOReturn>(0xE00002CAU);
static constexpr IOReturn kIOReturnUnderrun     = static_cast<IOReturn>(0xE00002E7U);
static constexpr IOReturn kIOReturnOverrun      = static_cast<IOReturn>(0xE00002E8U);
static constexpr IOReturn kIOReturnAborted      = static_cast<IOReturn>(0xE00002EBU);
static constexpr IOReturn kIOReturnTimeout      = static_cast<IOReturn>(0xE00002D6U);
static constexpr IOReturn kIOReturnNotReady     = static_cast<IOReturn>(0xE00002D8U);
static constexpr IOReturn kIOReturnNotPermitted = static_cast<IOReturn>(0xE00002E2U);
static constexpr IOReturn kIOReturnNoPower      = static_cast<IOReturn>(0xE00002E3U);
static constexpr IOReturn kIOReturnNoMedia      = static_cast<IOReturn>(0xE00002E4U);
static constexpr OSReturn kOSReturnSuccess      = 0;

static constexpr IOOptionBits kIOMapAnywhere               = 1u;
static constexpr IOOptionBits kIOMapInhibitCache           = 2u;
static constexpr IOOptionBits kIOMapWriteCombineCache      = 0x00000400u; /* XNU: kIOWriteCombineCache (4) << 8 */
static constexpr IOOptionBits kIODirectionOut              = 1u;
static constexpr IOOptionBits kIODirectionIn               = 2u;
static constexpr IOOptionBits kIODirectionInOut            = 3u;
static constexpr IOOptionBits kIOMemoryPhysicallyContiguous = 4u;
static constexpr IOOptionBits kIOMemoryMapperNone          = 8u;
static constexpr IOOptionBits kIOMemoryIncoherentIOFlush   = 16u;

extern task_t kernel_task;

void IODelay(uint32_t us);
void IOSleep(uint32_t ms);
void *IOMalloc(size_t sz);
void IOFree(void *p, size_t sz);
void *IOMallocData(size_t sz);
void IOFreeData(void *p, size_t sz);
void IOLog(const char *fmt, ...);
#endif
