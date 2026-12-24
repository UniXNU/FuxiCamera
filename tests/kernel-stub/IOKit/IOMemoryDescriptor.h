#ifndef STUB_IOKIT_IOMEMORYDESCRIPTOR_H
#define STUB_IOKIT_IOMEMORYDESCRIPTOR_H
#include <IOKit/IOLib.h>

class IOMemoryMap {
public:
    virtual ~IOMemoryMap() = default;
    virtual uint64_t getVirtualAddress() const = 0;
    virtual IOByteCount getLength() const { return 0U; }
    virtual void retain() const {}
    virtual void release() = 0;
};

class IOMemoryDescriptor {
public:
    virtual ~IOMemoryDescriptor() = default;
    static IOMemoryDescriptor *withAddressRange(mach_vm_address_t address, IOByteCount length,
                                                IOOptionBits options, task_t task);
    virtual IOByteCount getLength() const { return 0U; }
    virtual IOReturn prepare(IOOptionBits = 0U) { return kIOReturnSuccess; }
    virtual IOReturn complete(IOOptionBits = 0U) { return kIOReturnSuccess; }
    virtual IOByteCount readBytes(IOByteCount offset, void *bytes, IOByteCount length) {
        (void)offset; (void)bytes; (void)length; return 0U;
    }
    virtual IOByteCount writeBytes(IOByteCount offset, const void *bytes, IOByteCount length) {
        (void)offset; (void)bytes; (void)length; return 0U;
    }
    virtual IOMemoryMap *map(IOOptionBits = 0U) { return nullptr; }
    virtual void release() {}
};
#endif
