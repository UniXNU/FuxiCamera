#ifndef STUB_IOKIT_IOUSERCLIENT_H
#define STUB_IOKIT_IOUSERCLIENT_H
#include <IOKit/IOService.h>
#include <IOKit/IOMemoryDescriptor.h>

static constexpr unsigned int kIOClientPrivilegeAdministrator = 0U;
typedef io_user_reference_t OSAsyncReference64[8];

struct IOExternalMethodDispatch;
struct IOExternalMethodArguments {
    uint32_t            version;
    uint32_t            selector;
    mach_port_t         asyncWakePort;
    io_user_reference_t *asyncReference;
    uint32_t            asyncReferenceCount;
    const uint64_t     *scalarInput;
    uint32_t            scalarInputCount;
    const void         *structureInput;
    uint32_t            structureInputSize;
    IOMemoryDescriptor *structureInputDescriptor;
    uint64_t           *scalarOutput;
    uint32_t            scalarOutputCount;
    void               *structureOutput;
    uint32_t            structureOutputSize;
    IOMemoryDescriptor *structureOutputDescriptor;
    uint32_t            structureOutputDescriptorSize;
};

class IOUserClient : public IOService {
protected:
    static void setAsyncReference64(OSAsyncReference64 asyncRef, mach_port_t wakePort,
                                    mach_vm_address_t callback, io_user_reference_t refcon);
    static void setAsyncReference64(OSAsyncReference64 asyncRef, mach_port_t wakePort,
                                    mach_vm_address_t callback, io_user_reference_t refcon, task_t task);
    static IOReturn sendAsyncResult64(OSAsyncReference64 reference, IOReturn result,
                                      io_user_reference_t args[], UInt32 numArgs);
public:
    static IOReturn clientHasPrivilege(void *securityToken, const char *privilegeName);
    static IOReturn clientHasPrivilege(void *securityToken, unsigned int privilege);
    static OSObject *copyClientEntitlement(task_t task, const char *entitlement);
    virtual bool initWithTask(task_t owningTask, void *securityID, UInt32 type, OSDictionary *properties) {
        (void)owningTask; (void)securityID; (void)type; (void)properties; return true;
    }
    virtual IOReturn clientClose() { return kIOReturnSuccess; }
    virtual IOReturn clientDied() { return kIOReturnSuccess; }
    virtual IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *arguments,
                                    IOExternalMethodDispatch *dispatch, OSObject *target, void *reference) {
        (void)selector; (void)arguments; (void)dispatch; (void)target; (void)reference;
        return kIOReturnUnsupported;
    }
};
#endif
