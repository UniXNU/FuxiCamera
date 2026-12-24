#ifndef STUB_IOKIT_IOSERVICE_H
#define STUB_IOKIT_IOSERVICE_H
#include <IOKit/IOLib.h>
#include <libkern/c++/OSObject.h>

struct IORegistryPlane;
extern const IORegistryPlane *const gIODTPlane;

class IORegistryEntry : public OSObject {
public:
    static IORegistryEntry *fromPath(const char *path, const IORegistryPlane *plane);
    virtual void setName(const char *name) { (void)name; }
    virtual OSObject *getProperty(const char *aKey) const { (void)aKey; return nullptr; }
    virtual bool setProperty(const char *aKey, OSObject *anObject) { (void)aKey; (void)anObject; return true; }
    virtual bool setProperty(const char *aKey, const char *cString) { (void)aKey; (void)cString; return true; }
    virtual bool setProperty(const char *aKey, unsigned long long aValue, unsigned int aNumberOfBits) {
        (void)aKey; (void)aValue; (void)aNumberOfBits; return true;
    }
};

class IOService : public IORegistryEntry {
public:
    static IOService *getPlatform();
    static IOService *waitForMatchingService(OSDictionary *matching, uint64_t timeout);
    virtual bool attach(IOService *provider) { (void)provider; return true; }
    virtual bool start(IOService *provider) { (void)provider; return true; }
    virtual void stop(IOService *provider) { (void)provider; }
    virtual void registerService(IOOptionBits options = 0U) { (void)options; }
    virtual bool terminate(IOOptionBits options = 0U) { (void)options; return true; }
};
#endif
