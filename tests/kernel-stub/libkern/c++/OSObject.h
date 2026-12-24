#ifndef STUB_LIBKERN_OSOBJECT_H
#define STUB_LIBKERN_OSOBJECT_H
#include <IOKit/IOLib.h>

class OSObject {
public:
    virtual ~OSObject() = default;
    virtual bool init() { return true; }
    virtual void free() {}
    virtual void retain() const {}
    virtual void release() const {}
};

class OSMetaClass {
public:
    static void *preModLoad(const char *kmodName);
    static OSReturn postModLoad(void *handle);
};

class OSBoolean : public OSObject {
public:
    bool getValue() const { return false; }
};
extern OSBoolean *const kOSBooleanTrue;
extern OSBoolean *const kOSBooleanFalse;

class OSData : public OSObject {
public:
    static OSData *withBytes(const void *bytes, unsigned int numBytes);
    unsigned int getLength() const { return 0U; }
    const void *getBytesNoCopy() const { return nullptr; }
};

class OSString : public OSObject {
public:
    static OSString *withCString(const char *cString);
};

class OSNumber : public OSObject {
public:
    uint32_t unsigned32BitValue() const { return 0U; }
};

class OSArray : public OSObject {
public:
    static OSArray *withObjects(const OSObject *values[], unsigned int count);
};

class OSDictionary : public OSObject {
public:
    static OSDictionary *withCapacity(unsigned int capacity);
    bool setObject(const char *key, const OSObject *anObject) { (void)key; (void)anObject; return true; }
};

#define OSDeclareDefaultStructors(className) \
    public: \
        static className *alloc(); \
        className() = default; \
        ~className() override = default;

#define OSDefineMetaClassAndStructors(className, superName) \
    className *className::alloc() { return new className(); }

#define OSTypeAlloc(type) (type::alloc())
#define OSDynamicCast(type, inst) (static_cast<type *>(inst))
#define OSSafeReleaseNULL(inst) do { if (inst) { (inst)->release(); (inst) = nullptr; } } while (0)
#endif
