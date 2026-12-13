// Minimal C++ runtime support for a no-exceptions, RTOS-based target.
// Routes global new/delete to the FreeRTOS heap so all dynamic memory is accounted for in one place.

#include <cstddef>
#include <new>

#include "FreeRTOS.h"

void* operator new(std::size_t size) {
    void* p = pvPortMalloc(size);
    configASSERT(p != nullptr);  // no exceptions: fail loudly instead of throwing std::bad_alloc
    return p;
}
void* operator new[](std::size_t size) { return operator new(size); }
void* operator new(std::size_t size, const std::nothrow_t&) noexcept { return pvPortMalloc(size); }
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept { return pvPortMalloc(size); }

void operator delete(void* p) noexcept { vPortFree(p); }
void operator delete[](void* p) noexcept { vPortFree(p); }
void operator delete(void* p, std::size_t) noexcept { vPortFree(p); }
void operator delete[](void* p, std::size_t) noexcept { vPortFree(p); }

extern "C" void __cxa_pure_virtual() { configASSERT(false); }
