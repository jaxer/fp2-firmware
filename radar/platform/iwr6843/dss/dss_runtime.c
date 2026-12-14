#include <stddef.h>

// The freestanding C674x compiler uses this for large aggregate zero fills.
// Volatile stores keep the zero-fill usable for shared memory.
void *memset(void *destination, int value, size_t count) {
    volatile unsigned char *bytes = destination;
    for (size_t i = 0; i < count; ++i) {
        bytes[i] = (unsigned char)value;
    }
    return destination;
}
