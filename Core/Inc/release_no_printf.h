#ifndef RELEASE_NO_PRINTF_H
#define RELEASE_NO_PRINTF_H

#include <stdio.h>

/* The release USB writer discards every byte. Keep normal argument evaluation
 * and compiler format diagnostics. All console call sites discard the result. */
static inline __attribute__((format(__printf__, 1, 2)))
void release_console_discard(const char *format, ...)
{
    (void)format;
}

#undef printf
#define printf(...) release_console_discard(__VA_ARGS__)
#endif
