#ifndef BOARD_TEXT_H
#define BOARD_TEXT_H
#include <stddef.h>

/* Builds the board's warning texts without newlib's snprintf, which took about
 * 1.7 KB of flash for five call sites. The output equals snprintf's for the
 * same text and %s/%u/%ld/%02ld conversions: at most size - 1 characters, then
 * a terminating NUL, truncated where snprintf truncates. */
typedef struct {
    char *out;
    size_t size;
    size_t at; /* characters written so far, as snprintf's clamped length */
} board_text_t;

void board_text_begin(board_text_t *text, char *out, size_t size);
void board_text_put(board_text_t *text, const char *s);              /* %s */
void board_text_put_unsigned(board_text_t *text, unsigned long value,
                             unsigned width);                        /* %lu, %0<width>lu */
void board_text_put_signed(board_text_t *text, long value);         /* %ld */

#endif
