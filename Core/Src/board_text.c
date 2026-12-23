#include "board_text.h"

static void put_char(board_text_t *text, char c)
{
    if (text->at + 1u < text->size) {
        text->out[text->at++] = c;
        text->out[text->at] = '\0';
    }
}

void board_text_begin(board_text_t *text, char *out, size_t size)
{
    text->out = out;
    text->size = size;
    text->at = 0u;
    if (size != 0u) out[0] = '\0';
}

void board_text_put(board_text_t *text, const char *s)
{
    while (*s != '\0') put_char(text, *s++);
}

void board_text_put_unsigned(board_text_t *text, unsigned long value, unsigned width)
{
    char digits[20]; /* any unsigned long, also on 64-bit hosts */
    unsigned n = 0u;
    do { digits[n++] = (char)('0' + value % 10u); value /= 10u; } while (value != 0u);
    while (width > n) { put_char(text, '0'); --width; }
    while (n != 0u) put_char(text, digits[--n]);
}

void board_text_put_signed(board_text_t *text, long value)
{
    if (value < 0) put_char(text, '-');
    board_text_put_unsigned(text, value < 0 ? 0ul - (unsigned long)value : (unsigned long)value, 0u);
}
