/*
 * The Valve Board never compresses a SEDSnet payload: telemetry.c sets the
 * runtime payload compression threshold to SIZE_MAX before the router exists.
 * SEDSnet's one compression call, zstd_safe::compress (ZSTD_compress), still
 * links the whole zstd compressor, about 28 KB of flash this board never runs.
 *
 * The application link wraps ZSTD_compress (-Wl,--wrap=ZSTD_compress), so
 * SEDSnet's call lands here and the compressor drops out of the image. Receive
 * and decompression are unchanged (and cannot allocate its DCtx on this board
 * either; see row 848). The link fails if a compressor symbol is still in the
 * ELF (cmake/check_no_zstd_compressor.py).
 *
 * If the call were ever reached, the result is the one ZSTD_compress always
 * gave on this board: its workspace malloc (at least 18.9 KiB) cannot succeed
 * from the newlib heap, so it returned ZSTD_error_memory_allocation, and
 * SEDSnet sent the payload uncompressed.
 */
#include <stddef.h>

/* zstd_errors.h: ZSTD_error_memory_allocation = 64; errors are -(code). */
#define ZSTD_COMPRESS_OFF_MEMORY_ALLOCATION ((size_t)-64)

size_t __wrap_ZSTD_compress(void *dst, size_t dst_capacity, const void *src,
                            size_t src_size, int compression_level);

size_t __wrap_ZSTD_compress(void *dst, size_t dst_capacity, const void *src,
                            size_t src_size, int compression_level)
{
    (void)dst;
    (void)dst_capacity;
    (void)src;
    (void)src_size;
    (void)compression_level;
    return ZSTD_COMPRESS_OFF_MEMORY_ALLOCATION;
}
