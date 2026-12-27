#!/usr/bin/env python3
"""Fail the application link if zstd's compressor is in the ELF.

The Valve Board never compresses SEDSnet payloads, and its link sends
ZSTD_compress to a stub (Core/Src/zstd_compress_off.c), so the compressor
(about 28 KB) stays out. A SEDSnet or zstd-safe update could reach the
compressor through another entry point (zstd-safe's `with-rust-allocator`
uses ZSTD_compressCCtx) and bring it back while the image still fits.

Usage: check_no_zstd_compressor.py <nm> <elf>
"""
import re
import subprocess
import sys

# LTO adds suffixes such as .constprop.0 or .lto_priv.1 to local symbols.
COMPRESSOR = re.compile(
    r'^(ZSTD_compress|ZSTD_compress(CCtx|2|Block_|Stream)\w*|ZSTD_initStaticCCtx\w*|ZSTD_createCCtx\w*)(\.|$)')


def compressor_symbols(nm_output):
    found = []
    for line in nm_output.splitlines():
        parts = line.split()
        if len(parts) >= 3 and COMPRESSOR.match(parts[-1]):
            found.append(parts[-1])
    return sorted(set(found))


def main(argv):
    if len(argv) != 3:
        print(__doc__.strip().splitlines()[-1], file=sys.stderr)
        return 2
    nm = subprocess.run([argv[1], argv[2]], capture_output=True, text=True, check=True).stdout
    found = compressor_symbols(nm)
    if found:
        print('error: zstd compressor linked into %s (the ZSTD_compress stub no longer covers '
              'SEDSnet\'s compression call): %s' % (argv[2], ', '.join(found)), file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
