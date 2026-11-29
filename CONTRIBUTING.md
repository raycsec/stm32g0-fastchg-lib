# Contributing to `libfastchg-g0`

## Engineering Standards
- Strict ISO C99 (`-std=c99 -Wall -Wextra -Wpedantic -Werror`), zero dynamic allocation (`malloc`/`free` forbidden), zero floating-point in hot paths.
- Never commit proprietary OEM authentication keys, HMAC/AES secrets, or vendor private LUTs; all secrets must be injected at runtime via `fastchg_vendor_keys_t`.
- Every new protocol branch or errata workaround must include corresponding unit tests in `tests/test_suite.c` and pass `make clean && make all && make test`.
