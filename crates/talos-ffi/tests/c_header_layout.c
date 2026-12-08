/* C11 layout checks for the FFI header (compiled by scripts/check_headers.sh). */
#include <stddef.h>

#include "talos.h"

_Static_assert(sizeof(TalosMsgHeader) == 64, "MsgHeader must stay 64 bytes");
_Static_assert(TalosOK == 0, "TalosOK must be 0");
_Static_assert(TalosINVALID_ARGUMENT == 1, "error code order is ABI");
_Static_assert(TalosNOT_FOUND == 2, "error code order is ABI");
_Static_assert(TalosTIMEOUT == 4, "error code order is ABI");
_Static_assert(sizeof(TalosNode *) == sizeof(void *), "handles are opaque pointers");

void talos_c_header_probe(void);
void talos_c_header_probe(void) {}
