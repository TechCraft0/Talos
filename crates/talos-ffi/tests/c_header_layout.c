/* C11 layout checks for the FFI header (compiled by scripts/check_headers.sh). */
#include <stddef.h>
#include <stdint.h>

#include "talos.h"
#include "talos_msgs.h"

_Static_assert(sizeof(TalosMsgHeader) == 64, "MsgHeader must stay 64 bytes");
_Static_assert(TalosOK == 0, "TalosOK must be 0");
_Static_assert(TalosINVALID_ARGUMENT == 1, "error code order is ABI");
_Static_assert(TalosNOT_FOUND == 2, "error code order is ABI");
_Static_assert(TalosTIMEOUT == 4, "error code order is ABI");
_Static_assert(sizeof(TalosNode *) == sizeof(void *), "handles are opaque pointers");

/* P1-1: QoS presets are part of the C ABI. */
_Static_assert(sizeof(TalosQos) == 4, "TalosQos must stay 32-bit");
_Static_assert(TalosQos_Sensor == 0, "TalosQos::Sensor must be 0");
_Static_assert(TalosQos_State == 1, "TalosQos::State must be 1");
_Static_assert(TalosQos_Command == 2, "TalosQos::Command must be 2");

/* P1-4: stable type hashes are exported to C consumers. */
_Static_assert(TALOS_WAIT_FOREVER == UINT64_MAX, "TALOS_WAIT_FOREVER must be UINT64_MAX");
_Static_assert(TALOS_MSG_IMAGE_TYPE_HASH == 0x95fa0f2b71faca03ull, "Image type hash drifted");
_Static_assert(TALOS_MSG_ODOMETRY_TYPE_HASH == 0x9bc5de8456b4e67dull, "Odometry type hash drifted");
_Static_assert(TALOS_MSG_DETECTION2D_ARRAY_TYPE_HASH == 0x4b7fcb55d8fd96fcull,
               "Detection2DArray type hash drifted");

void talos_c_header_probe(void);
void talos_c_header_probe(void) {}
