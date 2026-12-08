#include <stddef.h>
#include "talos_abi.h"
#include "talos_msgs.h"

_Static_assert(sizeof(TalosMsgHeader) == 64, "MsgHeader must be 64 bytes");
_Static_assert(_Alignof(TalosMsgHeader) == 64, "MsgHeader must be 64-byte aligned");
_Static_assert(offsetof(TalosMsgHeader, magic) == 0, "MsgHeader.magic offset");
_Static_assert(offsetof(TalosMsgHeader, type_hash) == 8, "MsgHeader.type_hash offset");
_Static_assert(offsetof(TalosMsgHeader, seq) == 16, "MsgHeader.seq offset");
_Static_assert(offsetof(TalosMsgHeader, timestamp_ns) == 24, "MsgHeader.timestamp_ns offset");
_Static_assert(offsetof(TalosMsgHeader, payload_len) == 32, "MsgHeader.payload_len offset");
_Static_assert(offsetof(TalosMsgHeader, hw_desc) == 44, "MsgHeader.hw_desc offset");

_Static_assert(sizeof(TalosMetaHeader) == 64, "MetaHeader must be 64 bytes");
_Static_assert(_Alignof(TalosMetaHeader) == 64, "MetaHeader must be 64-byte aligned");
_Static_assert(offsetof(TalosMetaHeader, payload_offset) == 8, "MetaHeader.payload_offset offset");
_Static_assert(offsetof(TalosMetaHeader, width) == 16, "MetaHeader.width offset");
_Static_assert(offsetof(TalosMetaHeader, frame_id_hash) == 32, "MetaHeader.frame_id_hash offset");
_Static_assert(offsetof(TalosMetaHeader, hw_desc) == 48, "MetaHeader.hw_desc offset");

_Static_assert(sizeof(TalosHwBufferDescriptor) == 16, "HwBufferDescriptor size");
_Static_assert(sizeof(TalosParamValue) == 72, "ParamValue size");
_Static_assert(sizeof(TalosControlCommand) == 128, "ControlCommand size");
_Static_assert(_Alignof(TalosControlCommand) == 64, "ControlCommand alignment");

_Static_assert(sizeof(TalosImage) == 64, "Image metadata size");
_Static_assert(_Alignof(TalosImage) == 64, "Image metadata alignment");
_Static_assert(offsetof(TalosImage, width) == 0, "Image.width offset");
_Static_assert(offsetof(TalosImage, stride) == 8, "Image.stride offset");
_Static_assert(offsetof(TalosImage, hw_desc) == 24, "Image.hw_desc offset");

_Static_assert(sizeof(TalosPointCloud) == 64, "PointCloud metadata size");
_Static_assert(_Alignof(TalosPointCloud) == 64, "PointCloud metadata alignment");
_Static_assert(sizeof(TalosTensor) == 64, "Tensor metadata size");
_Static_assert(_Alignof(TalosTensor) == 64, "Tensor metadata alignment");
_Static_assert(sizeof(TalosImu) == 128, "Imu size");
_Static_assert(_Alignof(TalosImu) == 64, "Imu alignment");
_Static_assert(sizeof(TalosOdometry) == 192, "Odometry size");
_Static_assert(sizeof(TalosDetection2D) == 28, "Detection2D size");
_Static_assert(sizeof(TalosDetection2DArray) == 7296, "Detection2DArray size");
_Static_assert(_Alignof(TalosDetection2DArray) == 64, "Detection2DArray alignment");

int main(void) {
    return 0;
}
