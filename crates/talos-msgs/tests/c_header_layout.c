#include <stddef.h>
#include "talos_abi.h"
#include "talos_msgs.h"

#if defined(__cplusplus)
#define TALOS_STATIC_ASSERT(cond, msg) static_assert(cond, msg)
#define TALOS_ALIGNOF(type) alignof(type)
#else
#define TALOS_STATIC_ASSERT(cond, msg) _Static_assert(cond, msg)
#define TALOS_ALIGNOF(type) _Alignof(type)
#endif

TALOS_STATIC_ASSERT(sizeof(TalosMsgHeader) == 64, "MsgHeader must be 64 bytes");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosMsgHeader) == 64, "MsgHeader must be 64-byte aligned");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, magic) == 0, "MsgHeader.magic offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, version) == 4, "MsgHeader.version offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, header_len) == 6, "MsgHeader.header_len offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, type_hash) == 8, "MsgHeader.type_hash offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, seq) == 16, "MsgHeader.seq offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, timestamp_ns) == 24, "MsgHeader.timestamp_ns offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, payload_len) == 32, "MsgHeader.payload_len offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, pub_node_id) == 36, "MsgHeader.pub_node_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, mem_backend) == 40, "MsgHeader.mem_backend offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, flags) == 41, "MsgHeader.flags offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, hw_desc) == 44, "MsgHeader.hw_desc offset");
TALOS_STATIC_ASSERT(offsetof(TalosMsgHeader, reserved1) == 60, "MsgHeader.reserved1 offset");

TALOS_STATIC_ASSERT(sizeof(TalosHwBufferDescriptor) == 16, "HwBufferDescriptor size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosHwBufferDescriptor) == 4, "HwBufferDescriptor alignment");
TALOS_STATIC_ASSERT(offsetof(TalosHwBufferDescriptor, pool_id) == 0, "HwBufferDescriptor.pool_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosHwBufferDescriptor, slot_index) == 4, "HwBufferDescriptor.slot_index offset");
TALOS_STATIC_ASSERT(offsetof(TalosHwBufferDescriptor, dma_fd) == 8, "HwBufferDescriptor.dma_fd offset");
TALOS_STATIC_ASSERT(offsetof(TalosHwBufferDescriptor, flags) == 12, "HwBufferDescriptor.flags offset");

TALOS_STATIC_ASSERT(sizeof(TalosParamValue) == 72, "ParamValue size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosParamValue) == 8, "ParamValue alignment");
TALOS_STATIC_ASSERT(offsetof(TalosParamValue, kind) == 0, "ParamValue.kind offset");
TALOS_STATIC_ASSERT(offsetof(TalosParamValue, reserved) == 1, "ParamValue.reserved offset");
TALOS_STATIC_ASSERT(offsetof(TalosParamValue, data) == 8, "ParamValue.data offset");
TALOS_STATIC_ASSERT(sizeof(TalosParamData) == 64, "ParamData size");

TALOS_STATIC_ASSERT(sizeof(TalosControlCommand) == 128, "ControlCommand size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosControlCommand) == 64, "ControlCommand alignment");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, magic) == 0, "ControlCommand.magic offset");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, request_id) == 8, "ControlCommand.request_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, node_id) == 16, "ControlCommand.node_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, param_id) == 20, "ControlCommand.param_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, value) == 24, "ControlCommand.value offset");
TALOS_STATIC_ASSERT(offsetof(TalosControlCommand, reserved) == 96, "ControlCommand.reserved offset");

TALOS_STATIC_ASSERT(sizeof(TalosImu) == 128, "Imu size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosImu) == 64, "Imu alignment");
TALOS_STATIC_ASSERT(offsetof(TalosImu, header) == 0, "Imu.header offset");
TALOS_STATIC_ASSERT(offsetof(TalosImu, accel) == 64, "Imu.accel offset");
TALOS_STATIC_ASSERT(offsetof(TalosImu, gyro) == 76, "Imu.gyro offset");

TALOS_STATIC_ASSERT(sizeof(TalosOdometry) == 192, "Odometry size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosOdometry) == 64, "Odometry alignment");
TALOS_STATIC_ASSERT(offsetof(TalosOdometry, header) == 0, "Odometry.header offset");
TALOS_STATIC_ASSERT(offsetof(TalosOdometry, position) == 64, "Odometry.position offset");
TALOS_STATIC_ASSERT(offsetof(TalosOdometry, orientation) == 88, "Odometry.orientation offset");
TALOS_STATIC_ASSERT(offsetof(TalosOdometry, linear_velocity) == 120, "Odometry.linear_velocity offset");
TALOS_STATIC_ASSERT(offsetof(TalosOdometry, angular_velocity) == 144, "Odometry.angular_velocity offset");

TALOS_STATIC_ASSERT(sizeof(TalosDetection2D) == 28, "Detection2D size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosDetection2D) == 4, "Detection2D alignment");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, x) == 0, "Detection2D.x offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, y) == 4, "Detection2D.y offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, width) == 8, "Detection2D.width offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, height) == 12, "Detection2D.height offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, score) == 16, "Detection2D.score offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, class_id) == 20, "Detection2D.class_id offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2D, track_id) == 24, "Detection2D.track_id offset");

TALOS_STATIC_ASSERT(sizeof(TalosDetection2DArray) == 7296, "Detection2DArray size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosDetection2DArray) == 64, "Detection2DArray alignment");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2DArray, header) == 0, "Detection2DArray.header offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2DArray, count) == 64, "Detection2DArray.count offset");
TALOS_STATIC_ASSERT(offsetof(TalosDetection2DArray, detections) == 72, "Detection2DArray.detections offset");

TALOS_STATIC_ASSERT(sizeof(TalosImage) == 64, "Image metadata size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosImage) == 64, "Image metadata alignment");
TALOS_STATIC_ASSERT(offsetof(TalosImage, width) == 0, "Image.width offset");
TALOS_STATIC_ASSERT(offsetof(TalosImage, height) == 4, "Image.height offset");
TALOS_STATIC_ASSERT(offsetof(TalosImage, stride) == 8, "Image.stride offset");
TALOS_STATIC_ASSERT(offsetof(TalosImage, pixel_format) == 12, "Image.pixel_format offset");
TALOS_STATIC_ASSERT(offsetof(TalosImage, frame_id_hash) == 16, "Image.frame_id_hash offset");
TALOS_STATIC_ASSERT(offsetof(TalosImage, hw_desc) == 24, "Image.hw_desc offset");

TALOS_STATIC_ASSERT(sizeof(TalosPointCloud) == 64, "PointCloud metadata size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosPointCloud) == 64, "PointCloud metadata alignment");
TALOS_STATIC_ASSERT(offsetof(TalosPointCloud, point_count) == 0, "PointCloud.point_count offset");
TALOS_STATIC_ASSERT(offsetof(TalosPointCloud, point_stride) == 4, "PointCloud.point_stride offset");
TALOS_STATIC_ASSERT(offsetof(TalosPointCloud, point_format) == 8, "PointCloud.point_format offset");
TALOS_STATIC_ASSERT(offsetof(TalosPointCloud, frame_id_hash) == 16, "PointCloud.frame_id_hash offset");
TALOS_STATIC_ASSERT(offsetof(TalosPointCloud, hw_desc) == 24, "PointCloud.hw_desc offset");

TALOS_STATIC_ASSERT(sizeof(TalosTensor) == 64, "Tensor metadata size");
TALOS_STATIC_ASSERT(TALOS_ALIGNOF(TalosTensor) == 64, "Tensor metadata alignment");
TALOS_STATIC_ASSERT(offsetof(TalosTensor, dims) == 0, "Tensor.dims offset");
TALOS_STATIC_ASSERT(offsetof(TalosTensor, element_type) == 16, "Tensor.element_type offset");
TALOS_STATIC_ASSERT(offsetof(TalosTensor, frame_id_hash) == 24, "Tensor.frame_id_hash offset");
TALOS_STATIC_ASSERT(offsetof(TalosTensor, hw_desc) == 32, "Tensor.hw_desc offset");

int main(void) {
    return 0;
}
