//! Foxglove WebSocket v1 JSON payloads and binary framing.
//!
//! Text frames carry `serverInfo`, `advertise`, `subscribe`, and `unsubscribe`; data frames
//! use the standard Foxglove WebSocket v1 binary framing:
//! `[0x01][u32 subscription_id LE][u64 timestamp_ns LE][JSON payload]`.

use base64::engine::general_purpose::STANDARD;
use base64::Engine as _;
use serde_json::{json, Value};
use talos_abi::MsgHeader;

/// WebSocket subprotocol name defined by the Foxglove WebSocket v1 specification.
pub const SUBPROTOCOL: &str = "foxglove.websocket.v1";

/// Binary opcode for a message data frame.
pub const OP_MESSAGE_DATA: u8 = 0x01;

/// Foxglove `time` object from a nanosecond timestamp.
pub fn timestamp(timestamp_ns: u64) -> Value {
    json!({
        "sec": timestamp_ns / 1_000_000_000,
        "nsec": timestamp_ns % 1_000_000_000,
    })
}

/// `foxglove.CompressedImage` JSON for a JPEG frame.
pub fn compressed_image(header: &MsgHeader, jpeg: &[u8]) -> Value {
    json!({
        "timestamp": timestamp(header.timestamp_ns),
        "frame_id": "talos",
        "data": STANDARD.encode(jpeg),
        "format": "jpeg",
    })
}

/// `foxglove.CompressedImage` JSON for an already-compressed payload.
pub fn compressed_image_raw(header: &MsgHeader, payload: &[u8], format: &str) -> Value {
    json!({
        "timestamp": timestamp(header.timestamp_ns),
        "frame_id": "talos",
        "data": STANDARD.encode(payload),
        "format": format,
    })
}

/// `foxglove.PointCloud` JSON for an `x/y/z[+intensity]` float cloud.
pub fn point_cloud(
    header: &MsgHeader,
    stride: u32,
    format: talos_msgs::PointFormat,
    payload: &[u8],
    points: u32,
) -> Option<Value> {
    let expected = stride as u64 * points as u64;
    if expected == 0 || (payload.len() as u64) < expected {
        return None;
    }
    let mut fields = vec![
        json!({"name": "x", "offset": 0, "type": "float32"}),
        json!({"name": "y", "offset": 4, "type": "float32"}),
        json!({"name": "z", "offset": 8, "type": "float32"}),
    ];
    match format {
        talos_msgs::PointFormat::XyzIntensityF32 => {
            fields.push(json!({"name": "intensity", "offset": 12, "type": "float32"}));
        }
        talos_msgs::PointFormat::XyzF32 | talos_msgs::PointFormat::XyzRgb => {}
        talos_msgs::PointFormat::Custom => return None,
    }
    Some(json!({
        "timestamp": timestamp(header.timestamp_ns),
        "frame_id": "talos",
        "pose": {
            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
        "point_stride": stride,
        "fields": fields,
        "data": STANDARD.encode(&payload[..expected as usize]),
    }))
}

/// `foxglove.PoseInFrame` JSON for odometry.
pub fn pose_in_frame(header: &MsgHeader, odometry: &talos_msgs::Odometry) -> Value {
    json!({
        "timestamp": timestamp(header.timestamp_ns),
        "frame_id": "talos",
        "pose": {
            "position": {
                "x": odometry.position[0],
                "y": odometry.position[1],
                "z": odometry.position[2],
            },
            "orientation": {
                "x": odometry.orientation[0],
                "y": odometry.orientation[1],
                "z": odometry.orientation[2],
                "w": odometry.orientation[3],
            },
        },
    })
}

/// `foxglove.ImageAnnotations` JSON for 2D detections.
pub fn image_annotations(header: &MsgHeader, detections: &[talos_msgs::Detection2D]) -> Value {
    let annotations: Vec<Value> = detections
        .iter()
        .map(|detection| {
            json!({
                "timestamp": timestamp(header.timestamp_ns),
                "position": {
                    "x": detection.x + detection.width * 0.5,
                    "y": detection.y + detection.height * 0.5,
                },
                "text": format!("{}:{:.2}", detection.class_id, detection.score),
            })
        })
        .collect();
    json!({
        "timestamp": timestamp(header.timestamp_ns),
        "annotations": annotations,
    })
}

/// Encodes one Foxglove WebSocket v1 message data frame:
/// `[0x01][u32 subscription_id LE][u64 timestamp_ns LE][payload]`.
pub fn message_frame(subscription_id: u32, timestamp_ns: u64, payload: &[u8]) -> Vec<u8> {
    let mut frame = Vec::with_capacity(13 + payload.len());
    frame.push(OP_MESSAGE_DATA);
    frame.extend_from_slice(&subscription_id.to_le_bytes());
    frame.extend_from_slice(&timestamp_ns.to_le_bytes());
    frame.extend_from_slice(payload);
    frame
}
