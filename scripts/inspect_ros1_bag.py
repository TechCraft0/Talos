#!/usr/bin/env python3
"""Lightweight ROS1 .bag inspector (no ROS installation required).

Usage:
    ./scripts/inspect_ros1_bag.py data/extracted/livox_ros1/*.bag

It walks every chunk, reads connection records and message headers, and reports
per-topic counts/durations plus sensor-specific facts: image dimensions and
encoding, PointCloud2 field layout / maximum point count, and CameraInfo size.
Compressed chunks (bz2) and CompressedImage payloads are supported; lz4 chunks
are reported as unsupported (the provided bags are uncompressed).
"""

import bz2
import io
import struct
import sys
from collections import defaultdict
from datetime import datetime, timezone

try:
    from PIL import Image
except ImportError:  # pragma: no cover - only needed for CompressedImage
    Image = None

MAGIC = b"#ROSBAG V2.0\n"
DATATYPES = {
    1: "int8", 2: "uint8", 3: "int16", 4: "uint16",
    5: "int32", 6: "uint32", 7: "float32", 8: "float64",
}


def u8(buf, off):
    return buf[off], off + 1


def u32(buf, off):
    return struct.unpack_from("<I", buf, off)[0], off + 4


def f64(buf, off):
    return struct.unpack_from("<d", buf, off)[0], off + 8


def rstr(buf, off):
    size, off = u32(buf, off)
    return buf[off:off + size].decode("utf-8", "replace"), off + size


def parse_header(buf):
    fields = {}
    off = 0
    while off < len(buf):
        size, off = u32(buf, off)
        field = buf[off:off + size]
        off += size
        key, _, value = field.partition(b"=")
        fields[key.decode("ascii", "replace")] = value
    return fields


def parse_time(raw):
    sec, nsec = struct.unpack("<II", raw[:8])
    return sec * 1_000_000_000 + nsec


def records(stream):
    while True:
        raw = stream.read(4)
        if not raw:
            return
        if len(raw) != 4:
            raise EOFError("truncated record length")
        header_len = struct.unpack("<I", raw)[0]
        header = parse_header(stream.read(header_len))
        data_len = struct.unpack("<I", stream.read(4))[0]
        data = stream.read(data_len)
        if len(data) != data_len:
            raise EOFError("truncated record data")
        yield header, data


def connection(data):
    # This ROS1 writer stores connection metadata as length-prefixed
    # "key=value" strings, e.g. b"topic=/image", b"type=sensor_msgs/Image".
    fields = {}
    off = 0
    while off < len(data):
        value, off = rstr(data, off)
        key, _, content = value.partition("=")
        fields[key] = content
    return (
        fields.get("topic", "?"),
        fields.get("type", "?"),
        fields.get("md5sum", ""),
        fields.get("latching", "0") == "1",
    )


class Reader:
    def __init__(self, data):
        self.data = data
        self.off = 0

    def u8(self):
        value = self.data[self.off]
        self.off += 1
        return value

    def u32(self):
        value = struct.unpack_from("<I", self.data, self.off)[0]
        self.off += 4
        return value

    def i32(self):
        value = struct.unpack_from("<i", self.data, self.off)[0]
        self.off += 4
        return value

    def string(self):
        size = self.u32()
        value = self.data[self.off:self.off + size].decode("utf-8", "replace")
        self.off += size
        return value

    def skip(self, count):
        self.off += count

    def header(self):
        seq = self.u32()
        sec = self.u32()
        nsec = self.u32()
        frame_id = self.string()
        return {"seq": seq, "stamp_ns": sec * 1_000_000_000 + nsec, "frame_id": frame_id}


def parse_image(data):
    reader = Reader(data)
    header = reader.header()
    height = reader.u32()
    width = reader.u32()
    encoding = reader.string()
    is_bigendian = reader.u8()
    step = reader.u32()
    data_len = reader.u32()
    return {
        "header": header,
        "width": width,
        "height": height,
        "encoding": encoding,
        "is_bigendian": is_bigendian,
        "step": step,
        "data_len": data_len,
    }


def parse_compressed_image(data):
    reader = Reader(data)
    header = reader.header()
    fmt = reader.string()
    payload_len = reader.u32()
    payload = data[reader.off:reader.off + payload_len]
    width = height = 0
    mode = "?"
    if Image is not None:
        try:
            with Image.open(io.BytesIO(payload)) as image:
                width, height = image.size
                mode = image.mode
        except Exception as exc:  # keep scanning even if one image is broken
            mode = f"decode-error:{type(exc).__name__}"
    return {
        "header": header,
        "format": fmt,
        "width": width,
        "height": height,
        "mode": mode,
        "data_len": payload_len,
    }


def parse_pointcloud2(data):
    reader = Reader(data)
    header = reader.header()
    height = reader.u32()
    width = reader.u32()
    field_count = reader.u32()
    fields = []
    for _ in range(field_count):
        name = reader.string()
        offset = reader.u32()
        datatype = reader.u8()
        count = reader.u32()
        fields.append((name, offset, DATATYPES.get(datatype, str(datatype)), count))
    is_bigendian = reader.u8()
    point_step = reader.u32()
    row_step = reader.u32()
    data_len = reader.u32()
    reader.skip(data_len)
    is_dense = reader.u8()
    return {
        "header": header,
        "width": width,
        "height": height,
        "point_count": width * height,
        "fields": fields,
        "point_step": point_step,
        "row_step": row_step,
        "data_len": data_len,
        "is_bigendian": is_bigendian,
        "is_dense": is_dense,
    }


def parse_camera_info(data):
    reader = Reader(data)
    header = reader.header()
    height = reader.u32()
    width = reader.u32()
    distortion = reader.string()
    d_len = reader.u32()
    reader.skip(d_len * 8 + 9 * 8 + 9 * 8 + 12 * 8 + 8)
    return {
        "header": header,
        "width": width,
        "height": height,
        "distortion": distortion,
    }


def describe_topic(entry):
    if entry["type"] == "sensor_msgs/Image":
        shapes = ", ".join(
            f"{w}x{h} {enc} step={step} bytes={size}"
            for (w, h, enc, step, size) in sorted(entry["images"])
        )
        return shapes or "-"
    if entry["type"] == "sensor_msgs/CompressedImage":
        shapes = ", ".join(
            f"{w}x{h} {fmt}/{mode}" for (w, h, fmt, mode) in sorted(entry["compressed"])
        )
        return shapes or "-"
    if entry["type"] == "sensor_msgs/PointCloud2":
        fields = ", ".join(f"{name}:{dtype}" for name, _, dtype, _ in entry["fields"])
        return (
            f"max_points={entry['max_points']} point_step={entry['point_step']} "
            f"data_len={entry['data_len']} is_dense={entry['is_dense']} fields=[{fields}]"
        )
    if entry["type"] == "sensor_msgs/CameraInfo":
        shapes = ", ".join(f"{w}x{h}" for (w, h) in sorted(entry["camera_info"]))
        return shapes or "-"
    return "-"


def scan(path):
    connections = {}
    topics = defaultdict(
        lambda: {
            "type": "?",
            "count": 0,
            "first_ns": None,
            "last_ns": None,
            "images": set(),
            "compressed": set(),
            "camera_info": set(),
            "max_points": 0,
            "point_step": 0,
            "fields": [],
            "data_len": 0,
            "is_dense": 0,
        }
    )
    bag_first = None
    bag_last = None
    chunks = 0
    skipped_lz4 = 0

    with open(path, "rb") as stream:
        if stream.read(len(MAGIC)) != MAGIC:
            raise ValueError(f"{path}: not a ROS1 bag (bad magic)")

        for header, data in records(stream):
            op = header.get("op", b"\xff")[0]

            if op == 0x05:  # chunk
                chunks += 1
                compression = header.get("compression", b"none")
                if compression == b"none":
                    payload = data
                elif compression == b"bz2":
                    payload = bz2.decompress(data)
                else:
                    skipped_lz4 += 1
                    continue
                for inner_header, inner_data in records(io.BytesIO(payload)):
                    inner_op = inner_header.get("op", b"\xff")[0]
                    if inner_op == 0x07:
                        conn_id = struct.unpack("<I", inner_header["conn"])[0]
                        connections[conn_id] = connection(inner_data)
                    elif inner_op == 0x02:
                        conn_id = struct.unpack("<I", inner_header["conn"])[0]
                        info = connections.get(conn_id)
                        if info is None:
                            continue
                        topic, msg_type, _, _ = info
                        stamp_ns = parse_time(inner_header["time"])
                        entry = topics[topic]
                        entry["type"] = msg_type
                        entry["count"] += 1
                        entry["first_ns"] = (
                            stamp_ns if entry["first_ns"] is None else min(entry["first_ns"], stamp_ns)
                        )
                        entry["last_ns"] = (
                            stamp_ns if entry["last_ns"] is None else max(entry["last_ns"], stamp_ns)
                        )
                        bag_first = stamp_ns if bag_first is None else min(bag_first, stamp_ns)
                        bag_last = stamp_ns if bag_last is None else max(bag_last, stamp_ns)

                        try:
                            if msg_type == "sensor_msgs/Image":
                                image = parse_image(inner_data)
                                entry["images"].add(
                                    (
                                        image["width"],
                                        image["height"],
                                        image["encoding"],
                                        image["step"],
                                        image["data_len"],
                                    )
                                )
                            elif msg_type == "sensor_msgs/CompressedImage":
                                if len(entry["compressed"]) < 8:
                                    image = parse_compressed_image(inner_data)
                                    entry["compressed"].add(
                                        (image["width"], image["height"], image["format"], image["mode"])
                                    )
                            elif msg_type == "sensor_msgs/PointCloud2":
                                cloud = parse_pointcloud2(inner_data)
                                entry["max_points"] = max(entry["max_points"], cloud["point_count"])
                                entry["point_step"] = cloud["point_step"]
                                entry["fields"] = cloud["fields"]
                                entry["data_len"] = cloud["data_len"]
                                entry["is_dense"] = int(cloud["is_dense"])
                            elif msg_type == "sensor_msgs/CameraInfo":
                                info = parse_camera_info(inner_data)
                                entry["camera_info"].add((info["width"], info["height"]))
                        except (struct.error, IndexError, UnicodeDecodeError):
                            # One malformed message must not abort the whole scan.
                            pass

            elif op == 0x07:  # top-level connection record
                conn_id = struct.unpack("<I", header["conn"])[0]
                connections[conn_id] = connection(data)

    return {
        "path": path,
        "chunks": chunks,
        "skipped_lz4": skipped_lz4,
        "bag_first": bag_first,
        "bag_last": bag_last,
        "topics": topics,
    }


def fmt_duration(first, last):
    if first is None or last is None:
        return "0.000 s"
    return f"{(last - first) / 1e9:.3f} s"


def fmt_time(ns):
    if ns is None:
        return "?"
    sec = ns // 1_000_000_000
    return datetime.fromtimestamp(sec, tz=timezone.utc).astimezone().strftime("%Y-%m-%d %H:%M:%S")


def main(paths):
    for path in paths:
        result = scan(path)
        print()
        print(f"### {path}")
        print(f"chunks: {result['chunks']}", end="")
        if result["skipped_lz4"]:
            print(f", skipped lz4 chunks: {result['skipped_lz4']}", end="")
        print()
        print(
            f"bag time: {fmt_time(result['bag_first'])} .. {fmt_time(result['bag_last'])}"
            f"  duration: {fmt_duration(result['bag_first'], result['bag_last'])}"
        )
        print()
        print(f"{'topic':<28} {'type':<32} {'frames':>7} {'duration':>10}  details")
        print("-" * 120)
        for topic in sorted(result["topics"]):
            entry = result["topics"][topic]
            print(
                f"{topic:<28} {entry['type']:<32} {entry['count']:>7}"
                f" {fmt_duration(entry['first_ns'], entry['last_ns']):>10}  {describe_topic(entry)}"
            )
        print()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print(__doc__)
        raise SystemExit(2)
    main(sys.argv[1:])
