"""Minimal Python node: 1080p Image zero-copy publish (`pub`) or verify (`sub`)."""
import struct
import sys
import time
import zlib

from talos import Node, Publisher, Subscriber, fnv1a

WIDTH, HEIGHT = 1920, 1080
BYTES = WIDTH * HEIGHT * 3
TOPIC = "/talos/test/image"
IMAGE_HASH = fnv1a("talos.msgs.Image")
BLOCK = bytes((i * 31) & 0xFF for i in range(256)) * ((BYTES + 255) // 256)
PAYLOAD = BLOCK[:BYTES]
EXPECTED_CRC = zlib.crc32(PAYLOAD)


def publish():
    with Node("py-image-pub") as node, Publisher(node, TOPIC, "talos.msgs.Image", IMAGE_HASH) as pub:
        for _ in range(60):
            sample = pub.loan(BYTES)
            struct.pack_into("<IIIHH", sample.meta, 0, WIDTH, HEIGHT, WIDTH * 3, 2, 0)
            sample.payload[:] = PAYLOAD
            pub.commit(sample)
            time.sleep(0.02)
        time.sleep(2)
    print("py-pub ok")
    return 0


def subscribe():
    with Node("py-image-sub") as node, Subscriber(node, TOPIC) as sub:
        deadline = time.time() + 8
        while time.time() < deadline:
            sample = sub.take(1000)
            if sample is None:
                continue
            header = sample.header
            seq, size = header.seq, len(sample.payload)
            ok = (header.magic == 0x54414C53 and header.type_hash == IMAGE_HASH
                  and size == BYTES and zlib.crc32(sample.payload) == EXPECTED_CRC)
            sample.close()
            if not ok:
                print("py-sub invalid payload", file=sys.stderr)
                return 1
            print(f"py-sub ok seq={seq} bytes={size}")
            return 0
    print("py-sub timeout", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(publish() if len(sys.argv) > 1 and sys.argv[1] == "pub" else subscribe())
