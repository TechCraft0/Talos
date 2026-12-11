"""Zero-copy Python binding for the Talos C99 ABI (ctypes + memoryview).

Payload and metadata are exposed as ``memoryview`` objects over iceoryx2 shared memory;
no bytes are copied when borrowing a loan or a received sample.
"""

import ctypes
import os

(OK, INVALID_ARGUMENT, NOT_FOUND, NO_MEMORY, TIMEOUT, UNSUPPORTED, BUSY, INTERNAL) = range(8)

# Quality-of-service presets (mirrors `TalosQos`).
QOS_SENSOR = 0
QOS_STATE = 1
QOS_COMMAND = 2
WAIT_FOREVER = 0xFFFFFFFFFFFFFFFF

_lib = ctypes.CDLL(os.environ.get("TALOS_FFI_LIB", "libtalos_ffi.so"))

_void_p = ctypes.c_void_p
_u32 = ctypes.c_uint32
_u64 = ctypes.c_uint64
_i64 = ctypes.c_int64
_f64 = ctypes.c_double

_lib.talos_node_create.restype = _void_p
_lib.talos_node_create.argtypes = [ctypes.c_char_p]
_lib.talos_node_destroy.argtypes = [_void_p]
_lib.talos_node_state.restype = ctypes.c_int32
_lib.talos_node_state.argtypes = [_void_p]
_lib.talos_node_resolve_topic.restype = ctypes.c_int32
_lib.talos_node_resolve_topic.argtypes = [_void_p, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_size_t]
_lib.talos_node_set_param_i64.argtypes = [_void_p, ctypes.c_char_p, _i64]
_lib.talos_node_set_param_f64.argtypes = [_void_p, ctypes.c_char_p, _f64]
_lib.talos_node_get_param_i64.argtypes = [_void_p, ctypes.c_char_p, ctypes.POINTER(_i64)]
_lib.talos_node_get_param_f64.argtypes = [_void_p, ctypes.c_char_p, ctypes.POINTER(_f64)]
_lib.talos_pub_create.restype = _void_p
_lib.talos_pub_create.argtypes = [_void_p, ctypes.c_char_p, ctypes.c_char_p, _u64, ctypes.c_int32]
_lib.talos_pub_destroy.argtypes = [_void_p]
_lib.talos_pub_loan_bytes.restype = ctypes.c_int32
_lib.talos_pub_loan_bytes.argtypes = [_void_p, _u32, ctypes.POINTER(_void_p), ctypes.POINTER(_void_p)]
_lib.talos_pub_commit.restype = ctypes.c_int32
_lib.talos_pub_commit.argtypes = [_void_p, _void_p]
_lib.talos_sample_meta.restype = _void_p
_lib.talos_sample_meta.argtypes = [_void_p]
_lib.talos_sample_header.restype = _void_p
_lib.talos_sample_header.argtypes = [_void_p]
_lib.talos_sample_payload.restype = _void_p
_lib.talos_sample_payload.argtypes = [_void_p]
_lib.talos_sample_payload_len.restype = _u32
_lib.talos_sample_payload_len.argtypes = [_void_p]
_lib.talos_sample_release.restype = ctypes.c_int32
_lib.talos_sample_release.argtypes = [_void_p]
_lib.talos_sub_create.restype = _void_p
_lib.talos_sub_create.argtypes = [_void_p, ctypes.c_char_p, ctypes.c_int32]
_lib.talos_sub_destroy.argtypes = [_void_p]
_lib.talos_sub_take.restype = ctypes.c_int32
_lib.talos_sub_take.argtypes = [
    _void_p,
    _u32,
    ctypes.POINTER(_void_p),
    ctypes.POINTER(_void_p),
    ctypes.POINTER(_void_p),
    ctypes.POINTER(_u32),
]
_lib.talos_sub_take_timeout.restype = ctypes.c_int32
_lib.talos_sub_take_timeout.argtypes = [_void_p, _u64, ctypes.POINTER(_void_p)]
_lib.talos_last_error.restype = ctypes.c_char_p
_lib.talos_fnv1a64.restype = _u64
_lib.talos_fnv1a64.argtypes = [ctypes.c_char_p]
_lib.talos_strerror.restype = ctypes.c_char_p
_lib.talos_strerror.argtypes = [ctypes.c_int32]


def _check(code):
    if code != OK:
        message = _lib.talos_strerror(code).decode()
        detail = _lib.talos_last_error().decode()
        if detail:
            message += ": " + detail
        raise RuntimeError(message)


def _view(address, size):
    array = (ctypes.c_uint8 * size).from_address(address)
    return array, memoryview(array).cast("B")


def fnv1a(text):
    value = 0xCBF29CE484222325
    for byte in text.encode():
        value = ((value ^ byte) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return value


class MsgHeader(ctypes.Structure):
    _fields_ = [
        ("magic", ctypes.c_uint32),
        ("version", ctypes.c_uint16),
        ("header_len", ctypes.c_uint16),
        ("type_hash", _u64),
        ("seq", _u64),
        ("timestamp_ns", _u64),
        ("payload_len", _u32),
        ("pub_node_id", _u32),
        ("reserved", ctypes.c_uint8 * 24),
    ]


class Sample:
    def __init__(self, handle, payload_ptr, payload_len):
        self._handle = handle
        self._payload_array, self.payload = _view(payload_ptr, payload_len)
        meta = _lib.talos_sample_meta(handle)
        self._meta_array = (ctypes.c_uint8 * 64).from_address(meta) if meta else None
        self.meta = memoryview(self._meta_array) if meta else None
        self._header_ptr = _lib.talos_sample_header(handle)

    @property
    def header(self):
        return MsgHeader.from_address(self._header_ptr)

    def close(self):
        if self._handle:
            _lib.talos_sample_release(self._handle)
            self._handle = None


class Node:
    def __init__(self, name):
        self._handle = _lib.talos_node_create(name.encode())
        if not self._handle:
            raise RuntimeError("talos_node_create failed")
    def __enter__(self):
        return self
    def __exit__(self, *_):
        self.close()
    def close(self):
        if self._handle:
            _lib.talos_node_destroy(self._handle)
            self._handle = None
    def state(self):
        return _lib.talos_node_state(self._handle)
    def resolve(self, logical):
        buffer = ctypes.create_string_buffer(512)
        _check(_lib.talos_node_resolve_topic(self._handle, logical.encode(), buffer, 512))
        return buffer.value.decode()
    def set_param_f64(self, key, value):
        _check(_lib.talos_node_set_param_f64(self._handle, key.encode(), value))
    def set_param_i64(self, key, value):
        _check(_lib.talos_node_set_param_i64(self._handle, key.encode(), value))
    def get_param_f64(self, key):
        out = _f64()
        _check(_lib.talos_node_get_param_f64(self._handle, key.encode(), ctypes.byref(out)))
        return out.value
    def get_param_i64(self, key):
        out = _i64()
        _check(_lib.talos_node_get_param_i64(self._handle, key.encode(), ctypes.byref(out)))
        return out.value


class Publisher:
    def __init__(self, node, topic, type_name, type_hash, qos=QOS_SENSOR):
        self._handle = _lib.talos_pub_create(
            node._handle, topic.encode(), type_name.encode(), type_hash, qos
        )
        if not self._handle:
            raise RuntimeError("talos_pub_create failed: " + topic)
    def __enter__(self):
        return self
    def __exit__(self, *_):
        self.close()
    def close(self):
        if self._handle:
            _lib.talos_pub_destroy(self._handle)
            self._handle = None
    def loan(self, payload_len):
        sample = _void_p()
        pointer = _void_p()
        _check(_lib.talos_pub_loan_bytes(self._handle, payload_len, ctypes.byref(sample), ctypes.byref(pointer)))
        return Sample(sample.value, pointer.value, payload_len)
    def commit(self, sample):
        _check(_lib.talos_pub_commit(self._handle, sample._handle))
        sample._handle = None


class Subscriber:
    def __init__(self, node, topic, retries=250, qos=QOS_SENSOR):
        import time
        self._handle = None
        for _ in range(retries):
            self._handle = _lib.talos_sub_create(node._handle, topic.encode(), qos)
            if self._handle:
                return
            time.sleep(0.02)
        raise RuntimeError("talos_sub_create failed: " + topic)
    def __enter__(self):
        return self
    def __exit__(self, *_):
        self.close()
    def close(self):
        if self._handle:
            _lib.talos_sub_destroy(self._handle)
            self._handle = None
    def take_timeout(self, timeout_ms=WAIT_FOREVER):
        sample = _void_p()
        code = _lib.talos_sub_take_timeout(self._handle, timeout_ms, ctypes.byref(sample))
        if code == TIMEOUT:
            return None
        _check(code)
        payload = _lib.talos_sample_payload(sample)
        length = _lib.talos_sample_payload_len(sample)
        return Sample(sample.value, payload, length)
    def take(self, timeout_ms=1000):
        return self.take_timeout(timeout_ms)
