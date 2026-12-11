//! Startup wiring: logical-name remapping and the fixed-size parameter table.
//!
//! Both structures are fixed capacity and live in the node context. Environment variables
//! are read once during `Initializing`; the hot path only performs linear lookups.

use talos_abi::{ParamValue, PARAM_BYTES_MAX};

/// Maximum number of `TALOS_REMAP_<port>` entries.
pub const MAX_REMAPS: usize = 64;
/// Maximum number of `TALOS_PARAM_<key>` entries.
pub const MAX_PARAMS: usize = 64;
const REMAP_KEY_LEN: usize = 48;
const REMAP_VALUE_LEN: usize = 128;

#[derive(Clone, Copy)]
struct RemapEntry {
    key: [u8; REMAP_KEY_LEN],
    key_len: u8,
    value: [u8; REMAP_VALUE_LEN],
    value_len: u8,
}

impl Default for RemapEntry {
    fn default() -> Self {
        Self {
            key: [0; REMAP_KEY_LEN],
            key_len: 0,
            value: [0; REMAP_VALUE_LEN],
            value_len: 0,
        }
    }
}

/// Fixed-capacity logical-to-physical topic remapping table.
pub struct RemapTable {
    entries: [RemapEntry; MAX_REMAPS],
    len: usize,
}

impl Default for RemapTable {
    fn default() -> Self {
        Self {
            entries: [RemapEntry::default(); MAX_REMAPS],
            len: 0,
        }
    }
}

impl RemapTable {
    /// Reads every `TALOS_REMAP_<logical>=<physical>` variable from the process environment.
    pub fn from_env() -> Self {
        let mut table = Self::default();
        for (key, value) in std::env::vars() {
            if let Some(logical) = key.strip_prefix("TALOS_REMAP_") {
                table.insert(logical, &value);
            }
        }
        table
    }

    /// Inserts or replaces one remapping. Over-long keys/values are ignored.
    pub fn insert(&mut self, logical: &str, physical: &str) {
        if logical.len() > REMAP_KEY_LEN || physical.len() > REMAP_VALUE_LEN {
            return;
        }
        for entry in &mut self.entries[..self.len] {
            if &entry.key[..entry.key_len as usize] == logical.as_bytes() {
                entry.value[..physical.len()].copy_from_slice(physical.as_bytes());
                entry.value_len = physical.len() as u8;
                return;
            }
        }
        if self.len == MAX_REMAPS {
            return;
        }
        let entry = &mut self.entries[self.len];
        entry.key[..logical.len()].copy_from_slice(logical.as_bytes());
        entry.key_len = logical.len() as u8;
        entry.value[..physical.len()].copy_from_slice(physical.as_bytes());
        entry.value_len = physical.len() as u8;
        self.len += 1;
    }

    /// Resolves a logical port name, falling back to the logical name itself.
    ///
    /// Both the raw key (`TALOS_REMAP_/image`) and the shell-friendly normalized key
    /// (`TALOS_REMAP__image`, with `/`, `-` and `.` replaced by `_`) are accepted.
    pub fn resolve<'a>(&'a self, logical: &'a str) -> &'a str {
        for entry in &self.entries[..self.len] {
            if entry.key_len as usize == logical.len()
                && &entry.key[..logical.len()] == logical.as_bytes()
            {
                // SAFETY: entries are only inserted from valid UTF-8 `&str` values.
                return unsafe {
                    core::str::from_utf8_unchecked(&entry.value[..entry.value_len as usize])
                };
            }
        }
        if let Some(normalized) = NormalizedKey::new(logical) {
            let wanted = &normalized.bytes[..normalized.len];
            for entry in &self.entries[..self.len] {
                let stored = &entry.key[..entry.key_len as usize];
                if stored.len() == wanted.len()
                    && stored
                        .iter()
                        .zip(wanted.iter())
                        .all(|(stored, wanted)| normalize_byte(*stored) == *wanted)
                {
                    // SAFETY: entries are only inserted from valid UTF-8 `&str` values.
                    return unsafe {
                        core::str::from_utf8_unchecked(&entry.value[..entry.value_len as usize])
                    };
                }
            }
        }
        logical
    }

    /// Number of active remappings.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns true when no remapping is configured.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Shell-friendly form of one remap key (`/cam-front.img` -> `_cam_front_img`).
struct NormalizedKey {
    bytes: [u8; REMAP_KEY_LEN],
    len: usize,
}

impl NormalizedKey {
    fn new(text: &str) -> Option<Self> {
        let source = text.as_bytes();
        if source.len() > REMAP_KEY_LEN {
            return None;
        }
        let mut bytes = [0u8; REMAP_KEY_LEN];
        for (index, byte) in source.iter().enumerate() {
            bytes[index] = normalize_byte(*byte);
        }
        Some(Self {
            bytes,
            len: source.len(),
        })
    }
}

fn normalize_byte(byte: u8) -> u8 {
    match byte {
        b'/' | b'-' | b'.' => b'_',
        other => other,
    }
}

#[derive(Clone, Copy)]
struct ParamEntry {
    id: u32,
    value: ParamValue,
}

/// Fixed-capacity `#[repr(C)]` parameter table shared by the control plane and node code.
pub struct ParamTable {
    entries: [ParamEntry; MAX_PARAMS],
    len: usize,
}

impl Default for ParamTable {
    fn default() -> Self {
        Self {
            entries: [ParamEntry {
                id: 0,
                value: ParamValue::default(),
            }; MAX_PARAMS],
            len: 0,
        }
    }
}

impl ParamTable {
    /// Derives the numeric parameter id from its textual key.
    pub fn id(key: &str) -> u32 {
        let mut hash = 0x811c_9dc5u32;
        for byte in key.as_bytes() {
            hash ^= *byte as u32;
            hash = hash.wrapping_mul(0x0100_0193);
        }
        hash
    }

    /// Reads every `TALOS_PARAM_<key>=<value>` variable.
    pub fn from_env() -> Self {
        let mut table = Self::default();
        for (key, value) in std::env::vars() {
            if let Some(name) = key.strip_prefix("TALOS_PARAM_") {
                table.set(Self::id(name), parse_param(&value));
            }
        }
        table
    }

    /// Inserts or replaces a parameter and returns the previous value.
    pub fn set(&mut self, id: u32, value: ParamValue) -> Option<ParamValue> {
        for entry in &mut self.entries[..self.len] {
            if entry.id == id {
                return Some(core::mem::replace(&mut entry.value, value));
            }
        }
        if self.len == MAX_PARAMS {
            return None;
        }
        self.entries[self.len] = ParamEntry { id, value };
        self.len += 1;
        None
    }

    /// Looks up a parameter by id.
    pub fn get(&self, id: u32) -> Option<ParamValue> {
        self.entries[..self.len]
            .iter()
            .find(|entry| entry.id == id)
            .map(|entry| entry.value)
    }

    /// Number of parameters.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Returns true when no parameter is set.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

fn parse_param(value: &str) -> ParamValue {
    if value == "true" {
        return ParamValue::from_bool(true);
    }
    if value == "false" {
        return ParamValue::from_bool(false);
    }
    if let Ok(number) = value.parse::<i64>() {
        return ParamValue::from_i64(number);
    }
    if let Ok(number) = value.parse::<f64>() {
        return ParamValue::from_f64(number);
    }
    let mut bytes = [0u8; PARAM_BYTES_MAX];
    let len = value.len().min(PARAM_BYTES_MAX);
    bytes[..len].copy_from_slice(&value.as_bytes()[..len]);
    ParamValue::from_bytes(bytes)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn remap_resolves_and_falls_back() {
        let mut table = RemapTable::default();
        table.insert("image_in", "/cam_front/image");
        assert_eq!(table.resolve("image_in"), "/cam_front/image");
        assert_eq!(table.resolve("other"), "other");
        table.insert("image_in", "/cam_rear/image");
        assert_eq!(table.resolve("image_in"), "/cam_rear/image");
    }

    #[test]
    fn remap_resolves_normalized_shell_keys() {
        let mut table = RemapTable::default();
        table.insert("_image", "/cam_front/image");
        assert_eq!(table.resolve("/image"), "/cam_front/image");
        assert_eq!(table.resolve("-image"), "/cam_front/image");
        assert_eq!(table.resolve(".image"), "/cam_front/image");
        assert_eq!(table.resolve("/other"), "/other");
    }

    #[test]
    fn params_round_trip() {
        let mut table = ParamTable::default();
        let id = ParamTable::id("confidence");
        assert!(table.get(id).is_none());
        table.set(id, ParamValue::from_f64(0.5));
        assert_eq!(table.get(id).and_then(|v| v.as_f64()), Some(0.5));
        let old = table.set(id, ParamValue::from_i64(7));
        assert_eq!(old.and_then(|v| v.as_f64()), Some(0.5));
        assert_eq!(table.get(id).and_then(|v| v.as_i64()), Some(7));
    }
}
