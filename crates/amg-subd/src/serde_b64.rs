//! serde helper: a cage as the standard base64 of its `AMGS` bytes (S09 FRM-16; used by
//! `form.create` in `design.json`).
//!
//! `#[serde(with = "amg_subd::serde_b64")]` on an `Arc<SubdCage>` field. The string is the
//! padded standard alphabet (RFC 4648 §4) of [`SubdCage::write_binary`]'s output, so the
//! round trip is bit-exact and reading validates the cage like [`SubdCage::read_binary`].

use std::sync::Arc;

use base64::Engine as _;
use base64::engine::general_purpose::STANDARD;
use serde::{Deserialize, Deserializer, Serializer};

use crate::SubdCage;

/// The base64 text of `cage`'s `AMGS` encoding.
pub fn encode(cage: &SubdCage) -> String {
    STANDARD.encode(crate::encode::encode(cage))
}

/// The cage of base64 `AMGS` text.
///
/// # Errors
/// [`SubdError::Encoding`](crate::SubdError::Encoding) for bad base64 or damaged bytes; the
/// validation error for a well-formed but invalid cage.
pub fn decode(text: &str) -> crate::SubdResult<SubdCage> {
    let bytes = STANDARD
        .decode(text.as_bytes())
        .map_err(|e| crate::SubdError::Encoding(format!("base64: {e}")))?;
    crate::encode::decode(&bytes)
}

/// Serializes the cage as base64 `AMGS` text.
///
/// # Errors
/// Only the serializer's own errors.
pub fn serialize<S: Serializer>(cage: &Arc<SubdCage>, s: S) -> Result<S::Ok, S::Error> {
    s.serialize_str(&encode(cage))
}

/// Deserializes base64 `AMGS` text into a validated cage.
///
/// # Errors
/// A custom serde error carrying the [`decode`] error.
pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<Arc<SubdCage>, D::Error> {
    let text = <std::borrow::Cow<'de, str>>::deserialize(d)?;
    decode(&text)
        .map(Arc::new)
        .map_err(serde::de::Error::custom)
}
