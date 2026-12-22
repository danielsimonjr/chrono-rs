//! Native WebRTC link (placeholder for the first build).
use std::sync::Arc;
use std::time::Instant;

pub fn probe() -> bool {
    let provider = Arc::new(str0m::crypto::from_feature_flags());
    let rtc = str0m::Rtc::builder()
        .set_crypto_provider(provider)
        .build(Instant::now());
    rtc.is_alive()
}
