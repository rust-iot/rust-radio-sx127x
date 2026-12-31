//! Logging shim, selects the logging backend by feature
//!
//! - `tracing` logs via `tracing`
//! - `defmt` logs via `defmt`
//! - with neither enabled logging is compiled out
//!
//! Enabling both is a compile error.

#![allow(unused_imports, unused_macros)]

#[cfg(all(feature = "tracing", feature = "defmt"))]
compile_error!("the `tracing` and `defmt` features are mutually exclusive, enable only one");

#[cfg(feature = "defmt")]
pub(crate) use defmt::{debug, error, info, trace, warn};

#[cfg(all(feature = "tracing", not(feature = "defmt")))]
pub(crate) use tracing::{debug, error, info, trace, warn};

#[cfg(not(any(feature = "defmt", feature = "tracing")))]
mod disabled {
    /// Type-check the format arguments, then discard them
    macro_rules! disabled {
        ($($arg:tt)*) => {{
            let _ = ::core::format_args!($($arg)*);
        }};
    }

    pub(crate) use disabled as debug;
    pub(crate) use disabled as error;
    pub(crate) use disabled as info;
    pub(crate) use disabled as trace;
    pub(crate) use disabled as warn;
}

#[cfg(not(any(feature = "defmt", feature = "tracing")))]
pub(crate) use disabled::{debug, error, info, trace, warn};

/// Wrapper to log byte slices as hex with either logging backend
#[allow(dead_code)]
pub(crate) struct Hex<'a>(pub &'a [u8]);

impl core::fmt::Debug for Hex<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x?}", self.0)
    }
}

#[cfg(feature = "defmt")]
impl defmt::Format for Hex<'_> {
    fn format(&self, f: defmt::Formatter) {
        defmt::write!(f, "{=[u8]:02x}", self.0)
    }
}
