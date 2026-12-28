//! Loading vendor libraries at runtime: the groundwork for backends that call a
//! vendor's C library.
//!
//! Nothing is linked. [`vendor_library!`](crate::vendor_library) declares the
//! functions a backend needs, and the library is loaded when the first bus opens. A
//! missing library is an [`ErrorKind::Unavailable`](crate::ErrorKind::Unavailable)
//! error of that one backend, which lists every place that was tried.
//!
//! [`EventWaiter`] waits for the receive events those libraries offer.
//!
//! # Trust
//!
//! Loading a library runs its code, so the `library` option and the environment
//! variable have to come from somewhere as trusted as the program itself.
#![allow(unsafe_code)]

mod event;
mod library;
pub(crate) mod pe;

pub use event::EventWaiter;
pub use library::{Cache, Library, LibrarySpec};

/// Declares a vendor's C library: a struct of its functions, and `load` to get it.
///
/// ```no_run
/// use std::ffi::c_char;
///
/// canbus::vendor_library! {
///     /// The calls the backend needs.
///     pub struct Acme("ACME CAN") {
///         env: "RUST_CAN_ACME_LIBRARY",
///         names: ["acmecan64.dll", "libacmecan.so.2", "libacmecan.dylib"],
///         locations: [r"C:\Program Files\ACME\bin", "/opt/acme/lib"],
///         abi: "system",
///         required {
///             fn acme_open(name: *const c_char, bitrate: u32) -> i32;
///             fn acme_close(handle: i32);
///         }
///         optional {
///             fn acme_open_fd(name: *const c_char, bitrate: u32, data: u32) -> i32;
///         }
///     }
/// }
///
/// # fn main() -> canbus::Result<()> {
/// let acme = Acme::load(None)?;
/// let supports_fd = acme.acme_open_fd.is_some();
/// // SAFETY: the name is a C string, and the signature is the documented one.
/// let handle = unsafe { (acme.acme_open)(c"0".as_ptr(), 500_000) };
/// # Ok(())
/// # }
/// ```
///
/// - `load` takes the path from the `library` option, if there is one. That path, or
///   else the one in the `env` variable, is used alone: falling back to another copy
///   would hide a mistake. Without either, the `names` are looked for in `locations`,
///   and then wherever the system looks.
/// - Only names for the current system (`.dll`, `.dylib`, or `.so`) are tried.
/// - A library is loaded once per process and never unloaded, since many drivers
///   don't survive that. Failures are not remembered, so installing the driver and
///   trying again works.
/// - A missing `optional` function is `None`; a missing `required` one is an error.
/// - `abi` is `"system"` for libraries that use `stdcall` on 32-bit Windows, as most
///   do, and `"C"` for the others. It makes no difference elsewhere.
///
/// Write the declarations by hand from the vendor's documentation, and only those the
/// backend calls. Calling one is `unsafe`: nothing checks the signature.
#[macro_export]
macro_rules! vendor_library {
    (
        $(#[$meta:meta])*
        $vis:vis struct $name:ident($title:literal) {
            env: $env:literal,
            names: [$($file:literal),* $(,)?],
            locations: [$($location:literal),* $(,)?],
            abi: $abi:literal,
            required {
                $($(#[$rmeta:meta])* fn $rfn:ident($($rarg:ident: $rty:ty),* $(,)?) $(-> $rret:ty)?;)*
            }
            $(optional {
                $($(#[$ometa:meta])* fn $ofn:ident($($oarg:ident: $oty:ty),* $(,)?) $(-> $oret:ty)?;)*
            })?
        }
    ) => {
        $(#[$meta])*
        #[allow(non_snake_case, missing_docs, clippy::struct_field_names)]
        #[derive(Debug)]
        $vis struct $name {
            $($(#[$rmeta])* pub $rfn: unsafe extern $abi fn($($rarg: $rty),*) $(-> $rret)?,)*
            $($($(#[$ometa])* pub $ofn:
                ::core::option::Option<unsafe extern $abi fn($($oarg: $oty),*) $(-> $oret)?>,)*)?
            /// The library the functions are in.
            #[allow(dead_code)]
            pub library: $crate::ffi::Library,
        }

        // Functions may have a `cfg`, which their values need too, or a comment, which those
        // have no use for.
        #[allow(unsafe_code, unused_doc_comments)]
        impl $name {
            /// The library, loaded now if it wasn't yet.
            ///
            /// # Errors
            ///
            /// `ErrorKind::Unavailable` if it can't be found or used.
            $vis fn load(
                path: ::core::option::Option<&::std::path::Path>,
            ) -> $crate::Result<&'static Self> {
                static CACHE: $crate::ffi::Cache<$name> = $crate::ffi::Cache::new();
                const SPEC: $crate::ffi::LibrarySpec = $crate::ffi::LibrarySpec {
                    title: $title,
                    env: $env,
                    names: &[$($file),*],
                    locations: &[$($location),*],
                };
                CACHE.get_or_load(&SPEC, path, |library| {
                    ::core::result::Result::Ok(Self {
                        // SAFETY: the field's type is the declared signature. That it
                        // is the right one is for the `unsafe` calls to vouch for.
                        $($(#[$rmeta])* $rfn: unsafe { library.required(::core::stringify!($rfn)) }?,)*
                        // SAFETY: as above.
                        $($($(#[$ometa])* $ofn: unsafe { library.optional(::core::stringify!($ofn)) },)*)?
                        library,
                    })
                })
            }
        }
    };
}
