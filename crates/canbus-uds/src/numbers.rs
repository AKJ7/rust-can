//! [`numbers!`], for the services and codes of each protocol.

/// Defines a number with names for some of its values. All others are allowed too.
macro_rules! numbers {
    ($(#[$meta:meta])* $name:ident, $unknown:literal, {
        $($(#[$doc:meta])* $value:literal $constant:ident $text:literal,)*
    }) => {
        $(#[$meta])*
        #[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        pub struct $name(pub u8);

        impl $name {
            $(
                #[doc = concat!("`", stringify!($value), "`: ", $text, ".")]
                $(#[$doc])*
                pub const $constant: Self = Self($value);
            )*

            /// What it is called, if this crate knows it.
            pub const fn name(self) -> Option<&'static str> {
                match self.0 {
                    $($value => Some($text),)*
                    _ => None,
                }
            }
        }

        impl ::core::fmt::Display for $name {
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                match self.name() {
                    Some(name) => f.write_str(name),
                    None => write!(f, concat!($unknown, " {:#04X}"), self.0),
                }
            }
        }

        impl ::core::fmt::Debug for $name {
            fn fmt(&self, f: &mut ::core::fmt::Formatter<'_>) -> ::core::fmt::Result {
                write!(f, concat!(stringify!($name), "({:#04X}"), self.0)?;
                if let Some(name) = self.name() {
                    write!(f, ", {name}")?;
                }
                f.write_str(")")
            }
        }

        impl From<u8> for $name {
            fn from(value: u8) -> Self {
                Self(value)
            }
        }
    };
}

pub(crate) use numbers;
