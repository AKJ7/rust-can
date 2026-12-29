//! Receive filters.
//!
//! A [`Filter`] passes frames whose identifier matches `id` in the bits set in
//! `mask`, as python-can's `can_filters` do. Backends apply filters in hardware where
//! they can. When the hardware can't express them exactly, [`SoftwareFilters`]
//! (with the `std` feature) applies them to what the hardware lets through.

use crate::frame::Frame;
use crate::id::IdExt;

/// A receive filter: `(frame_id ^ id) & mask == 0`, optionally restricted to
/// standard or extended identifiers.
///
/// - **Error frames** are never filtered out by identifier. Whether they are
///   received at all is a setting of the bus.
/// - **CAN XL frames** are matched by their priority, as if it were a standard
///   identifier, which is how `SocketCAN` filters them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Filter {
    id: u32,
    mask: u32,
    extended: Option<bool>,
}

impl Filter {
    /// A filter for standard (11-bit) identifiers only.
    pub const fn standard(id: u32, mask: u32) -> Self {
        Self {
            id,
            mask,
            extended: Some(false),
        }
    }

    /// A filter for extended (29-bit) identifiers only.
    pub const fn extended(id: u32, mask: u32) -> Self {
        Self {
            id,
            mask,
            extended: Some(true),
        }
    }

    /// A filter for identifiers of either format, as a python-can filter without
    /// `extended`.
    pub const fn any(id: u32, mask: u32) -> Self {
        Self {
            id,
            mask,
            extended: None,
        }
    }

    /// The identifier bits to match.
    pub const fn id(&self) -> u32 {
        self.id
    }

    /// Which bits of the identifier must match.
    pub const fn mask(&self) -> u32 {
        self.mask
    }

    /// `Some(true)` for extended identifiers only, `Some(false)` for standard only,
    /// `None` for both.
    pub const fn extended_only(&self) -> Option<bool> {
        self.extended
    }

    /// Whether the frame passes this filter.
    pub fn matches(&self, frame: &Frame) -> bool {
        let (raw, extended) = match frame {
            Frame::Error(_) => return true,
            Frame::Xl(f) => (u32::from(f.priority()), false),
            other => match other.id() {
                Some(id) => (id.as_raw(), id.is_extended()),
                None => return true,
            },
        };
        if self.extended.is_some_and(|e| e != extended) {
            return false;
        }
        (raw ^ self.id) & self.mask == 0
    }
}

/// Whether the frame passes any of the filters. With no filters, every frame passes.
pub fn matches_any(filters: &[Filter], frame: &Frame) -> bool {
    filters.is_empty() || filters.iter().any(|f| f.matches(frame))
}

#[cfg(feature = "std")]
pub use software::SoftwareFilters;

#[cfg(feature = "std")]
mod software {
    use alloc::vec::Vec;
    use core::time::Duration;
    use std::sync::{PoisonError, RwLock};
    use std::time::Instant;

    use super::{Filter, matches_any};
    use crate::error::Result;
    use crate::frame::Frame;
    use crate::message::Message;

    #[derive(Debug, Default)]
    struct State {
        filters: Vec<Filter>,
        exact_in_hardware: bool,
    }

    /// The software side of receive filtering, for backends whose hardware can't
    /// express every filter exactly.
    ///
    /// A backend keeps one, calls [`SoftwareFilters::set`] from
    /// [`Bus::set_filters`](crate::Bus::set_filters) after programming what it can into
    /// the hardware, and implements [`Bus::recv`](crate::Bus::recv) with
    /// [`SoftwareFilters::recv`].
    #[derive(Debug, Default)]
    pub struct SoftwareFilters {
        state: RwLock<State>,
    }

    impl SoftwareFilters {
        /// No filters: every frame passes.
        pub fn new() -> Self {
            Self::default()
        }

        /// Replaces the filters. With `exact_in_hardware`, the hardware already
        /// applied them exactly, and every frame it delivers passes.
        pub fn set(&self, filters: &[Filter], exact_in_hardware: bool) {
            let mut state = self.state.write().unwrap_or_else(PoisonError::into_inner);
            state.filters = filters.to_vec();
            state.exact_in_hardware = exact_in_hardware;
        }

        /// Whether a frame delivered by the hardware passes.
        pub fn matches(&self, frame: &Frame) -> bool {
            let state = self.state.read().unwrap_or_else(PoisonError::into_inner);
            state.exact_in_hardware || matches_any(&state.filters, frame)
        }

        /// Receives the next message that passes, calling `recv_raw` with the time
        /// left until `timeout` runs out, as often as needed.
        ///
        /// Like python-can, a frame that doesn't pass doesn't restart the timeout:
        /// once it has run out, the result is `Ok(None)`, even if `recv_raw` keeps
        /// delivering frames that don't pass.
        ///
        /// # Errors
        ///
        /// Whatever `recv_raw` returns.
        pub fn recv(
            &self,
            timeout: Option<Duration>,
            mut recv_raw: impl FnMut(Option<Duration>) -> Result<Option<Message>>,
        ) -> Result<Option<Message>> {
            // A timeout too long to represent is the same as none.
            let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
            let remaining = || match (timeout, deadline) {
                (_, Some(d)) => Some(d.saturating_duration_since(Instant::now())),
                (Some(_), None) | (None, _) => None,
            };
            loop {
                let Some(msg) = recv_raw(remaining())? else {
                    return Ok(None);
                };
                if self.matches(&msg.frame) {
                    return Ok(Some(msg));
                }
                if deadline.is_some_and(|d| Instant::now() >= d) {
                    return Ok(None);
                }
            }
        }

        /// Receives several messages at once, for [`Bus::recv_batch`](crate::Bus::recv_batch).
        ///
        /// `recv_raw` does the same without filters: it adds up to as many messages as it is
        /// told, and waits for the first no longer than it is told. It is called again while
        /// none of them pass, with the time left.
        ///
        /// # Errors
        ///
        /// Whatever `recv_raw` returns. What it added before is filtered and kept.
        pub fn recv_batch(
            &self,
            messages: &mut Vec<Message>,
            max: usize,
            timeout: Option<Duration>,
            mut recv_raw: impl FnMut(&mut Vec<Message>, usize, Option<Duration>) -> Result<usize>,
        ) -> Result<usize> {
            if max == 0 {
                return Ok(0);
            }
            let deadline = timeout.and_then(|t| Instant::now().checked_add(t));
            let start = messages.len();
            loop {
                let left = deadline.map(|d| d.saturating_duration_since(Instant::now()));
                let result = recv_raw(messages, max, left);
                let received = messages.len() - start;
                self.retain(messages, start);
                let passed = messages.len() - start;
                result?;
                let late = deadline.is_some_and(|d| Instant::now() >= d);
                if passed > 0 || received == 0 || late {
                    return Ok(passed);
                }
            }
        }

        /// Removes the messages from `start` on that don't pass.
        fn retain(&self, messages: &mut Vec<Message>, start: usize) {
            let state = self.state.read().unwrap_or_else(PoisonError::into_inner);
            if state.exact_in_hardware || state.filters.is_empty() {
                return;
            }
            let mut index = 0;
            messages.retain(|msg| {
                index += 1;
                index <= start || matches_any(&state.filters, &msg.frame)
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error_frame::{ErrorClass, ErrorFrame};
    use crate::frame::{DataFrame, XlFrame};
    use crate::id::{extended, standard};

    fn std_frame(id: u16) -> Frame {
        DataFrame::new(standard(id).unwrap(), &[]).unwrap().into()
    }

    fn ext_frame(id: u32) -> Frame {
        DataFrame::new(extended(id).unwrap(), &[]).unwrap().into()
    }

    #[test]
    fn id_and_mask() {
        let f = Filter::any(0x100, 0x7F0);
        assert!(f.matches(&std_frame(0x105)));
        assert!(!f.matches(&std_frame(0x205)));
        assert!(f.matches(&ext_frame(0x105)));
        assert!(!Filter::standard(0x100, 0x7F0).matches(&ext_frame(0x105)));
        assert!(Filter::extended(0x100, 0x7F0).matches(&ext_frame(0x105)));
    }

    #[test]
    fn special_frames() {
        let f = Filter::standard(0x100, 0x7FF);
        assert!(f.matches(&ErrorFrame::new(ErrorClass::BUS_OFF).into()));
        assert!(f.matches(&XlFrame::new(0x100, &[1]).unwrap().into()));
        assert!(!f.matches(&XlFrame::new(0x101, &[1]).unwrap().into()));
        assert!(
            !Filter::extended(0x100, 0x7FF).matches(&XlFrame::new(0x100, &[1]).unwrap().into())
        );
    }

    #[test]
    fn empty_passes_everything() {
        assert!(matches_any(&[], &std_frame(1)));
        let filters = [Filter::standard(1, 0x7FF), Filter::standard(2, 0x7FF)];
        assert!(matches_any(&filters, &std_frame(2)));
        assert!(!matches_any(&filters, &std_frame(3)));
    }

    #[cfg(feature = "std")]
    #[test]
    fn software_recv_skips_and_times_out() {
        use crate::message::Message;
        use alloc::collections::VecDeque;
        use core::time::Duration;

        let sw = SoftwareFilters::new();
        sw.set(&[Filter::standard(0x10, 0x7FF)], false);
        let mut queue: VecDeque<_> = [0x1, 0x10, 0x2]
            .into_iter()
            .map(|id| Message::now(std_frame(id)))
            .collect();
        let got = sw
            .recv(Some(Duration::from_secs(1)), |_| Ok(queue.pop_front()))
            .unwrap();
        assert_eq!(got.unwrap().frame, std_frame(0x10));
        // 0x2 is filtered out, then the queue is empty: no message.
        assert_eq!(
            sw.recv(Some(Duration::ZERO), |_| Ok(queue.pop_front()))
                .unwrap(),
            None
        );

        sw.set(&[Filter::standard(0x10, 0x7FF)], true);
        assert!(sw.matches(&std_frame(0x99)));
    }
}
