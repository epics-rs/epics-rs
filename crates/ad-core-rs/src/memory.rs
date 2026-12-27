//! The one way to allocate a size that a PV, a file or an array's dimensions
//! give. Refused memory is an [`ADError::OutOfMemory`] for the caller, where
//! `vec!` ends the process and C writes through NULL.

use crate::error::{ADError, ADResult};
use crate::ndarray::NDElement;

/// The product of `factors`, refused when no `usize` holds it: a wrapped
/// product would pass for a small size.
pub fn checked_product(
    factors: impl IntoIterator<Item = usize, IntoIter: Clone>,
) -> ADResult<usize> {
    let factors = factors.into_iter();
    factors
        .clone()
        .try_fold(1, usize::checked_mul)
        .ok_or_else(|| no_memory(factors))
}

/// `count` zeros, as C's `calloc`.
pub fn try_zeroed<T: NDElement>(count: usize) -> ADResult<Vec<T>> {
    zeroed(count)
}

/// [`try_zeroed`] of the storage unit too, which is no element type.
pub(crate) fn zeroed<T: bytemuck::Zeroable>(count: usize) -> ADResult<Vec<T>> {
    bytemuck::try_zeroed_vec(count).map_err(|()| no_memory([count, size_of::<T>()]))
}

/// An empty vector with room for `count` elements.
pub fn try_with_capacity<T>(count: usize) -> ADResult<Vec<T>> {
    let mut out = Vec::new();
    out.try_reserve_exact(count)
        .map_err(|_| no_memory([count, size_of::<T>()]))?;
    Ok(out)
}

/// Room for `more` elements after those of `out`, growing as a push does.
pub fn try_reserve<T>(out: &mut Vec<T>, more: usize) -> ADResult<()> {
    out.try_reserve(more)
        .map_err(|_| no_memory([out.len().saturating_add(more), size_of::<T>()]))
}

/// `values` in a vector of their own.
pub fn try_copy<T: Copy>(values: &[T]) -> ADResult<Vec<T>> {
    let mut copy = try_with_capacity(values.len())?;
    copy.extend_from_slice(values);
    Ok(copy)
}

fn no_memory(factors: impl IntoIterator<Item = usize>) -> ADError {
    let factors: Vec<_> = factors.into_iter().map(|f| f.to_string()).collect();
    ADError::OutOfMemory(factors.join(" x "))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_product_past_usize_is_refused_and_not_wrapped() {
        assert_eq!(checked_product([]).unwrap(), 1);
        assert_eq!(checked_product([usize::MAX, 1]).unwrap(), usize::MAX);
        assert_eq!(
            checked_product([1 << (usize::BITS - 1), 2])
                .unwrap_err()
                .to_string(),
            format!("no memory for {} x 2 bytes", 1usize << (usize::BITS - 1)),
        );
    }

    /// `isize::MAX` bytes: a layout the allocator is asked for. One element
    /// more is none.
    #[test]
    fn memory_no_machine_has_is_refused() {
        let most = isize::MAX as usize / 8;
        for count in [most, most + 1, usize::MAX] {
            let refused = format!("no memory for {count} x 8 bytes");
            assert_eq!(try_zeroed::<f64>(count).unwrap_err().to_string(), refused);
            assert_eq!(
                try_with_capacity::<f64>(count).unwrap_err().to_string(),
                refused
            );
        }
        assert_eq!(try_zeroed::<f64>(3).unwrap(), [0.0; 3]);
        assert!(try_with_capacity::<f64>(3).unwrap().capacity() >= 3);
    }
}
