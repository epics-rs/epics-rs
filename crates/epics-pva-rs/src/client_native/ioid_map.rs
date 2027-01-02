//! The maps keyed by a request's IOID.
//!
//! This client gives the IOIDs out in sequence, and one that a server sends
//! only finds what is there. So no peer chooses the keys of such a map, as a
//! server does the SIDs, and it can do without the standard, slower hash that
//! is safe from chosen keys. Nor does one choose the keys of a
//! [`PutLine`](super::put_line::PutLine), which goes by the same hash.

use std::hash::{BuildHasherDefault, Hasher};

use dashmap::DashMap;

pub(super) type IoidMap<V> = DashMap<u32, V, IoidHash>;
pub(super) type IoidHash = BuildHasherDefault<IoidHasher>;

#[derive(Default)]
pub(super) struct IoidHasher(u64);

impl Hasher for IoidHasher {
    /// Twice, as after one round the low bits still cluster for IOIDs some
    /// steps apart.
    fn write_u64(&mut self, n: u64) {
        self.0 ^= n;
        for _ in 0..2 {
            self.0 = self.0.wrapping_mul(0x9E37_79B9_7F4A_7C15);
            self.0 ^= self.0 >> 32;
        }
    }

    fn write_u32(&mut self, ioid: u32) {
        self.write_u64(ioid.into());
    }

    fn write_usize(&mut self, n: usize) {
        self.write_u64(n as u64);
    }

    fn write(&mut self, bytes: &[u8]) {
        for &byte in bytes {
            self.write_u32(byte.into());
        }
    }

    fn finish(&self) -> u64 {
        self.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::hash::BuildHasher;

    /// Whatever step the live IOIDs are apart, they spread as evenly as chance
    /// has it over each part of the hash that a map goes by: on 64 bits and on
    /// 32 the tag, the shard and the bucket.
    #[test]
    fn ioids_in_steps_spread_over_every_part_of_the_hash() {
        const PLACES: usize = 128;
        const EACH: usize = 32;
        let parts: [fn(u64) -> usize; 5] = [
            |hash| (hash >> 57) as usize,
            |hash| ((hash << 7) >> 57) as usize,
            |hash| hash as usize % PLACES,
            |hash| (hash as u32 >> 25) as usize,
            |hash| ((hash as u32) << 7 >> 25) as usize,
        ];
        for step in (1..=256).chain((9..16).map(|bit| 1 << bit)) {
            let mut places = [[0; PLACES]; 5];
            for n in 0..(PLACES * EACH) as u32 {
                let ioid = 0x1000_2000u32.wrapping_add(n * step);
                let hash = IoidHash::default().hash_one(ioid);
                for (places, part) in places.iter_mut().zip(parts) {
                    places[part(hash)] += 1;
                }
            }
            let most = places.map(|places| places.into_iter().max().unwrap());
            assert!(most.iter().all(|&n| n <= 3 * EACH), "step {step}: {most:?}");
        }
    }
}
