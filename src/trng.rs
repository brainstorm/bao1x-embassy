//! Random numbers from the hardware TRNG.
//!
//! The raw generator is good but not perfect (Xous measures some bias), so
//! its output is never handed out. Every request hashes fresh raw words into
//! a running SHA-512 state and expands half of the result with ChaCha20; the
//! other half stays as the next state.

use rand_chacha::ChaCha20Rng;
use rand_chacha::rand_core::{RngCore, SeedableRng};
use sha2::{Digest, Sha512};
use zeroize::{Zeroize, Zeroizing};

use crate::pac;

/// `SFR_SR`: a word is waiting in `SFR_BUF`.
const READY: u32 = 1 << 28;
const START: u32 = 0x5A;
/// Polls before a word counts as overdue. Far beyond any real wait.
const MAX_POLLS: u32 = 10_000_000;
/// Raw words hashed at start-up and for each request.
const STARTUP_WORDS: usize = 256;
const REQUEST_WORDS: usize = 32;
/// Identical raw words in a row that count as a dead generator: a chance of
/// 2^-64 at full entropy.
const STUCK: u32 = 3;

/// The generator stopped or repeats itself.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Error;

pub struct Trng {
    regs: pac::Trng,
    state: Zeroizing<[u8; 32]>,
    last: u32,
    repeats: u32,
}

impl Trng {
    pub fn new(regs: pac::Trng) -> Result<Self, Error> {
        // The setup boot1 and Xous use: both oscillator families, every
        // analog source on and declared valid, parity filter, output B.
        // SAFETY: documented values for these registers.
        unsafe {
            regs.sfr_crsrc().write(|w| w.bits(0b0_1111));
            regs.sfr_crana().write(|w| w.bits(0xFFFF));
            regs.sfr_pp().write(|w| w.bits(0b10));
            regs.sfr_opt().write(|w| w.bits(0x1_0000));
            regs.sfr_chain_rngchainen0().write(|w| w.bits(u32::MAX));
            regs.sfr_chain_rngchainen1().write(|w| w.bits(u32::MAX));
            regs.sfr_chain_rngchainen2().write(|w| w.bits(u32::MAX));
            regs.sfr_chain_rngchainen3().write(|w| w.bits(u32::MAX));
            regs.sfr_ar_gen().write(|w| w.bits(START));
        }
        let mut trng = Self {
            regs,
            state: Zeroizing::new([0; 32]),
            last: 0,
            repeats: 0,
        };
        let _ = trng.stir(STARTUP_WORDS)?;
        Ok(trng)
    }

    /// One word straight from the generator. For testing the hardware only.
    pub fn raw(&mut self) -> Result<u32, Error> {
        let mut polls = 0;
        while self.regs.sfr_sr().read().bits() & READY == 0 {
            polls += 1;
            if polls == MAX_POLLS {
                return Err(Error);
            }
        }
        let word = self.regs.sfr_buf().read().bits();
        if word == self.last {
            self.repeats += 1;
            if self.repeats + 1 >= STUCK {
                return Err(Error);
            }
        } else {
            self.last = word;
            self.repeats = 0;
        }
        Ok(word)
    }

    /// Mix `words` raw words into the state and return a fresh seed.
    fn stir(&mut self, words: usize) -> Result<Zeroizing<[u8; 32]>, Error> {
        let mut hash = Sha512::new();
        hash.update(*self.state);
        for _ in 0..words {
            hash.update(self.raw()?.to_le_bytes());
        }
        let mut digest = hash.finalize();
        let mut seed = Zeroizing::new([0; 32]);
        self.state.copy_from_slice(&digest[..32]);
        seed.copy_from_slice(&digest[32..]);
        digest.as_mut_slice().zeroize();
        Ok(seed)
    }

    pub fn fill_bytes(&mut self, out: &mut [u8]) -> Result<(), Error> {
        let seed = self.stir(REQUEST_WORDS)?;
        ChaCha20Rng::from_seed(*seed).fill_bytes(out);
        Ok(())
    }
}
