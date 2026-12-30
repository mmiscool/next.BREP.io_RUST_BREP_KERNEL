//! The numbers `rands()` draws, as OpenSCAD draws them: a seeded program gets
//! the same ones here, so it makes the same shape.

/// The MT19937 generator (Matsumoto and Nishimura, 1998).
pub struct MersenneTwister {
    state: [u32; 624],
    next: usize,
}

impl MersenneTwister {
    pub fn new(seed: u32) -> Self {
        let mut state = [seed; 624];
        for i in 1..624 {
            let before = state[i - 1];
            state[i] = 1_812_433_253u32.wrapping_mul(before ^ (before >> 30)).wrapping_add(i as u32);
        }
        MersenneTwister { state, next: 624 }
    }

    fn word(&mut self) -> u32 {
        if self.next == 624 {
            for k in 0..624 {
                let y = (self.state[k] & 0x8000_0000) | (self.state[(k + 1) % 624] & 0x7fff_ffff);
                self.state[k] = self.state[(k + 397) % 624] ^ (y >> 1) ^ if y & 1 == 1 { 0x9908_b0df } else { 0 };
            }
            self.next = 0;
        }
        let mut y = self.state[self.next];
        self.next += 1;
        y ^= y >> 11;
        y ^= (y << 7) & 0x9d2c_5680;
        y ^= (y << 15) & 0xefc6_0000;
        y ^ (y >> 18)
    }

    /// A number in [0, 1) of 64 random bits, rounded: two words, low first.
    pub fn unit(&mut self) -> f64 {
        const WORD: f64 = 4_294_967_296.0;
        let low = self.word() as f64;
        let high = self.word() as f64;
        ((low + high * WORD) / (WORD * WORD)).min(1.0 - f64::EPSILON / 2.0)
    }
}

/// The generator's seed for a `seed_value`: the number modulo 2^31 - 1 with
/// its sign (a fraction as the residue it is equal to), so a small whole
/// number is itself.
pub fn seed(v: f64) -> u32 {
    const BITS: i32 = 31;
    const PRIME: u64 = (1 << BITS) - 1;
    if v.is_nan() || v == 0.0 {
        return 0;
    }
    if v.is_infinite() {
        return if v > 0.0 { 314_159 } else { -314_159i32 as u32 };
    }
    // |v| = m * 2^e with m whole; 2^31 is 1 modulo the prime, so a power of
    // two turns the residue's 31 bits round.
    let bits = v.abs().to_bits();
    let (field, fraction) = ((bits >> 52) as i32, bits & ((1 << 52) - 1));
    let (m, e) = if field == 0 { (fraction, -1074) } else { (fraction | (1 << 52), field - 1075) };
    let turn = e.rem_euclid(BITS);
    let residue = ((m % PRIME) << turn) % PRIME;
    let residue = residue as u32;
    if v < 0.0 { residue.wrapping_neg() } else { residue }
}
