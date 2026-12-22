//! Go1 battery feedback. All quantities are observations, never power commands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Battery {
    pub version: [u8; 2],
    pub status: u8,
    pub soc: u8,
    pub current_ma: i32,
    pub cycles: u16,
    pub temps_c: [i8; 4],
    pub cell_mv: [u16; 10],
}

impl Battery {
    // The compressed low-level record stores cell voltages in 32 mV steps.
    pub fn from_low(bytes: &[u8; 24]) -> Self {
        Self::fields(
            bytes,
            std::array::from_fn(|i| u16::from(bytes[14 + i]) * 32),
        )
    }

    pub fn from_expanded(bytes: &[u8; 34]) -> Self {
        Self::fields(
            bytes,
            std::array::from_fn(|i| u16::from_le_bytes([bytes[14 + 2 * i], bytes[15 + 2 * i]])),
        )
    }

    fn fields(b: &[u8], cell_mv: [u16; 10]) -> Self {
        Self {
            version: [b[0], b[1]],
            status: b[2],
            soc: b[3],
            current_ma: i32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            cycles: u16::from_le_bytes([b[8], b[9]]),
            temps_c: std::array::from_fn(|i| b[10 + i] as i8),
            cell_mv,
        }
    }

    /// The six cells, in mV. None when the reading is not plausible. No inference from voltage.
    /// The pack monitor has ten places. This robot's pack (read 2026-12-22) uses 0, 1, 4, 5, 6 and 9;
    /// an unused place reads 32 mV there. The simulator uses the first six.
    pub fn cells(&self) -> Option<[u16; 6]> {
        const PLACES: [[usize; 6]; 2] = [[0, 1, 4, 5, 6, 9], [0, 1, 2, 3, 4, 5]];
        if self.soc > 100 { return None; }
        PLACES.iter().find(|p| (0..10).all(|i| {
            if p.contains(&i) { (1500..=5000).contains(&self.cell_mv[i]) } else { self.cell_mv[i] <= 32 }
        })).map(|p| p.map(|i| self.cell_mv[i]))
    }

    pub fn pack_mv(&self) -> Option<u32> { self.cells().map(|c| c.iter().map(|&v| u32::from(v)).sum()) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sdk_layouts_agree() {
        let mut low = [
            1, 2, 1, 47, 46, 251, 255, 255, 88, 0, 255, 22, 23, 24, 110, 111, 112, 113, 114, 115,
            0, 0, 0, 0,
        ];
        let mut expanded = [0; 34];
        expanded[..14].copy_from_slice(&low[..14]);
        for (pair, mv) in expanded[14..]
            .chunks_exact_mut(2)
            .zip([3520u16, 3552, 3584, 3616, 3648, 3680])
        {
            pair.copy_from_slice(&mv.to_le_bytes());
        }
        for pct in 0..=100 {
            low[3] = pct;
            expanded[3] = pct;
            let sample = Battery::from_low(&low);
            assert_eq!(sample, Battery::from_expanded(&expanded));
            assert_eq!(sample.soc, pct);
            assert_eq!(sample.current_ma, -1234);
            assert_eq!(sample.cycles, 88);
            assert_eq!(sample.temps_c, [-1, 22, 23, 24]);
            assert_eq!(sample.pack_mv(), Some(21600));
        }
        for (i, v) in [(3, 101), (14, 0), (19, 255), (20, 110)] {
            let mut bad = low;
            bad[i] = v;
            assert_eq!(Battery::from_low(&bad).pack_mv(), None);
        }
    }

    /// Values the real pack sent on 2026-12-22.
    #[test]
    fn real_pack_uses_six_of_ten_places() {
        let mut b = Battery { soc: 61, cell_mv: [3680, 3680, 32, 32, 3680, 3680, 3680, 32, 32, 3648], ..Default::default() };
        assert_eq!(b.cells(), Some([3680, 3680, 3680, 3680, 3680, 3648]));
        assert_eq!(b.pack_mv(), Some(22048));
        b.cell_mv[4] = 32;
        assert_eq!(b.pack_mv(), None);
    }
}
