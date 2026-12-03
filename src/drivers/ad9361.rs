//! AD9361 tracking-control register access (direct SPI via NIOS).

use crate::Result;
use crate::nios::{Nios16x64, NiosCore};

const AD_WRITE_BIT: u16 = 1 << 15;
const AD_ADDR_MASK: u16 = 0x03FF;

#[repr(u16)]
#[derive(Clone, Copy)]
enum Register {
    CalibrationConfig1 = 0x169,
    DcOffsetConfig2 = 0x18B,
}

/// Calibration Config 1 (0x169): Enable Tracking Mode CH2 (D1) and CH1 (D0), the RX quadrature
/// tracking loops.
const QUADRATURE_TRACKING: u8 = 0b0000_0011;
/// DC Offset Config 2 (0x18B): Enable BB DC Offset Tracking (D5) and Enable RF Offset Tracking (D3).
const DC_TRACKING: u8 = 0b0010_1000;

async fn spi_read(nios: &NiosCore, register: Register) -> Result<u8> {
    let data = nios
        .read(Nios16x64::Ad9361, register as u16 & AD_ADDR_MASK)
        .await?;
    Ok((data >> 56) as u8)
}

async fn spi_write(nios: &NiosCore, register: Register, value: u8) -> Result<()> {
    let address = AD_WRITE_BIT | (register as u16 & AD_ADDR_MASK);
    nios.write(Nios16x64::Ad9361, address, (value as u64) << 56)
        .await
}

/// Turns the RX quadrature and DC offset tracking loops on or off, leaving the corrections they
/// have reached in place and every other bit of the two registers as it was, as Analog's
/// `ad9361_tracking_control` sets them.
pub(crate) async fn set_tracking(nios: &NiosCore, enabled: bool) -> Result<()> {
    for (register, bits) in [
        (Register::DcOffsetConfig2, DC_TRACKING),
        (Register::CalibrationConfig1, QUADRATURE_TRACKING),
    ] {
        let value = spi_read(nios, register).await?;
        let value = if enabled { value | bits } else { value & !bits };
        spi_write(nios, register, value).await?;
    }
    Ok(())
}

/// Whether any of the tracking loops `set_tracking` controls is on.
pub(crate) async fn tracking(nios: &NiosCore) -> Result<bool> {
    let quadrature = spi_read(nios, Register::CalibrationConfig1).await? & QUADRATURE_TRACKING;
    let dc = spi_read(nios, Register::DcOffsetConfig2).await? & DC_TRACKING;
    Ok(quadrature != 0 || dc != 0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_tracking_bits_are_analogs() {
        // ad9361.h: ENABLE_TRACKING_MODE_CH1/CH2 are D0/D1 of 0x169; ENABLE_BB_DC_OFFSET_TRACKING
        // and ENABLE_RF_OFFSET_TRACKING are D5 and D3 of 0x18B.
        assert_eq!(QUADRATURE_TRACKING, (1 << 1) | (1 << 0));
        assert_eq!(DC_TRACKING, (1 << 5) | (1 << 3));
        // As the chip reads with tracking on after its start-up, and off.
        assert_eq!(0xCF & !QUADRATURE_TRACKING, 0xCC);
        assert_eq!(0xAD & !DC_TRACKING, 0x85);
    }
}
