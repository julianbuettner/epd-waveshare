//! A simple Driver for the Waveshare 7.5" E-Ink Display (V2) via SPI
//!
//! # References
//!
//! - [Datasheet](https://www.waveshare.com/wiki/7.5inch_e-Paper_HAT)
//! - [Waveshare C driver](https://github.com/waveshare/e-Paper/blob/702def0/RaspberryPi%26JetsonNano/c/lib/e-Paper/EPD_7in5_V2.c)
//! - [Waveshare Python driver](https://github.com/waveshare/e-Paper/blob/702def0/RaspberryPi%26JetsonNano/python/lib/waveshare_epd/epd7in5_V2.py)
//!
//! # Buffers
//!
//! A set bit is a white pixel, like [`Color::White`] in the buffers of this crate,
//! for the old frame as well as for the new one: the driver selects that polarity
//! with the data polarity bits of the VCOM and data interval setting (`DDX = 01`).
//!
//! # Partial refresh
//!
//! The controller compares the new frame with the old one, which it keeps in a
//! second buffer, to pick the waveform of every pixel. With the waveform of
//! [`RefreshLut::Quick`], pixels that stay as they are are not driven, so nothing
//! flashes. After a refresh the controller copies the new frame to the old one
//! itself (`N2OCP`); after a reset, such as the one of
//! [`wake_up`](WaveshareDisplay::wake_up), the old frame has to be written again
//! with [`QuickRefresh::update_old_frame`].
//!
//! The waveforms live in the panel's OTP. Panels of early batches have none for the
//! partial refresh and flash on [`RefreshLut::Quick`] too.
//!
//! # Four shades of gray
//!
//! Newer panels (Waveshare: sold after 2024-10-23) have a waveform in their OTP
//! that drives every pixel to one of four shades. It picks the shade by the pixel's
//! bits in the two buffers of the controller, which hold a plane of the image each
//! instead of the old and the new frame:
//!
//! | Shade      | [`update_old_frame`](QuickRefresh::update_old_frame) | [`update_new_frame`](QuickRefresh::update_new_frame) |
//! |------------|---|---|
//! | white      | 0 | 0 |
//! | light gray | 1 | 0 |
//! | dark gray  | 0 | 1 |
//! | black      | 1 | 1 |
//!
//! Unlike everywhere else in this driver, a set bit is ink here: the mode is set up
//! byte for byte like in Waveshare's driver, with its data polarity. A refresh in
//! four shades starts with [`Epd7in5::wake_up_four_gray`] in place of
//! [`wake_up`](WaveshareDisplay::wake_up), which resets the panel, then both
//! planes are written and [`display_frame`](WaveshareDisplay::display_frame)
//! shows them. The whole panel flashes, and there is no partial refresh in four
//! shades. The next [`wake_up`](WaveshareDisplay::wake_up) leaves the mode.
//!
//! Important note for V2:
//! Revision V2 has been released on 2019.11, the resolution is upgraded to 800×480, from 640×384 of V1.
//! The hardware and interface of V2 are compatible with V1, however, the related software should be updated.

use embedded_hal::{
    delay::DelayNs,
    digital::{InputPin, OutputPin},
    spi::SpiDevice,
};

use crate::color::Color;
use crate::interface::DisplayInterface;
use crate::traits::{InternalWiAdditions, QuickRefresh, RefreshLut, WaveshareDisplay};

pub(crate) mod command;
use self::command::Command;
use crate::buffer_len;

/// Full size buffer for use with the 7in5 v2 EPD
#[cfg(feature = "graphics")]
pub type Display7in5 = crate::graphics::Display<
    WIDTH,
    HEIGHT,
    false,
    { buffer_len(WIDTH as usize, HEIGHT as usize) },
    Color,
>;

/// Width of the display
pub const WIDTH: u32 = 800;
/// Height of the display
pub const HEIGHT: u32 = 480;
/// Default Background Color
pub const DEFAULT_BACKGROUND_COLOR: Color = Color::White;
const IS_BUSY_LOW: bool = true;
const SINGLE_BYTE_WRITE: bool = false;

/// VCOM and data interval setting of the full refresh: a set bit is a white pixel
/// (`DDX = 01`), the border is driven white and the controller copies the new frame
/// to the old one after a refresh (`N2OCP`).
const CDI_FULL: [u8; 2] = [0x29, 0x07];
/// The same for the partial refresh, with a floating border (`BDZ`), which would
/// otherwise be driven by every refresh.
const CDI_QUICK: [u8; 2] = [0xA9, 0x07];
/// Cascade setting: the waveform is the one of the temperature the panel measures.
const CCSET_MEASURED_TEMPERATURE: u8 = 0x00;
/// Cascade setting: the waveform is the one of the forced temperature (`TSFIX`).
const CCSET_FORCED_TEMPERATURE: u8 = 0x02;
/// The forced temperature that selects the waveform of the partial refresh.
const TSSET_PARTIAL_REFRESH: u8 = 0x6E;
/// The forced temperature that selects the waveform of the four shades of gray.
const TSSET_FOUR_GRAY: u8 = 0x5F;
/// VCOM and data interval setting of the four shades of gray, as in Waveshare's
/// driver: a set bit is ink (`DDX = 00`).
const CDI_FOUR_GRAY: [u8; 2] = [0x10, 0x07];

/// Epd7in5 (V2) driver
///
pub struct Epd7in5<SPI, BUSY, DC, RST, DELAY> {
    /// Connection Interface
    interface: DisplayInterface<SPI, BUSY, DC, RST, DELAY, SINGLE_BYTE_WRITE>,
    /// Background Color
    color: Color,
}

impl<SPI, BUSY, DC, RST, DELAY> InternalWiAdditions<SPI, BUSY, DC, RST, DELAY>
    for Epd7in5<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    fn init(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        // Reset the device
        self.interface.reset(delay, 10_000, 2_000);

        // V2 procedure as described here:
        // https://github.com/waveshare/e-Paper/blob/master/RaspberryPi%26JetsonNano/python/lib/waveshare_epd/epd7in5bc_V2.py
        // and as per specs:
        // https://www.waveshare.com/w/upload/6/60/7.5inch_e-Paper_V2_Specification.pdf

        self.cmd_with_data(spi, Command::PowerSetting, &[0x07, 0x07, 0x3f, 0x3f])?;
        self.cmd_with_data(spi, Command::BoosterSoftStart, &[0x17, 0x17, 0x28, 0x17])?;
        self.command(spi, Command::PowerOn)?;
        delay.delay_ms(100);
        self.wait_until_idle(spi, delay)?;
        self.cmd_with_data(spi, Command::PanelSetting, &[0x1F])?;
        self.cmd_with_data(spi, Command::TconResolution, &[0x03, 0x20, 0x01, 0xE0])?;
        self.cmd_with_data(spi, Command::DualSpi, &[0x00])?;
        self.cmd_with_data(spi, Command::VcomAndDataIntervalSetting, &CDI_FULL)?;
        self.cmd_with_data(spi, Command::TconSetting, &[0x22])?;
        Ok(())
    }
}

impl<SPI, BUSY, DC, RST, DELAY> WaveshareDisplay<SPI, BUSY, DC, RST, DELAY>
    for Epd7in5<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    type DisplayColor = Color;
    fn new(
        spi: &mut SPI,
        busy: BUSY,
        dc: DC,
        rst: RST,
        delay: &mut DELAY,
        delay_us: Option<u32>,
    ) -> Result<Self, SPI::Error> {
        let interface = DisplayInterface::new(busy, dc, rst, delay_us);
        let color = DEFAULT_BACKGROUND_COLOR;

        let mut epd = Epd7in5 { interface, color };

        epd.init(spi, delay)?;

        Ok(epd)
    }

    fn wake_up(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.init(spi, delay)
    }

    fn sleep(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        self.command(spi, Command::PowerOff)?;
        self.wait_until_idle(spi, delay)?;
        self.cmd_with_data(spi, Command::DeepSleep, &[0xA5])?;
        Ok(())
    }

    fn update_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        // A previous partial update leaves the panel in partial mode, which would
        // otherwise restrict this refresh to the old partial window.
        self.command(spi, Command::PartialOut)?;
        self.cmd_with_data(spi, Command::DataStartTransmission2, buffer)?;
        Ok(())
    }

    /// Only looks like a partial refresh once the quick waveform has been
    /// selected via `set_lut(Some(RefreshLut::Quick))`; with the default
    /// waveform the whole panel still flashes. `x` and `width` have to be
    /// multiples of 8.
    fn update_partial_frame(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        buffer: &[u8],
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        debug_assert_eq!(buffer.len() as u32, width / 8 * height);
        debug_assert_eq!(x % 8, 0, "x must be a multiple of 8");
        debug_assert_eq!(width % 8, 0, "width must be a multiple of 8");

        // The panel stays in partial mode until the following `display_frame`
        // has run; it is left again by the next full frame update.
        self.set_partial_window(spi, x, y, width, height)?;
        self.cmd_with_data(spi, Command::DataStartTransmission2, buffer)?;
        Ok(())
    }

    fn display_frame(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        self.command(spi, Command::DisplayRefresh)?;
        Ok(())
    }

    fn update_and_display_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.update_frame(spi, buffer, delay)?;
        self.command(spi, Command::DisplayRefresh)?;
        Ok(())
    }

    fn clear_frame(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        self.command(spi, Command::PartialOut)?;
        self.send_resolution(spi)?;

        // The old frame is the opposite of the new one, so that every pixel is
        // driven, whatever waveform is selected.
        let color = self.color.get_byte_value();

        self.command(spi, Command::DataStartTransmission1)?;
        self.interface
            .data_x_times(spi, !color, WIDTH / 8 * HEIGHT)?;

        self.command(spi, Command::DataStartTransmission2)?;
        self.interface
            .data_x_times(spi, color, WIDTH / 8 * HEIGHT)?;

        self.command(spi, Command::DisplayRefresh)?;
        Ok(())
    }

    fn set_background_color(&mut self, color: Color) {
        self.color = color;
    }

    fn background_color(&self) -> &Color {
        &self.color
    }

    fn width(&self) -> u32 {
        WIDTH
    }

    fn height(&self) -> u32 {
        HEIGHT
    }

    /// Selects the waveform of the following refreshes: [`RefreshLut::Quick`] is
    /// the one of the partial refresh, which drives only the pixels that differ
    /// between the old and the new frame (see the module docs), [`RefreshLut::Full`]
    /// or `None` the default one, which flashes the whole panel.
    fn set_lut(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        refresh_rate: Option<RefreshLut>,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        match refresh_rate {
            Some(RefreshLut::Quick) => {
                // Waveforms are picked by forcing a temperature, see
                // `Command::ForceTemperature`.
                self.cmd_with_data(spi, Command::CascadeSetting, &[CCSET_FORCED_TEMPERATURE])?;
                self.cmd_with_data(spi, Command::ForceTemperature, &[TSSET_PARTIAL_REFRESH])?;
                self.cmd_with_data(spi, Command::VcomAndDataIntervalSetting, &CDI_QUICK)?;
            }
            Some(RefreshLut::Full) | None => {
                self.cmd_with_data(spi, Command::CascadeSetting, &[CCSET_MEASURED_TEMPERATURE])?;
                self.cmd_with_data(spi, Command::VcomAndDataIntervalSetting, &CDI_FULL)?;
            }
        }
        Ok(())
    }

    fn wait_until_idle(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.interface
            .wait_until_idle_with_cmd(spi, delay, IS_BUSY_LOW, Command::GetStatus)
    }
}

impl<SPI, BUSY, DC, RST, DELAY> Epd7in5<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    /// Resets the panel and sets it up for a refresh in four shades of gray, see the
    /// module docs: the frames written after it are the two planes of the image.
    ///
    /// The steps are those of `EPD_7IN5_V2_Init_4Gray` in Waveshare's driver, which
    /// leaves the power setting and the resolution at the controller's defaults.
    pub fn wake_up_four_gray(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.interface.reset(delay, 10_000, 2_000);

        self.cmd_with_data(spi, Command::PanelSetting, &[0x1F])?;
        self.cmd_with_data(spi, Command::VcomAndDataIntervalSetting, &CDI_FOUR_GRAY)?;
        self.command(spi, Command::PowerOn)?;
        delay.delay_ms(100);
        self.wait_until_idle(spi, delay)?;
        self.cmd_with_data(spi, Command::BoosterSoftStart, &[0x27, 0x27, 0x18, 0x17])?;
        // Waveforms are picked by forcing a temperature, see
        // `Command::ForceTemperature`.
        self.cmd_with_data(spi, Command::CascadeSetting, &[CCSET_FORCED_TEMPERATURE])?;
        self.cmd_with_data(spi, Command::ForceTemperature, &[TSSET_FOUR_GRAY])?;
        Ok(())
    }

    fn command(&mut self, spi: &mut SPI, command: Command) -> Result<(), SPI::Error> {
        self.interface.cmd(spi, command)
    }

    fn send_data(&mut self, spi: &mut SPI, data: &[u8]) -> Result<(), SPI::Error> {
        self.interface.data(spi, data)
    }

    fn cmd_with_data(
        &mut self,
        spi: &mut SPI,
        command: Command,
        data: &[u8],
    ) -> Result<(), SPI::Error> {
        self.interface.cmd_with_data(spi, command, data)
    }

    fn send_resolution(&mut self, spi: &mut SPI) -> Result<(), SPI::Error> {
        let w = self.width();
        let h = self.height();

        self.command(spi, Command::TconResolution)?;
        self.send_data(spi, &[(w >> 8) as u8])?;
        self.send_data(spi, &[w as u8])?;
        self.send_data(spi, &[(h >> 8) as u8])?;
        self.send_data(spi, &[h as u8])
    }

    /// Enters partial mode and limits the following data transmissions and the
    /// next display refresh to the given window.
    ///
    /// The window is inclusive on both ends on the wire and the lowest 3 bits of
    /// the horizontal bounds are ignored by the panel, so it is snapped to whole
    /// bytes.
    fn set_partial_window(
        &mut self,
        spi: &mut SPI,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(), SPI::Error> {
        let x_start = x & 0xfff8;
        let x_end = x_start + width - 1;
        let y_end = y + height - 1;

        self.command(spi, Command::PartialIn)?;
        self.command(spi, Command::PartialWindow)?;
        self.send_data(
            spi,
            &[
                (x_start >> 8) as u8,
                x_start as u8,
                (x_end >> 8) as u8,
                x_end as u8 | 0x07,
                (y >> 8) as u8,
                y as u8,
                (y_end >> 8) as u8,
                y_end as u8,
                // Gates scan both inside and outside of the partial window.
                0x01,
            ],
        )
    }
}

/// The panel keeps the previously displayed frame in a second buffer to decide
/// how every pixel has to be driven, see the module docs. In both buffers a set
/// bit is a white pixel.
impl<SPI, BUSY, DC, RST, DELAY> QuickRefresh<SPI, BUSY, DC, RST, DELAY>
    for Epd7in5<SPI, BUSY, DC, RST, DELAY>
where
    SPI: SpiDevice,
    BUSY: InputPin,
    DC: OutputPin,
    RST: OutputPin,
    DELAY: DelayNs,
{
    fn update_old_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        self.command(spi, Command::PartialOut)?;
        self.cmd_with_data(spi, Command::DataStartTransmission1, buffer)
    }

    fn update_new_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.update_frame(spi, buffer, delay)
    }

    fn display_new_frame(&mut self, spi: &mut SPI, delay: &mut DELAY) -> Result<(), SPI::Error> {
        self.display_frame(spi, delay)
    }

    fn update_and_display_new_frame(
        &mut self,
        spi: &mut SPI,
        buffer: &[u8],
        delay: &mut DELAY,
    ) -> Result<(), SPI::Error> {
        self.update_and_display_frame(spi, buffer, delay)
    }

    fn update_partial_old_frame(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        buffer: &[u8],
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        debug_assert_eq!(buffer.len() as u32, width / 8 * height);

        self.set_partial_window(spi, x, y, width, height)?;
        self.cmd_with_data(spi, Command::DataStartTransmission1, buffer)
    }

    fn update_partial_new_frame(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        buffer: &[u8],
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(), SPI::Error> {
        self.update_partial_frame(spi, delay, buffer, x, y, width, height)
    }

    fn clear_partial_frame(
        &mut self,
        spi: &mut SPI,
        delay: &mut DELAY,
        x: u32,
        y: u32,
        width: u32,
        height: u32,
    ) -> Result<(), SPI::Error> {
        self.wait_until_idle(spi, delay)?;
        // The old frame is the opposite of the new one, so that every pixel of
        // the window is driven.
        let color = self.color.get_byte_value();

        self.set_partial_window(spi, x, y, width, height)?;

        self.command(spi, Command::DataStartTransmission1)?;
        self.interface
            .data_x_times(spi, !color, width / 8 * height)?;

        self.command(spi, Command::DataStartTransmission2)?;
        self.interface
            .data_x_times(spi, color, width / 8 * height)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn epd_size() {
        assert_eq!(WIDTH, 800);
        assert_eq!(HEIGHT, 480);
        assert_eq!(DEFAULT_BACKGROUND_COLOR, Color::White);
    }
}
