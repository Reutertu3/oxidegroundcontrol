//! Flashing an STM32 through its ROM USB DFU bootloader (DfuSe, 0483:df11), for Betaflight boards.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

pub const VENDOR: u16 = 0x0483;
pub const PRODUCT: u16 = 0xdf11;

const DNLOAD: u8 = 1;
const UPLOAD: u8 = 2;
const GETSTATUS: u8 = 3;
const CLRSTATUS: u8 = 4;
const ABORT: u8 = 6;

const SET_ADDRESS: u8 = 0x21;
const ERASE_PAGE: u8 = 0x41;

const STATE_IDLE: u8 = 2;
const STATE_DNBUSY: u8 = 4;
const STATE_DNLOAD_IDLE: u8 = 5;
const STATE_UPLOAD_IDLE: u8 = 9;
const STATE_ERROR: u8 = 10;

/// The longest wait for one erase or write. A 128 KB sector of an F7 erases in about 2 s.
const BUSY_TIMEOUT: Duration = Duration::from_secs(10);

/// Control transfers of the DFU interface.
pub trait Usb {
    fn out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), String>;
    fn input(&mut self, request: u8, value: u16, len: u16) -> Result<Vec<u8>, String>;
}

/// One page (sector) of the flash.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Page {
    pub start: u32,
    pub size: u32,
    /// The bootloader can erase and write it.
    pub writable: bool,
}

/// The pages of the internal flash, from the name of the DFU alternate setting, for example
/// `@Internal Flash  /0x08000000/04*016Kg,01*064Kg,03*128Kg`.
pub fn layout(name: &str) -> Result<Vec<Page>, String> {
    let bad = || format!("Oxide does not know the flash layout {name:?}.");
    let mut parts = name.split('/').skip(1);
    let mut pages = Vec::new();
    while let (Some(address), Some(sectors)) = (parts.next(), parts.next()) {
        let mut at = u32::from_str_radix(address.trim().trim_start_matches("0x"), 16).map_err(|_| bad())?;
        for group in sectors.split(',') {
            let (count, size) = group.trim().split_once('*').ok_or_else(bad)?;
            let count: u32 = count.parse().map_err(|_| bad())?;
            let digits = size.trim_end_matches(|c: char| !c.is_ascii_digit());
            let rest = &size[digits.len()..];
            let mut size: u32 = digits.parse().map_err(|_| bad())?;
            let mut kind = rest.chars();
            match kind.next() {
                Some('K') => size *= 1024,
                Some('M') => size *= 1024 * 1024,
                Some(' ') => {}
                _ => return Err(bad()),
            }
            // a to g: bit 0 readable, bit 1 erasable, bit 2 writable.
            let flags = kind.next().map_or(0, |c| (c as u32).wrapping_sub('a' as u32) + 1);
            for _ in 0..count {
                pages.push(Page {
                    start: at,
                    size,
                    writable: flags & 0b110 == 0b110,
                });
                at = at.checked_add(size).ok_or_else(bad)?;
            }
        }
    }
    if pages.is_empty() {
        return Err(bad());
    }
    Ok(pages)
}

/// The runs of consecutive addresses in a HEX file.
fn segments(image: &BTreeMap<u32, u8>) -> Vec<(u32, Vec<u8>)> {
    let mut out: Vec<(u32, Vec<u8>)> = Vec::new();
    for (&a, &b) in image {
        match out.last_mut() {
            Some((start, data)) if *start + data.len() as u32 == a => data.push(b),
            _ => out.push((a, vec![b])),
        }
    }
    out
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Step {
    Erasing(f32),
    Writing(f32),
    Verifying(f32),
}

struct Dfu<'a, U> {
    usb: &'a mut U,
}

impl<U: Usb> Dfu<'_, U> {
    /// bStatus and bState, after the poll time that the device asks for.
    fn status(&mut self) -> Result<(u8, u8), String> {
        let s = self.usb.input(GETSTATUS, 0, 6)?;
        let [status, t0, t1, t2, state, ..] = s[..] else {
            return Err("short DFU status".into());
        };
        let wait = u32::from_le_bytes([t0, t1, t2, 0]);
        if state == STATE_DNBUSY {
            std::thread::sleep(Duration::from_millis(u64::from(wait.min(5000))));
        }
        Ok((status, state))
    }

    fn idle(&mut self) -> Result<(), String> {
        for _ in 0..10 {
            match self.status()? {
                (_, STATE_IDLE) => return Ok(()),
                (_, STATE_ERROR) => self.usb.out(CLRSTATUS, 0, &[])?,
                (_, STATE_DNLOAD_IDLE | STATE_UPLOAD_IDLE) => self.usb.out(ABORT, 0, &[])?,
                _ => std::thread::sleep(Duration::from_millis(20)),
            }
        }
        Err("The DFU bootloader does not get ready.".into())
    }

    /// A download (command or data), then the status until the device has done it.
    fn download(&mut self, block: u16, data: &[u8], what: &str) -> Result<(), String> {
        self.usb.out(DNLOAD, block, data)?;
        let until = Instant::now() + BUSY_TIMEOUT;
        loop {
            match self.status()? {
                (0, STATE_DNLOAD_IDLE) => return Ok(()),
                (0, STATE_DNBUSY) if Instant::now() < until => {}
                (status, state) => return Err(format!("{what} failed (DFU status {status}, state {state})")),
            }
        }
    }

    fn command(&mut self, cmd: u8, address: u32, what: &str) -> Result<(), String> {
        let mut data = vec![cmd];
        data.extend(address.to_le_bytes());
        self.download(0, &data, what)
    }

    fn read(&mut self, address: u32, len: u16) -> Result<Vec<u8>, String> {
        self.idle()?;
        self.command(SET_ADDRESS, address, "the address")?;
        self.usb.out(ABORT, 0, &[])?;
        let data = self.usb.input(UPLOAD, 2, len)?;
        if data.len() != usize::from(len) {
            return Err(format!("read {} of {len} bytes at {address:#010x}", data.len()));
        }
        Ok(data)
    }
}

/// Erases the pages that the image uses, writes and reads back the image, then starts the firmware. Other pages,
/// for example the Betaflight settings, stay as they are. Refuses an image outside the writable pages before the
/// first erase.
pub fn flash<U: Usb>(
    usb: &mut U,
    pages: &[Page],
    transfer: u16,
    image: &BTreeMap<u32, u8>,
    progress: &mut dyn FnMut(Step),
) -> Result<(), String> {
    let segments = segments(image);
    if segments.is_empty() {
        return Err("The firmware file has no data.".into());
    }
    let mut erase: Vec<Page> = Vec::new();
    for &a in image.keys() {
        let page = pages
            .iter()
            .find(|p| (p.start..p.start + p.size).contains(&a))
            .filter(|p| p.writable)
            .ok_or_else(|| format!("The firmware has data at {a:#010x}, outside the flash of this chip."))?;
        if erase.last() != Some(page) {
            erase.push(*page);
        }
    }
    let mut dfu = Dfu { usb };
    dfu.idle()?;
    for (i, page) in erase.iter().enumerate() {
        progress(Step::Erasing(i as f32 / erase.len() as f32));
        dfu.command(ERASE_PAGE, page.start, &format!("The erase at {:#010x}", page.start))?;
    }
    let total = image.len() as f32;
    let chunk = usize::from(transfer);
    let mut done = 0;
    for (start, data) in &segments {
        for (n, part) in data.chunks(chunk).enumerate() {
            let at = start + (n * chunk) as u32;
            progress(Step::Writing(done as f32 / total));
            dfu.command(SET_ADDRESS, at, "the address")?;
            dfu.download(2, part, &format!("The write at {at:#010x}"))?;
            done += part.len();
        }
    }
    done = 0;
    for (start, data) in &segments {
        for (n, part) in data.chunks(chunk).enumerate() {
            let at = start + (n * chunk) as u32;
            progress(Step::Verifying(done as f32 / total));
            if dfu.read(at, part.len() as u16)? != part {
                return Err(format!(
                    "The read-back at {at:#010x} is different. Flash again before you fly."
                ));
            }
            done += part.len();
        }
    }
    leave(dfu.usb, segments[0].0)
}

/// Starts the firmware at `address` and leaves the bootloader: a download of 0 bytes after the address.
pub fn leave<U: Usb>(usb: &mut U, address: u32) -> Result<(), String> {
    let mut dfu = Dfu { usb };
    dfu.idle()?;
    dfu.command(SET_ADDRESS, address, "the address")?;
    dfu.usb.out(DNLOAD, 0, &[])?;
    // The device restarts: the status can fail.
    let _ = dfu.usb.input(GETSTATUS, 0, 6);
    Ok(())
}

/// Reads `len` bytes of the flash from `address`. Only reads.
#[cfg_attr(not(test), allow(dead_code))]
pub fn read<U: Usb>(usb: &mut U, transfer: u16, address: u32, len: u32) -> Result<Vec<u8>, String> {
    let mut dfu = Dfu { usb };
    let mut out = Vec::new();
    while (out.len() as u32) < len {
        let n = (len - out.len() as u32).min(u32::from(transfer)) as u16;
        out.extend(dfu.read(address + out.len() as u32, n)?);
    }
    Ok(out)
}

/// The DFU interface of an STM32 bootloader on USB.
pub struct Device {
    interface: nusb::Interface,
    pub pages: Vec<Page>,
    pub transfer: u16,
}

const USB_TIMEOUT: Duration = Duration::from_secs(5);

impl Device {
    /// The first STM32 DFU bootloader on USB, or None when there is none.
    pub fn find() -> Option<Result<Self, String>> {
        use nusb::MaybeFuture;
        let info = nusb::list_devices()
            .wait()
            .ok()?
            .find(|d| d.vendor_id() == VENDOR && d.product_id() == PRODUCT)?;
        Some(Self::open(&info))
    }

    /// Waits for `find` until `deadline`. An error counts only at the deadline: udev gives the access to a new
    /// device some milliseconds after the device shows on USB.
    pub fn wait(deadline: Instant) -> Option<Result<Self, String>> {
        loop {
            match Self::find() {
                Some(Ok(d)) => return Some(Ok(d)),
                found if Instant::now() >= deadline => return found,
                _ => std::thread::sleep(Duration::from_millis(200)),
            }
        }
    }

    fn open(info: &nusb::DeviceInfo) -> Result<Self, String> {
        use nusb::MaybeFuture;
        let access = |e: nusb::Error| {
            if e.kind() == nusb::ErrorKind::PermissionDenied {
                if cfg!(windows) {
                    "No access to the DFU bootloader. Install the WinUSB driver for \"STM32 BOOTLOADER\" with Zadig."
                        .to_string()
                } else {
                    "No access to the DFU bootloader. Add the udev rule SUBSYSTEM==\"usb\", ATTRS{idVendor}==\"0483\", \
                     ATTRS{idProduct}==\"df11\", TAG+=\"uaccess\" (many distributions have it in 60-dfuse.rules)."
                        .to_string()
                }
            } else {
                format!("DFU bootloader: {e}")
            }
        };
        let device = info.open().wait().map_err(access)?;
        let interface = device.claim_interface(0).wait().map_err(access)?;
        let mut flash = None;
        let mut transfer = 2048;
        for alt in interface.descriptors() {
            for d in alt.descriptors() {
                // The DFU functional descriptor: wTransferSize at byte 5.
                if d.descriptor_type() == 0x21 && d.len() >= 7 {
                    transfer = u16::from_le_bytes([d[5], d[6]]);
                }
            }
            let Some(index) = alt.string_index() else { continue };
            let name = device
                .get_string_descriptor(index, nusb::descriptors::language_id::US_ENGLISH, USB_TIMEOUT)
                .wait()
                .map_err(|e| format!("DFU bootloader: {e}"))?;
            if name.starts_with("@Internal Flash") && flash.is_none() {
                flash = Some((alt.alternate_setting(), name));
            }
        }
        let (alt, name) = flash.ok_or("The DFU bootloader shows no internal flash.")?;
        interface
            .set_alt_setting(alt)
            .wait()
            .map_err(|e| format!("DFU bootloader: {e}"))?;
        Ok(Self {
            interface,
            pages: layout(&name)?,
            transfer: transfer.clamp(64, 4096),
        })
    }
}

impl Usb for Device {
    fn out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), String> {
        use nusb::MaybeFuture;
        use nusb::transfer::{ControlOut, ControlType, Recipient};
        self.interface
            .control_out(
                ControlOut {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request,
                    value,
                    index: 0,
                    data,
                },
                USB_TIMEOUT,
            )
            .wait()
            .map_err(|e| format!("USB: {e}"))
    }

    fn input(&mut self, request: u8, value: u16, len: u16) -> Result<Vec<u8>, String> {
        use nusb::MaybeFuture;
        use nusb::transfer::{ControlIn, ControlType, Recipient};
        self.interface
            .control_in(
                ControlIn {
                    control_type: ControlType::Class,
                    recipient: Recipient::Interface,
                    request,
                    value,
                    index: 0,
                    length: len,
                },
                USB_TIMEOUT,
            )
            .wait()
            .map_err(|e| format!("USB: {e}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const F722: &str = "@Internal Flash  /0x08000000/04*016Kg,01*064Kg,03*128Kg";

    #[test]
    fn reads_the_flash_layout() {
        let pages = layout(F722).unwrap();
        assert_eq!(pages.len(), 8);
        assert_eq!(
            pages[1],
            Page {
                start: 0x0800_4000,
                size: 0x4000,
                writable: true
            }
        );
        assert_eq!(pages[4].start, 0x0801_0000);
        assert_eq!(pages[7].start + pages[7].size, 0x0808_0000);
        let two = layout("@Option Bytes  /0x1FFF0000/01*032 g/0x1FFF8000/01*016Ka").unwrap();
        assert_eq!(
            (two[0].size, two[0].writable, two[1].start, two[1].writable),
            (32, true, 0x1fff_8000, false)
        );
        for bad in ["@Internal Flash", "@x/0x0800/04*016Q", "@x/zz/04*016Kg"] {
            assert!(layout(bad).is_err(), "{bad}");
        }
    }

    /// The STM32 ROM bootloader with its DfuSe commands, as far as the flash needs them.
    struct FakeStm32 {
        flash: BTreeMap<u32, u8>,
        pages: Vec<Page>,
        address: u32,
        state: u8,
        erased: Vec<u32>,
        busy: bool,
        started: bool,
    }

    impl FakeStm32 {
        fn new() -> Self {
            let pages = layout(F722).unwrap();
            // Old firmware everywhere, and settings in page 1.
            let flash = (0x0800_0000..0x0808_0000u32).map(|a| (a, (a % 251) as u8)).collect();
            Self {
                flash,
                pages,
                address: 0,
                state: STATE_IDLE,
                erased: Vec::new(),
                busy: false,
                started: false,
            }
        }
    }

    impl Usb for FakeStm32 {
        fn out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), String> {
            match request {
                CLRSTATUS | ABORT => self.state = STATE_IDLE,
                DNLOAD if data.is_empty() => self.started = true,
                DNLOAD if value == 0 => {
                    let address = u32::from_le_bytes(data[1..5].try_into().unwrap());
                    match data[0] {
                        SET_ADDRESS => self.address = address,
                        ERASE_PAGE => {
                            let p = self
                                .pages
                                .iter()
                                .find(|p| p.start == address)
                                .expect("erase of a page start");
                            (p.start..p.start + p.size).for_each(|a| {
                                self.flash.insert(a, 0xff);
                            });
                            self.erased.push(address);
                        }
                        c => panic!("command {c:#x}"),
                    }
                    self.busy = true;
                }
                DNLOAD => {
                    let at = self.address + u32::from(value - 2) * 2048;
                    for (i, b) in data.iter().enumerate() {
                        let f = self.flash.get_mut(&(at + i as u32)).expect("write in the flash");
                        assert_eq!(*f, 0xff, "a write needs an erase first");
                        *f = *b;
                    }
                    self.busy = true;
                }
                r => panic!("request {r}"),
            }
            Ok(())
        }

        fn input(&mut self, request: u8, value: u16, len: u16) -> Result<Vec<u8>, String> {
            match request {
                GETSTATUS => {
                    let state = if self.busy {
                        self.busy = false;
                        self.state = STATE_DNLOAD_IDLE;
                        STATE_DNBUSY
                    } else {
                        self.state
                    };
                    Ok(vec![0, 1, 0, 0, state, 0])
                }
                UPLOAD => {
                    assert_eq!(self.state, STATE_IDLE);
                    let at = self.address + u32::from(value - 2) * u32::from(len);
                    Ok((at..at + u32::from(len)).map(|a| self.flash[&a]).collect())
                }
                r => panic!("request {r}"),
            }
        }
    }

    #[test]
    fn flashes_only_the_pages_of_the_firmware_and_keeps_the_settings() {
        // Like a Betaflight F722 build: the vector table in page 0, the code from page 2 on.
        let mut image = BTreeMap::new();
        (0x0800_0000..0x0800_01e0u32).for_each(|a| {
            image.insert(a, (a * 7) as u8);
        });
        (0x0800_8000..0x0802_1003u32).for_each(|a| {
            image.insert(a, (a * 13) as u8);
        });
        let mut fc = FakeStm32::new();
        let settings: Vec<u8> = (0x0800_4000..0x0800_8000u32).map(|a| fc.flash[&a]).collect();
        let mut steps = Vec::new();
        flash(&mut fc, &layout(F722).unwrap(), 2048, &image, &mut |s| steps.push(s)).unwrap();
        assert_eq!(
            fc.erased,
            [0x0800_0000, 0x0800_8000, 0x0800_c000, 0x0801_0000, 0x0802_0000]
        );
        assert!(image.iter().all(|(a, b)| fc.flash[a] == *b));
        let after: Vec<u8> = (0x0800_4000..0x0800_8000u32).map(|a| fc.flash[&a]).collect();
        assert_eq!(after, settings, "the settings page is not touched");
        assert!(fc.started);
        assert!(matches!(steps.last(), Some(Step::Verifying(_))));

        // Data outside the flash: no erase.
        image.insert(0x0808_0000, 1);
        let mut fc = FakeStm32::new();
        let err = flash(&mut fc, &layout(F722).unwrap(), 2048, &image, &mut |_| {}).unwrap_err();
        assert!(err.contains("0x08080000"), "{err}");
        assert!(fc.erased.is_empty());
    }
}
