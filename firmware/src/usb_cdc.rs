//! USB CDC-ACM host link for ATmega32U4 boards (Arduino Leonardo, SparkFun
//! Pro Micro, ...).
//!
//! The ATmega328P/PB targets of `sinodude-serial` talk to the host over
//! hardware USART0. These 32U4 boards have no USB-to-UART bridge chip: their
//! hardware USART (RXD1/TXD1 on PD2/PD3, header pins D0/D1) is not used by
//! the ICP signals, but serving the host over it would require an external
//! USB serial adapter. The host link is therefore implemented here as a
//! minimal USB CDC-ACM device on top of the chip's USB interface (UDC). The
//! host sees a standard `/dev/ttyACM*` device and the `sinodude` tool works
//! unmodified, with no extra hardware. The ICP signals sit on the remaining
//! header pins (see `IcpPins` in `main.rs`).
//!
//! # Design
//!
//! * The UDC is serviced by polling; no USB interrupt vectors are enabled. The
//!   sinodude protocol is strictly request/response, so the endpoints only
//!   need to be watched while the firmware is idle or between ICP operations.
//!   Host traffic that arrives while an ICP operation is in flight is buffered
//!   by the endpoint FIFOs or NAKed and retried by the host. (Arduino's
//!   USBCore flushes pending output from its SOF interrupt; `poll` does the
//!   equivalent whenever the main loop waits for host data.)
//! * A bus reset is picked up by polling `UDINT` for `EORSTI`, which
//!   re-initialises endpoint 0 so that unplugging and replugging recovers
//!   without a power cycle. A reset landing inside an ICP operation is
//!   handled once the operation finishes: that command's response is lost and
//!   the host tool must retry. Suspend is not handled; the spin limit in
//!   `wait_ueintx` keeps a suspended or broken host from hanging the
//!   firmware.
//! * Register sequences and endpoint configuration values are the proven ones
//!   from Arduino's `USBCore.cpp`/`CDC.cpp` for the ATmega32U4.
//!
//! # Limitations
//!
//! * The board must run at 16 MHz from its crystal (the USB PLL is derived
//!   from it); Arduino Leonardo / Pro Micro defaults. Any other clock rate
//!   fails to lock the PLL and panics, which blinks the RX LED.
//! * Only the CDC-ACM subset the host tool needs is implemented. The line
//!   coding is stored but the baud rate is ignored, and there is no bootloader
//!   auto-reset via the 1200 bps DTR trick.

use core::convert::Infallible;

use atmega_hal::pac;
use nb::Error;

// USB identifiers. 0x1209 is the vendor ID reserved by pid.codes for
// open-source/hobby projects; pick a VID/PID of your own before distributing.
const USB_VID: u16 = 0x1209;
const USB_PID: u16 = 0x0001;

const EP_CONTROL: u8 = 0;
/// Interrupt IN endpoint required by the CDC-ACM descriptor set; never used.
const EP_ACM: u8 = 1;
const EP_BULK_OUT: u8 = 2;
const EP_BULK_IN: u8 = 3;
const EP_FIFO_SIZE: usize = 64;

// UEINTX flag bits.
const UEINTX_TXINI: u8 = 1 << 0;
const UEINTX_RXOUTI: u8 = 1 << 2;
const UEINTX_RXSTPI: u8 = 1 << 3;
const UEINTX_RWAL: u8 = 1 << 5;

// UEINTX is write-zero-to-clear: writing a zero clears a flag, writing a one
// leaves it unchanged. The combined masks below are the proven values from
// Arduino's USBCore.cpp.
const UEINTX_CLEAR_SETUP: u8 = !(UEINTX_RXSTPI | UEINTX_RXOUTI | UEINTX_TXINI);
const UEINTX_CLEAR_OUT: u8 = !UEINTX_RXOUTI;
const UEINTX_CLEAR_IN: u8 = !UEINTX_TXINI;
const UEINTX_RELEASE_TX: u8 = 0x3A;
// Draining a bulk OUT endpoint: Arduino's ReleaseRX also clears NAKOUTI and
// FIFOCON (0x6B). The EP0 data stage keeps using the narrower UEINTX_CLEAR_OUT
// above, matching Arduino's USB_RecvControl.
const UEINTX_RELEASE_RX: u8 = 0x6B;

// UECFG0X endpoint type bits: EPTYPE0 = bit 6, EPTYPE1 = bit 7, EPDIR = bit 0.
// EPTYPE: 00 control, 10 bulk, 11 interrupt. EPDIR: 0 OUT, 1 IN.
const UECFG0_CONTROL: u8 = 0x00;
const UECFG0_BULK_OUT: u8 = 0x80;
const UECFG0_BULK_IN: u8 = 0x81;
const UECFG0_INTERRUPT_IN: u8 = 0xC1;

// UECFG1X size/allocation constants (Arduino USBCore.cpp: EP_SINGLE_64,
// EP_DOUBLE_64 and EP_SINGLE_16). Bits: ALLOC = 1, EPBK = 2..3, EPSIZE = 4..6
// (EPSIZE encodes the packet size as 8 << EPSIZE).
const UECFG1_EP0_64: u8 = 0x32;
const UECFG1_EP_64: u8 = 0x36;
const UECFG1_EP_16: u8 = 0x12;

// UDADDR bits.
const UDADDR_ADDEN: u8 = 1 << 7;

// Standard requests.
const GET_STATUS: u8 = 0x00;
const CLEAR_FEATURE: u8 = 0x01;
const SET_FEATURE: u8 = 0x03;
const SET_ADDRESS: u8 = 0x05;
const GET_DESCRIPTOR: u8 = 0x06;
const SET_DESCRIPTOR: u8 = 0x07;
const GET_CONFIGURATION: u8 = 0x08;
const SET_CONFIGURATION: u8 = 0x09;
const GET_INTERFACE: u8 = 0x0A;
const SET_INTERFACE: u8 = 0x0B;

// CDC class requests.
const CDC_SET_LINE_CODING: u8 = 0x20;
const CDC_GET_LINE_CODING: u8 = 0x21;
const CDC_SET_CONTROL_LINE_STATE: u8 = 0x22;
const CDC_SEND_BREAK: u8 = 0x23;

const REQUEST_TYPE_MASK: u8 = 0x60;
const REQUEST_STANDARD: u8 = 0x00;
const REQUEST_CLASS: u8 = 0x20;
const REQUEST_RECIPIENT_MASK: u8 = 0x03;
const REQUEST_DEVICE: u8 = 0x00;
const REQUEST_INTERFACE: u8 = 0x01;

const DESC_DEVICE: u16 = 0x01;
const DESC_CONFIGURATION: u16 = 0x02;
const DESC_STRING: u16 = 0x03;

/// Spin-wait budget for endpoint flags. Generous on purpose: normal USB
/// latency must never trip it, but a broken host must not hang the
/// programmer either.
const WAIT_LIMIT: u32 = 2_000_000;

/// Device descriptor: CDC-with-IAD layout as used by the Arduino Leonardo.
const DEVICE_DESCRIPTOR: [u8; 18] = [
    18,   // bLength
    0x01, // bDescriptorType: device
    0x00,
    0x02, // bcdUSB 2.00
    0xEF,
    0x02,
    0x01,                   // bDeviceClass/SubClass/Protocol: misc + IAD
    EP_FIFO_SIZE as u8,     // bMaxPacketSize0
    (USB_VID & 0xFF) as u8, // idVendor (LE)
    (USB_VID >> 8) as u8,
    (USB_PID & 0xFF) as u8, // idProduct (LE)
    (USB_PID >> 8) as u8,
    0x00,
    0x01, // bcdDevice 1.00
    0x01, // iManufacturer
    0x02, // iProduct
    0x00, // iSerialNumber: none
    0x01, // bNumConfigurations
];

/// Configuration descriptor with IAD, CDC communication interface (header,
/// call management, abstract control management and union functional
/// descriptors plus the notification endpoint) and CDC data interface (bulk
/// OUT/IN). Total length: 75 bytes.
const CONFIG_DESCRIPTOR: [u8; 75] = [
    9, 0x02, 75, 0, 2, 1, 0, 0x80, 50, // configuration: bus powered, 100 mA
    8, 0x0B, 0, 2, 0x02, 0x02, 0, 0, // IAD: interfaces 0-1, CDC ACM
    9, 0x04, 0, 0, 1, 0x02, 0x02, 0, 0, // communication interface
    5, 0x24, 0x00, 0x10, 0x01, // header functional descriptor (CDC 1.10)
    5, 0x24, 0x01, 0x01, 0x01, // call management
    4, 0x24, 0x02, 0x06, // abstract control management
    5, 0x24, 0x06, 0x00, 0x01, // union descriptor
    7, 0x05, 0x81, 0x03, 0x10, 0, 0x40, // notification endpoint: interrupt IN
    9, 0x04, 1, 0, 2, 0x0A, 0, 0, 0, // data interface
    7, 0x05, 0x02, 0x02, 0x40, 0, 0, // bulk OUT endpoint
    7, 0x05, 0x83, 0x02, 0x40, 0, 0, // bulk IN endpoint
];

const STR_MANUFACTURER: [u8; 18] = [
    18, 0x03, b's', 0, b'i', 0, b'n', 0, b'o', 0, b'd', 0, b'u', 0, b'd', 0, b'e', 0,
];

const STR_PRODUCT: [u8; 32] = [
    32, 0x03, b's', 0, b'i', 0, b'n', 0, b'o', 0, b'd', 0, b'u', 0, b'd', 0, b'e', 0, b'-', 0,
    b's', 0, b'e', 0, b'r', 0, b'i', 0, b'a', 0, b'l', 0,
];

pub struct Cdc {
    usb: pac::USB_DEVICE,
    #[allow(dead_code)]
    pll: pac::PLL,
    configured: bool,
    /// Line coding as last set by the host (the baud rate is ignored).
    line_coding: [u8; 7],
    #[allow(dead_code)]
    line_state: u8,
    tx_buf: [u8; EP_FIFO_SIZE],
    tx_len: usize,
}

impl Cdc {
    pub fn new(usb: pac::USB_DEVICE, pll: pac::PLL) -> Self {
        // Power the USB regulator, then derive the 48 MHz USB clock from the
        // 16 MHz crystal: PLL input divider set for 16 MHz (Arduino
        // USBCore.cpp, USB_ClockEnable, "ATmega32U4" branch).
        usb.uhwcon().modify(|_, w| w.uvrege().set_bit());
        usb.usbcon().modify(|_, w| w.usbe().set_bit());
        usb.usbcon().modify(|_, w| w.frzclk().set_bit());
        pll.pllcsr().modify(|_, w| w.pindiv().set_bit());
        pll.pllcsr().modify(|_, w| w.plle().set_bit());

        let mut spins = WAIT_LIMIT;
        while !pll.pllcsr().read().plock().bit_is_set() {
            spins -= 1;
            if spins == 0 {
                panic!("USB PLL failed to lock");
            }
        }

        // Start the USB clock and enable the D+ pull-up (attach).
        usb.usbcon().modify(|_, w| w.frzclk().clear_bit());
        usb.usbcon().modify(|_, w| w.otgpade().set_bit());

        // Full speed with the attach resistor enabled (Arduino clears
        // RSTCPU/LSM/RMWKUP/DETACH in UDCON).
        usb.udcon().modify(|_, w| w.rstcpu().clear_bit());
        usb.udcon().modify(|_, w| w.lsm().clear_bit());
        usb.udcon().modify(|_, w| w.rmwkup().clear_bit());
        usb.udcon().modify(|_, w| w.detach().clear_bit());

        let cdc = Self {
            usb,
            pll,
            configured: false,
            // 9600 baud, 8N1; the host overwrites this on open.
            line_coding: [0x80, 0x25, 0x00, 0x00, 0x00, 0x00, 0x00],
            line_state: 0,
            tx_buf: [0; EP_FIFO_SIZE],
            tx_len: 0,
        };
        cdc.configure_endpoint(EP_CONTROL, UECFG0_CONTROL, UECFG1_EP0_64);
        cdc
    }

    /// Read one byte sent by the host. Services endpoint 0 and flushes
    /// pending output first; returns `WouldBlock` when no data is pending.
    pub fn read_byte(&mut self) -> nb::Result<u8, Infallible> {
        self.poll();

        if !self.configured {
            return Err(Error::WouldBlock);
        }

        self.select_ep(EP_BULK_OUT);
        if self.uebclx() > 0 {
            let byte = self.uedatx_read();
            if self.uebclx() == 0 {
                // Packet fully read: release the endpoint so the next one
                // can arrive (Arduino USBCore.cpp, ReleaseRX).
                self.ueintx_write(UEINTX_RELEASE_RX);
            }
            Ok(byte)
        } else {
            Err(Error::WouldBlock)
        }
    }

    /// Stage one byte for the host. Returns `WouldBlock` when the endpoint
    /// FIFO and the staging buffer are both full.
    pub fn write_byte(&mut self, byte: u8) -> nb::Result<(), Infallible> {
        if !self.configured {
            return Err(Error::WouldBlock);
        }

        if self.tx_len >= EP_FIFO_SIZE {
            self.push_tx();
            if self.tx_len >= EP_FIFO_SIZE {
                return Err(Error::WouldBlock);
            }
        }

        self.tx_buf[self.tx_len] = byte;
        self.tx_len += 1;
        if self.tx_len == EP_FIFO_SIZE {
            self.push_tx();
        }
        Ok(())
    }

    /// Service endpoint 0 events and flush partially staged output. Called
    /// whenever the main loop would otherwise wait for host data.
    fn poll(&mut self) {
        // A bus reset invalidates the device address and the endpoint setup;
        // re-initialise endpoint 0 and forget the configuration so the next
        // enumeration starts clean (Arduino USBCore.cpp clears EORSTI and
        // re-inits EP0 there).
        if self.usb.udint().read().eorsti().bit_is_set() {
            self.usb.udint().modify(|_, w| w.eorsti().clear_bit());
            self.configure_endpoint(EP_CONTROL, UECFG0_CONTROL, UECFG1_EP0_64);
            self.configured = false;
            self.tx_len = 0;
        }

        self.select_ep(EP_CONTROL);
        if self.ueintx_read() & UEINTX_RXSTPI != 0 {
            self.handle_setup();
        }
        // Flush a partially filled response so the host sees it without
        // waiting for 64 more bytes.
        if self.tx_len > 0 {
            self.push_tx();
        }
    }

    fn handle_setup(&mut self) {
        // Read the 8-byte SETUP packet, then clear the SETUP-related flags
        // (this also discards any stale IN packet, Arduino USBCore.cpp).
        let mut setup = [0u8; 8];
        for byte in setup.iter_mut() {
            *byte = self.uedatx_read();
        }
        self.ueintx_write(UEINTX_CLEAR_SETUP);

        let request_type = setup[0];
        let request = setup[1];
        let value = u16::from_le_bytes([setup[2], setup[3]]);
        let index = u16::from_le_bytes([setup[4], setup[5]]);
        let length = u16::from_le_bytes([setup[6], setup[7]]);

        let request_kind = request_type & REQUEST_TYPE_MASK;
        let recipient = request_type & REQUEST_RECIPIENT_MASK;

        if request_kind == REQUEST_STANDARD && recipient == REQUEST_DEVICE {
            self.handle_standard_request(request, value, length);
        } else if request_kind == REQUEST_CLASS && recipient == REQUEST_INTERFACE {
            self.handle_class_request(index, request, value, length);
        } else {
            self.stall();
        }
    }

    fn handle_standard_request(&mut self, request: u8, value: u16, length: u16) {
        match request {
            GET_STATUS => {
                // Bus powered, no remote wakeup.
                self.send_control(&[0x00, 0x00], length);
            }
            CLEAR_FEATURE | SET_FEATURE => {
                // Remote wakeup feature: accepted and ignored.
                self.status_in();
            }
            SET_ADDRESS => {
                // Wait for the UDC to be ready, adopt the new address, then
                // release the zero-length IN status packet (Arduino
                // USBCore.cpp: ClearIN, WaitIN, UDADDR write, final ClearIN).
                self.ueintx_write(UEINTX_CLEAR_IN);
                if !self.wait_ueintx(UEINTX_TXINI) {
                    self.stall();
                    return;
                }
                self.usb
                    .udaddr()
                    .write(|w| unsafe { w.bits((value & 0x7F) as u8 | UDADDR_ADDEN) });
                self.ueintx_write(UEINTX_CLEAR_IN);
            }
            GET_DESCRIPTOR => match value >> 8 {
                DESC_DEVICE => self.send_control(&DEVICE_DESCRIPTOR, length),
                DESC_CONFIGURATION => self.send_control(&CONFIG_DESCRIPTOR, length),
                DESC_STRING => match value & 0xFF {
                    1 => self.send_control(&STR_MANUFACTURER, length),
                    2 => self.send_control(&STR_PRODUCT, length),
                    _ => self.stall(),
                },
                _ => self.stall(),
            },
            SET_DESCRIPTOR => self.stall(),
            GET_CONFIGURATION => self.send_control(&[self.configured as u8], length),
            SET_CONFIGURATION => match value {
                // Value 0 deselects the configuration.
                0 => {
                    self.configured = false;
                    self.status_in();
                }
                // One configuration exists (bConfigurationValue == 1);
                // selecting it enables the bulk endpoints the link uses.
                1 => {
                    self.configure_data_endpoints();
                    self.configured = true;
                    self.status_in();
                }
                _ => self.stall(),
            },
            GET_INTERFACE => self.send_control(&[0], length),
            SET_INTERFACE => self.status_in(),
            _ => self.stall(),
        }
    }

    fn handle_class_request(&mut self, index: u16, request: u8, value: u16, length: u16) {
        // Only interface 0 (the communication interface) is implemented.
        if index != 0 {
            self.stall();
            return;
        }

        match request {
            CDC_GET_LINE_CODING => {
                // Copy first: send_control needs &mut self while line_coding
                // would otherwise be borrowed immutably.
                let coding = self.line_coding;
                self.send_control(&coding, length);
            }
            CDC_SET_LINE_CODING => {
                let mut coding = [0u8; 7];
                if self.recv_control(&mut coding, (length as usize).min(7)) {
                    self.line_coding = coding;
                    self.status_in();
                } else {
                    self.stall();
                }
            }
            CDC_SET_CONTROL_LINE_STATE => {
                self.line_state = value as u8;
                self.status_in();
            }
            CDC_SEND_BREAK => self.status_in(),
            _ => self.stall(),
        }
    }

    /// Device-to-host data stage, clipped to `length`. The status stage (the
    /// host's zero-length OUT packet) is left to the UDC: Arduino's
    /// USBCore.cpp never waits for it either, and the next SETUP's
    /// `UEINTX_CLEAR_SETUP` clears any flag it leaves behind.
    fn send_control(&mut self, data: &[u8], length: u16) {
        let len = (length as usize).min(data.len());

        if !self.wait_ueintx(UEINTX_TXINI) {
            self.stall();
            return;
        }

        let mut sent = 0;
        while sent < len {
            self.uedatx_write(data[sent]);
            sent += 1;
            if sent % EP_FIFO_SIZE == 0 {
                // FIFO full: release the packet and wait for the UDC to be
                // ready for the next one.
                self.ueintx_write(UEINTX_CLEAR_IN);
                if !self.wait_ueintx(UEINTX_TXINI) {
                    self.stall();
                    return;
                }
            }
        }
        // End the data stage: the trailing short packet, or — when the data
        // ended on a packet boundary but `length` asked for more — a
        // zero-length packet (releasing an empty IN FIFO sends one, which is
        // what Arduino's USBCore.cpp relies on for its ZLP).
        // TODO(KI-4): a ZLP is also required when the sent count is an exact
        // multiple of the endpoint size with `len == length`; the
        // `len < length` gate below misses that case. Unreachable for today's
        // descriptor sizes (none is a multiple of 64); fix if a request ever
        // transfers one. See docs/known-issues.md.
        if sent % EP_FIFO_SIZE != 0 {
            self.ueintx_write(UEINTX_CLEAR_IN);
        } else if len < length as usize && self.wait_ueintx(UEINTX_TXINI) {
            self.ueintx_write(UEINTX_CLEAR_IN);
        }
    }

    /// Host-to-device data stage.
    fn recv_control(&mut self, dst: &mut [u8], len: usize) -> bool {
        for byte in dst.iter_mut().take(len) {
            if !self.wait_ueintx(UEINTX_RXOUTI) {
                return false;
            }
            *byte = self.uedatx_read();
            if self.uebclx() == 0 {
                self.ueintx_write(UEINTX_CLEAR_OUT);
            }
        }
        true
    }

    /// Host-to-device status stage: send a zero-length IN packet.
    fn status_in(&mut self) {
        self.ueintx_write(UEINTX_CLEAR_IN);
    }

    /// Move staged TX bytes into the bulk IN endpoint FIFO, releasing full
    /// packets and (once the staging buffer is drained) a final short packet.
    fn push_tx(&mut self) {
        self.select_ep(EP_BULK_IN);
        while self.tx_len > 0 {
            if self.ueintx_read() & UEINTX_RWAL == 0 || self.uebclx() >= EP_FIFO_SIZE as u8 {
                break;
            }
            let space = EP_FIFO_SIZE - self.uebclx() as usize;
            let n = space.min(self.tx_len);
            for i in 0..n {
                self.uedatx_write(self.tx_buf[i]);
            }
            self.tx_buf.copy_within(n..self.tx_len, 0);
            self.tx_len -= n;
            if self.uebclx() >= EP_FIFO_SIZE as u8 {
                self.ueintx_write(UEINTX_RELEASE_TX);
            }
        }
        if self.tx_len == 0 && self.uebclx() > 0 {
            // Short packet: end of the current response.
            self.ueintx_write(UEINTX_RELEASE_TX);
        }
    }

    fn configure_data_endpoints(&self) {
        self.configure_endpoint(EP_ACM, UECFG0_INTERRUPT_IN, UECFG1_EP_16);
        self.configure_endpoint(EP_BULK_OUT, UECFG0_BULK_OUT, UECFG1_EP_64);
        self.configure_endpoint(EP_BULK_IN, UECFG0_BULK_IN, UECFG1_EP_64);
    }

    fn configure_endpoint(&self, ep: u8, uecfg0: u8, uecfg1: u8) {
        self.select_ep(ep);
        self.usb.ueconx().write(|w| w.epen().set_bit());
        self.usb.uecfg0x().write(|w| unsafe { w.bits(uecfg0) });
        self.usb.uecfg1x().write(|w| unsafe { w.bits(uecfg1) });
    }

    fn stall(&self) {
        self.select_ep(EP_CONTROL);
        self.usb
            .ueconx()
            .write(|w| w.epen().set_bit().stallrq().set_bit());
    }

    fn wait_ueintx(&self, mask: u8) -> bool {
        let mut spins = WAIT_LIMIT;
        while self.ueintx_read() & mask == 0 {
            spins -= 1;
            if spins == 0 {
                return false;
            }
        }
        true
    }

    fn select_ep(&self, ep: u8) {
        self.usb.uenum().write(|w| w.set(ep));
    }

    fn ueintx_read(&self) -> u8 {
        self.usb.ueintx().read().bits()
    }

    fn ueintx_write(&self, bits: u8) {
        // UEINTX is write-zero-to-clear; the caller passes a combined mask.
        self.usb.ueintx().write(|w| unsafe { w.bits(bits) });
    }

    fn uebclx(&self) -> u8 {
        self.usb.uebclx().read().bits()
    }

    fn uedatx_read(&self) -> u8 {
        self.usb.uedatx().read().bits()
    }

    fn uedatx_write(&self, byte: u8) {
        self.usb.uedatx().write(|w| w.set(byte));
    }
}
