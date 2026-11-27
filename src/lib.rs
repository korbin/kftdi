pub mod mpsse;
use core::time::Duration;
use std::sync::Arc;
use tokio::sync::Mutex;

use anyhow::Result;

pub enum Error {}

pub struct MpsseInterface {}
pub struct UartInterface {}

#[derive(Debug, Copy, Clone, Eq, PartialEq)]
#[repr(u8)]
pub enum FlowControl {
    None,
    RtsCts,
    DtrDsr,
    XonXoff,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bitmode {
    Reset = 0x00,
    Bitbang = 0x01,
    Mpsse = 0x02,
    Syncbb = 0x04,
    Mcu = 0x08,
    Opto = 0x10,
    Cbus = 0x20,
    Syncff = 0x40,
    Ft1284 = 0x80,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum ControlRequest {
    Reset = 0x00,
    SetModemControl = 0x01,
    SetFlowControl = 0x02,
    SetBaudrate = 0x03,
    SetData = 0x04,
    GetStatus = 0x05,
    SetEventChar = 0x06,
    SetErrorChar = 0x07,
    SetLatencyTimer = 0x09,
    GetLatencyTimer = 0x0a,
    SetBitmode = 0x0b,
    ReadPins = 0x0c,
    ReadEeprom = 0x90,
    WriteEeprom = 0x91,
    EraseEeprom = 0x92,
}

#[derive(Clone, Copy, Debug)]
pub enum InterfaceType {
    Mpsse,
    Uart,
}

#[derive(Clone, Debug)]
pub struct InterfaceInfo {
    pub dev: nusb::DeviceInfo,
    pub device_type: DeviceType,
    pub num: u8,
    pub kind: InterfaceType,
}

#[derive(Clone)]
pub struct Interface {
    pub read_buffer: Arc<Mutex<(Vec<u8>, usize)>>,
    pub dev: nusb::Device,
    pub dev_info: nusb::DeviceInfo,
    pub device_type: DeviceType,
    pub num: u8,
    pub max_packet_size: usize,
    interface: nusb::Interface,
    ep_in: Arc<Mutex<nusb::Endpoint<Bulk, In>>>,
    ep_out: Arc<Mutex<nusb::Endpoint<Bulk, Out>>>,
    /// Completed IN buffer, resubmitted by the next read.
    in_spare: Arc<std::sync::Mutex<Option<Buffer>>>,
}

impl core::fmt::Debug for Interface {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Interface")
            .field("dev", &self.dev_info)
            .field("num", &self.num)
            .finish()
    }
}

use nusb::transfer::*;

impl Interface {
    pub async fn with_serial_number(sn: &str, port: u8) -> Result<Self> {
        let mut int = list_interfaces()
            .await?
            .find(|i| i.num == port && i.dev.serial_number().map_or(false, |_sn| _sn == sn))
            .ok_or_else(|| anyhow::Error::msg(format!("device {sn} interface {port} not found")))?;

        int.open().await
    }

    pub fn set_flow_control(&self, _flow_control: FlowControl) -> Result<()> {
        Ok(())
    }

    /// FTDI's baud-rate divisor on the 3 MHz base clock (valid for every part, the H types included): round(24e6 /
    /// baud) in eighths, the integer part in bits 13..0 and FTDI's 3-bit fraction code above it, split over wValue and
    /// the high byte of wIndex (the low byte names the interface on multi-channel parts).
    pub async fn set_baudrate(&self, baudrate: u32) -> Result<()> {
        const FRAC: [u32; 8] = [0, 3, 2, 4, 1, 5, 6, 7];
        let eighths = ((24_000_000u64 * 2 / baudrate as u64 + 1) / 2) as u32;
        let encoded: u32 = match eighths {
            8 => 0,
            12 => 1,
            e => (e >> 3) | (FRAC[(e & 7) as usize] << 14),
        };
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::SetBaudrate as u8,
            value: (encoded & 0xffff) as u16,
            index: (((encoded >> 16) as u16) << 8) | (self.num as u16 + 1),
            data: &[],
        };
        self.interface.control_out(pkt, core::time::Duration::from_millis(100)).await?;
        Ok(())
    }

    /// Plain UART on this channel: 8 data bits, no parity, one stop bit, no flow control, the given baud rate, a
    /// 2 ms latency timer, buffers purged.
    pub async fn uart_mode(&self, baudrate: u32) -> Result<()> {
        self.reset().await?;
        self.set_bitmode(0, Bitmode::Reset).await?;
        self.set_baudrate(baudrate).await?;
        for (request, value) in [(ControlRequest::SetData, 0x0008u16), (ControlRequest::SetFlowControl, 0u16)] {
            let pkt = ControlOut {
                control_type: ControlType::Vendor,
                recipient: Recipient::Device,
                request: request as u8,
                value,
                index: self.num as u16 + 1,
                data: &[],
            };
            self.interface.control_out(pkt, core::time::Duration::from_millis(100)).await?;
        }
        self.set_latency_timer(core::time::Duration::from_millis(2)).await?;
        self.purge_all().await?;
        Ok(())
    }

    /// Whatever has arrived within `timeout`, at most `len` bytes, FTDI's two status bytes per packet stripped;
    /// the rest of a packet is kept for the next read.
    pub async fn read_available(&self, len: usize, timeout: core::time::Duration) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(len);
        let mut oldbuf = self.read_buffer.lock().await;
        if oldbuf.1 < oldbuf.0.len() {
            let take = (oldbuf.0.len() - oldbuf.1).min(len);
            out.extend_from_slice(&oldbuf.0[oldbuf.1..oldbuf.1 + take]);
            oldbuf.1 += take;
            if out.len() >= len {
                return Ok(out);
            }
        }
        let mut ep_in = self.ep_in.lock().await;
        let buffer = ep_in.allocate(self.max_packet_size);
        ep_in.submit(buffer);
        let completion = match tokio::time::timeout(timeout, ep_in.next_complete()).await {
            Ok(c) => c,
            Err(_) => {
                ep_in.cancel_all();
                ep_in.next_complete().await
            }
        };
        for chunk in completion.buffer.chunks(self.max_packet_size) {
            if chunk.len() > 2 {
                let data = &chunk[2..];
                let take = data.len().min(len - out.len());
                out.extend_from_slice(&data[..take]);
                if take < data.len() {
                    oldbuf.0 = data[take..].to_vec();
                    oldbuf.1 = 0;
                }
            }
        }
        Ok(out)
    }

    pub async fn latency_timer(&self) -> Result<core::time::Duration> {
        let pkt = ControlIn {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::GetLatencyTimer as u8,
            value: 0,
            index: self.num as u16 + 1,
            length: 1,
        };

        let res = self
            .interface
            .control_in(pkt, core::time::Duration::from_millis(100))
            .await?;
        let res = core::time::Duration::from_millis(res[0] as u64);

        Ok(res)
    }

    pub async fn set_latency_timer(&self, timer: core::time::Duration) -> Result<()> {
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::SetLatencyTimer as u8,
            value: timer.as_millis() as u16,
            index: self.num as u16 + 1,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn reset(&self) -> Result<()> {
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::Reset as u8,
            value: 0,
            index: self.num as u16 + 1,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn purge_rx(&self) -> Result<()> {
        let index = self.num as u16 + 1;
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::Reset as u8,
            value: 1,
            index,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        let mut ep_in = self.ep_in.lock().await;

        let buffer = ep_in.allocate(self.max_packet_size);
        ep_in.submit(buffer);
        ep_in.next_complete().await.status?;

        Ok(())
    }

    pub async fn purge_tx(&self) -> Result<()> {
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::Reset as u8,
            value: 2,
            index: self.num as u16 + 1,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn purge_all(&self) -> Result<()> {
        self.purge_rx().await?;
        self.purge_tx().await?;

        Ok(())
    }

    pub async fn set_bitmode(&self, bitmask: u8, bitmode: Bitmode) -> Result<()> {
        let value: u16 = bitmask as u16 | ((bitmode as u16) << 8);

        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::SetBitmode as u8,
            value,
            index: self.num as u16 + 1,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn status(&self) -> Result<()> {
        let pkt = ControlIn {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::GetStatus as u8,
            value: 0,
            index: self.num as u16 + 1,
            length: 2,
        };

        let res = self
            .interface
            .control_in(pkt, core::time::Duration::from_millis(100))
            .await?;
        Ok(())
    }

    pub async fn set_dtr(&self) -> Result<()> {
        todo!();
    }

    pub async fn clear_dtr(&self) -> Result<()> {
        todo!();
    }

    pub async fn set_rts(&self) -> Result<()> {
        todo!();
    }

    pub async fn clear_rts(&self) -> Result<()> {
        todo!();
    }

    pub async fn set_event_char(&self, value: char, enable: bool) -> Result<()> {
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::SetEventChar as u8,
            value: u16::from_le_bytes([value as u8, enable as u8]),
            index: self.num as u16,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn set_error_char(&self, value: char, enable: bool) -> Result<()> {
        let pkt = ControlOut {
            control_type: ControlType::Vendor,
            recipient: Recipient::Device,
            request: ControlRequest::SetErrorChar as u8,
            value: u16::from_le_bytes([value as u8, enable as u8]),
            index: self.num as u16,
            data: &[],
        };

        self.interface
            .control_out(pkt, core::time::Duration::from_millis(100))
            .await?;

        Ok(())
    }

    pub async fn read_all(&self, mut buf: &mut [u8]) -> Result<()> {
        let mut oldbuf = self.read_buffer.lock().await;

        if !oldbuf.0[oldbuf.1..].is_empty() && !buf.is_empty() {
            let copylen = buf.len().min(oldbuf.0.len().saturating_sub(oldbuf.1));
            let oldslice = &oldbuf.0[oldbuf.1..oldbuf.1 + copylen];
            buf[..copylen].clone_from_slice(oldslice);
            oldbuf.1 += copylen;
            buf = &mut buf[copylen..];
        }

        if !buf.is_empty() {
            oldbuf.0.clear();
            oldbuf.1 = 0;
        }

        while !buf.is_empty() {
            let mut ep_in = self.ep_in.lock().await;

            let spare = self.in_spare.lock().unwrap().take();
            let buffer = match spare {
                Some(mut spare) => {
                    spare.clear();
                    spare.set_requested_len(self.max_packet_size);
                    spare
                }
                None => ep_in.allocate(self.max_packet_size),
            };

            ep_in.submit(buffer);

            let raw_res = ep_in.next_complete().await;

            for chunk in raw_res.buffer.chunks(self.max_packet_size) {
                if chunk.len() > 2 {
                    let _status = [chunk[0], chunk[1]];
                    let res = &chunk[2..];

                    let buflen = buf.len();
                    let copylen = res.len().min(buflen);
                    buf[..copylen].clone_from_slice(&res[0..copylen]);
                    buf = &mut buf[copylen..];
                    let res = &res[copylen..];

                    if buf.is_empty() && !res.is_empty() {
                        oldbuf.0.extend_from_slice(res);
                    }
                };
            }

            *self.in_spare.lock().unwrap() = Some(raw_res.buffer);
        }

        Ok(())
    }

    /// Writes `buf` and returns it for reuse.
    pub async fn write_all(&self, buf: Vec<u8>) -> Result<Vec<u8>> {
        let mut ep_out = self.ep_out.lock().await;

        ep_out.submit(buf.into());

        let done = ep_out.next_complete().await;
        done.status?;

        Ok(done.buffer.into_vec())
    }

    fn in_endpoint(&self) -> u8 {
        (((self.num + 1) * 2) - 1) | 0x80
    }

    fn out_endpoint(&self) -> u8 {
        (self.num + 1) * 2
    }
}

impl InterfaceInfo {
    pub async fn open(&mut self) -> Result<Interface> {
        let dev = self.dev.open().await?;

        let max_packet_size = dev
            .active_configuration()?
            .interface_alt_settings()
            .last()
            .unwrap()
            .endpoints()
            .last()
            .unwrap()
            .max_packet_size();

        let interface = dev.detach_and_claim_interface(self.num).await?;

        let ep_in = Arc::new(Mutex::new(
            interface.endpoint::<Bulk, In>((((self.num + 1) * 2) - 1) | 0x80)?,
        ));
        let ep_out = Arc::new(Mutex::new(
            interface.endpoint::<Bulk, Out>((self.num + 1) * 2)?,
        ));

        let interface = Interface {
            dev,
            dev_info: self.dev.clone(),
            device_type: self.device_type,
            interface,
            num: self.num,
            max_packet_size,
            read_buffer: Arc::default(),
            ep_in,
            ep_out,
            in_spare: Arc::default(),
        };

        Ok(interface)
    }
    //
}

#[derive(Clone, Copy, Debug)]
pub enum DeviceType {
    FT4232H,
    FT2232C,
    FT2232H,
    FT232H,
    // FT232H = 0x6014
}

#[derive(Clone, Debug)]
pub struct DeviceInfo {
    pub dev: nusb::DeviceInfo,
    pub device_type: DeviceType,
    pub interfaces: Vec<InterfaceInfo>,
}

pub async fn list_devices() -> Result<impl Iterator<Item = DeviceInfo>> {
    let devs = nusb::list_devices().await?;
    let devs = devs.filter(|dev| dev.vendor_id() == 0x0403);

    // Skip chips with no known interface layout.
    let devs = devs.filter_map(|dev| {
        let version = dev.device_version();

        Some(match version {
            0x800 => DeviceInfo {
                dev: dev.clone(),
                device_type: DeviceType::FT4232H,
                interfaces: dev
                    .interfaces()
                    .enumerate()
                    .filter_map(|(i, _)| match i {
                        0..=1 => Some(InterfaceInfo {
                            num: i as u8,
                            dev: dev.clone(),
                            device_type: DeviceType::FT4232H,
                            kind: InterfaceType::Mpsse,
                        }),
                        2..=3 => Some(InterfaceInfo {
                            num: i as u8,
                            dev: dev.clone(),
                            device_type: DeviceType::FT4232H,
                            kind: InterfaceType::Uart,
                        }),
                        _ => None,
                    })
                    .collect(),
            },
            0x700 | 0x900 => DeviceInfo {
                dev: dev.clone(),
                device_type: DeviceType::FT232H,
                interfaces: vec![InterfaceInfo {
                    num: 0,
                    dev: dev.clone(),
                    device_type: DeviceType::FT232H,
                    kind: InterfaceType::Mpsse,
                }],
            },
            0x600 => DeviceInfo {
                dev: dev.clone(),
                device_type: DeviceType::FT232H,
                interfaces: vec![InterfaceInfo {
                    num: 0,
                    dev: dev.clone(),
                    device_type: DeviceType::FT232H,
                    kind: InterfaceType::Uart,
                }],
            },

            _ => return None,
        })
    });

    Ok(devs)
}

pub async fn list_interfaces() -> Result<impl Iterator<Item = InterfaceInfo>> {
    let devs = list_devices().await?;
    let devs = devs.flat_map(|dev| dev.interfaces);
    Ok(devs)
}
