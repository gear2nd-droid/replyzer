//! Device connection: USB CDC serial port or the built-in demo device.
//! Both speak the same framed protocol; received frames are decoded on a worker thread.

use std::io::{self, Read, Write};
use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::thread;
use std::time::Duration;

use replyzer_protocol::frame::{self, FrameReceiver};
use replyzer_protocol::msg::{DevMsg, DeviceInfo, HostMsg, Status};
use replyzer_protocol::{ANALOG_CHANNELS, MAX_FRAME, USB_PID, USB_VID};

use crate::capture::AnalogSample;
use crate::tr;

/// Owned, decoded device message for the UI thread.
#[derive(Debug)]
pub enum Incoming {
    Info(DeviceInfo),
    Status(Status),
    Started { tick_hz: u32, analog_period: u32 },
    Stopped { tick: u64 },
    CalSaved,
    Di(Vec<(u64, u8)>),
    Analog(Vec<AnalogSample>),
    Heartbeat { tick: u64 },
    DoEvent { tick: u64, levels: u8 },
    DaEvent { tick: u64, ch: [u16; ANALOG_CHANNELS] },
    Fired { rule: u8, tick: u64 },
    Wave { tick: u64, ch: u8, on: bool },
    SeqPlayed { slot: u8, tick: u64 },
    Nack { cmd: u8, code: u8 },
    Log(String),
    Error(String),
    Closed(String),
}

impl Incoming {
    fn from_msg(m: &DevMsg) -> Self {
        match *m {
            DevMsg::HelloAck(i) => Incoming::Info(i),
            DevMsg::Status(s) => Incoming::Status(s),
            DevMsg::CaptureStarted { tick_hz, analog_period_ticks } => {
                Incoming::Started { tick_hz, analog_period: analog_period_ticks }
            }
            DevMsg::CaptureStopped { tick } => Incoming::Stopped { tick },
            DevMsg::CalSaved => Incoming::CalSaved,
            DevMsg::DiBlock { .. } => Incoming::Di(m.di_records().collect()),
            DevMsg::AnalogBlock { .. } => Incoming::Analog(m.analog_samples().collect()),
            DevMsg::Heartbeat { tick, .. } => Incoming::Heartbeat { tick },
            DevMsg::DoEvent { tick, levels } => Incoming::DoEvent { tick, levels },
            DevMsg::DaEvent { tick, ch } => Incoming::DaEvent { tick, ch },
            DevMsg::TriggerFired { rule, tick } => Incoming::Fired { rule, tick },
            DevMsg::WaveEvent { tick, ch, on } => Incoming::Wave { tick, ch, on },
            DevMsg::SeqPlayed { slot, tick } => Incoming::SeqPlayed { slot, tick },
            DevMsg::Nack { cmd, code } => Incoming::Nack { cmd, code },
            DevMsg::Log(t) => Incoming::Log(String::from_utf8_lossy(t).into_owned()),
        }
    }
}

/// Copy of the raw bytes from the device, for a client of the GUI's bridge (see `bridge`).
/// The number tells which client the sender belongs to.
pub type Tap = Arc<Mutex<Option<(u64, Sender<Vec<u8>>)>>>;

/// Decodes a byte stream from the device into [`Incoming`] messages.
pub struct Pump {
    rx: Box<FrameReceiver<{ MAX_FRAME + 16 }>>,
    out: Sender<Incoming>,
    tap: Tap,
}

impl Pump {
    pub fn new(out: Sender<Incoming>) -> Self {
        Self::with_tap(out, Tap::default())
    }

    pub fn with_tap(out: Sender<Incoming>, tap: Tap) -> Self {
        Self { rx: Box::new(FrameReceiver::new()), out, tap }
    }

    pub fn feed(&mut self, bytes: &[u8]) {
        if let Some((_, t)) = self.tap.lock().unwrap().as_ref() {
            let _ = t.send(bytes.to_vec());
        }
        let out = &self.out;
        self.rx.feed(bytes, |r| {
            let m = match r.and_then(DevMsg::decode) {
                Ok(m) => Incoming::from_msg(&m),
                Err(e) => Incoming::Error(tr!("Bad frame received: {e}", e = format!("{:?}", e))),
            };
            let _ = out.send(m);
        });
    }
}

pub fn encode_host(msg: &HostMsg) -> Vec<u8> {
    let mut payload = [0u8; 256];
    let n = msg.encode(&mut payload).expect("host message fits");
    let mut out = vec![0u8; frame::max_encoded_len(n)];
    let len = frame::encode(&payload[..n], &mut out).expect("frame fits");
    out.truncate(len);
    out
}

type Writer = Box<dyn FnMut(&[u8]) -> io::Result<()> + Send>;

pub struct Link {
    pub name: String,
    writer: Arc<Mutex<Writer>>,
    rx: Receiver<Incoming>,
    stop: Arc<AtomicBool>,
    tap: Tap,
    /// Through the GUI (`open_bridge`): settings can be shown in the GUI (`send_ui`).
    bridged: bool,
}

/// The device side of a [`Link`], shared with the bridge thread: write whole frames to the
/// device and receive a copy of what it sends.
#[derive(Clone)]
pub struct SharedPort {
    pub name: String,
    writer: Arc<Mutex<Writer>>,
    pub tap: Tap,
}

impl SharedPort {
    pub fn write(&self, frame: &[u8]) -> io::Result<()> {
        (self.writer.lock().unwrap())(frame)
    }

    pub fn same(&self, other: &SharedPort) -> bool {
        Arc::ptr_eq(&self.writer, &other.writer)
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

#[derive(Debug, Clone)]
pub struct PortEntry {
    pub name: String,
    pub label: String,
    pub is_shrike: bool,
}

pub fn list_ports() -> Vec<PortEntry> {
    let mut v: Vec<PortEntry> = serialport::available_ports()
        .unwrap_or_default()
        .into_iter()
        .map(|p| {
            let (label, is_shrike) = match &p.port_type {
                serialport::SerialPortType::UsbPort(u) => {
                    let shrike = u.vid == USB_VID && u.pid == USB_PID;
                    let prod = u.product.clone().unwrap_or_default();
                    (format!("{} ({prod} {:04X}:{:04X})", p.port_name, u.vid, u.pid), shrike)
                }
                _ => (p.port_name.clone(), false),
            };
            PortEntry { name: p.port_name, label, is_shrike }
        })
        .collect();
    v.sort_by_key(|p| !p.is_shrike);
    v
}

impl Link {
    pub fn open_serial(port: &str) -> io::Result<Link> {
        let mut sp = serialport::new(port, 115_200)
            .timeout(Duration::from_millis(20))
            .open()
            .map_err(io::Error::other)?;
        let _ = sp.write_data_terminal_ready(true);
        let mut reader = sp.try_clone().map_err(io::Error::other)?;
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let stop2 = stop.clone();
        let tap = Tap::default();
        let tap2 = tap.clone();
        thread::Builder::new().name("serial-rx".into()).spawn(move || {
            let mut pump = Pump::with_tap(tx.clone(), tap2);
            let mut buf = vec![0u8; 16 * 1024];
            while !stop2.load(Ordering::Relaxed) {
                match reader.read(&mut buf) {
                    Ok(0) => {}
                    Ok(n) => pump.feed(&buf[..n]),
                    Err(e) if e.kind() == io::ErrorKind::TimedOut => {}
                    Err(e) => {
                        let _ = tx.send(Incoming::Closed(e.to_string()));
                        break;
                    }
                }
            }
        })?;
        Ok(Link::new(port.to_owned(), Box::new(move |b| sp.write_all(b)), rx, stop, tap))
    }

    fn new(name: String, writer: Writer, rx: Receiver<Incoming>, stop: Arc<AtomicBool>, tap: Tap) -> Link {
        Link { name, writer: Arc::new(Mutex::new(writer)), rx, stop, tap, bridged: false }
    }

    pub fn is_bridged(&self) -> bool {
        self.bridged
    }

    /// Shows settings in the GUI's panels (through the GUI only; otherwise nothing is sent).
    pub fn send_ui(&mut self, s: &crate::bridge::UiSync) -> io::Result<()> {
        if !self.bridged {
            return Ok(());
        }
        let bytes = crate::bridge::encode_ui(s);
        (self.writer.lock().unwrap())(&bytes)
    }

    /// `loopback`: DO0..7 wired to DI0..7 instead of the canned DI pattern.
    pub fn open_demo(loopback: bool) -> Link {
        let (tx, rx) = mpsc::channel();
        let (cmd_tx, cmd_rx) = mpsc::channel::<(std::time::Instant, Vec<u8>)>();
        let stop = Arc::new(AtomicBool::new(false));
        let stop2 = stop.clone();
        let tap = Tap::default();
        let pump = Pump::with_tap(tx, tap.clone());
        thread::Builder::new()
            .name("demo-device".into())
            .spawn(move || crate::demo::run(cmd_rx, pump, stop2, loopback))
            .expect("spawn demo");
        let writer: Writer = Box::new(move |b| {
            cmd_tx.send((std::time::Instant::now(), b.to_vec())).map_err(|_| io::Error::from(io::ErrorKind::BrokenPipe))
        });
        Link::new(tr!("Demo").into(), writer, rx, stop, tap)
    }

    /// Connects to the device through a running GUI (see `bridge`). `Ok(None)` when no GUI is
    /// running; an error when the GUI runs but is not connected to a device.
    pub fn open_bridge() -> io::Result<Option<Link>> {
        let Some((name, stream)) = crate::bridge::connect()? else { return Ok(None) };
        let mut reader = stream.try_clone()?;
        let mut out = stream;
        let (tx, rx) = mpsc::channel();
        let stop = Arc::new(AtomicBool::new(false));
        let stop2 = stop.clone();
        let shut = reader.try_clone()?;
        thread::Builder::new().name("bridge-rx".into()).spawn(move || {
            let mut pump = Pump::new(tx.clone());
            let mut buf = vec![0u8; 16 * 1024];
            while !stop2.load(Ordering::Relaxed) {
                match reader.read(&mut buf) {
                    Ok(0) => {
                        let _ = tx.send(Incoming::Closed(tr!("The GUI closed the connection").into()));
                        break;
                    }
                    Ok(n) => pump.feed(&buf[..n]),
                    Err(e) if matches!(e.kind(), io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock) => {}
                    Err(e) => {
                        let _ = tx.send(Incoming::Closed(e.to_string()));
                        break;
                    }
                }
            }
            let _ = shut.shutdown(std::net::Shutdown::Both);
        })?;
        let writer: Writer = Box::new(move |b| out.write_all(b));
        let mut l = Link::new(tr!("{name} (through the Replyzer GUI)", name = name), writer, rx, stop, Tap::default());
        l.bridged = true;
        Ok(Some(l))
    }

    /// The device side of this link, for the bridge.
    pub fn shared(&self) -> SharedPort {
        SharedPort { name: self.name.clone(), writer: self.writer.clone(), tap: self.tap.clone() }
    }

    pub fn send(&mut self, msg: HostMsg) -> io::Result<()> {
        let bytes = encode_host(&msg);
        (self.writer.lock().unwrap())(&bytes)
    }

    pub fn try_iter(&self) -> impl Iterator<Item = Incoming> + '_ {
        self.rx.try_iter()
    }

    /// Blocking receive (CLI). `None` on timeout or when the link closed.
    pub fn recv_timeout(&self, d: Duration) -> Option<Incoming> {
        self.rx.recv_timeout(d).ok()
    }
}
