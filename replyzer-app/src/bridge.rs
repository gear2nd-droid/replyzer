//! Bridge: lets another program (the MCP server `replyzer-mcp`) use the device while the GUI
//! holds the serial port.
//!
//! The GUI listens on `127.0.0.1:PORT`. After accepting, it writes one line, `OK <link name>\n`
//! or `NO\n` (no device connected; the connection is then closed). After `OK` the bytes are the
//! device protocol itself: frames from the client are written to the device, and everything the
//! device sends is copied to the client (the GUI still receives it too). One client at a time; a
//! new client replaces the previous one.
//!
//! The frames the client sends are also handed to the GUI, so that it knows what the device
//! now holds (message sequences, waveform tables) and can draw the client's captures.
//!
//! A frame whose payload starts with [`UI_SYNC`] is not for the device: it carries the client's
//! settings ([`UiSync`], JSON) so that the GUI's panels show what the client set up.
//!
//! When the GUI is not connected to a device, the bridge asks it to connect (to the port chosen
//! in its toolbar) and waits up to [`CONNECT_WAIT`] before answering `NO`.

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{Ipv4Addr, Shutdown, SocketAddr, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use replyzer_protocol::frame;
use replyzer_protocol::msg::HostMsg;
use serde::{Deserialize, Serialize};

use crate::fgen::FgSettings;
use crate::link::{Link, SharedPort};
use crate::trigger_ui::TrigSlot;
use crate::txproto::TxSlot;

/// TCP port on 127.0.0.1.
pub const PORT: u16 = 47_811;

/// First payload byte of a settings frame for the GUI (not a device command type).
pub const UI_SYNC: u8 = 0x7F;

/// How long a client waits for the GUI to connect to the device.
pub const CONNECT_WAIT: Duration = Duration::from_secs(4);

/// Settings the client set up on the device, for the GUI's panels.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct UiSync {
    /// All trigger rules (replaces the GUI's; missing ones are disabled).
    pub triggers: Option<Vec<TrigSlot>>,
    /// Transmit messages by sequence slot.
    pub tx: Vec<(u8, TxSlot)>,
    /// Function generator settings by DA channel.
    pub fg: Vec<(u8, FgSettings)>,
}

/// The frame (with the delimiter) that carries `s`.
pub fn encode_ui(s: &UiSync) -> Vec<u8> {
    let mut payload = vec![UI_SYNC];
    payload.extend(serde_json::to_vec(s).unwrap_or_default());
    let mut out = vec![0u8; frame::max_encoded_len(payload.len())];
    let n = frame::encode(&payload, &mut out).unwrap_or(0);
    out.truncate(n);
    out
}

fn addr() -> SocketAddr {
    SocketAddr::from((Ipv4Addr::LOCALHOST, PORT))
}

/// Client side. `Ok(None)`: no GUI listening.
pub fn connect() -> io::Result<Option<(String, TcpStream)>> {
    let stream = match TcpStream::connect_timeout(&addr(), Duration::from_millis(300)) {
        Ok(s) => s,
        Err(e) if matches!(e.kind(), io::ErrorKind::ConnectionRefused | io::ErrorKind::TimedOut) => return Ok(None),
        Err(e) => return Err(e),
    };
    stream.set_nodelay(true)?;
    // the GUI may first connect to the device (CONNECT_WAIT)
    stream.set_read_timeout(Some(CONNECT_WAIT + Duration::from_secs(2)))?;
    // the greeting line, read byte by byte so that nothing after it is consumed
    let mut line = Vec::new();
    let mut b = [0u8; 1];
    let mut r = &stream;
    while line.len() < 256 {
        r.read_exact(&mut b)?;
        if b[0] == b'\n' {
            break;
        }
        line.push(b[0]);
    }
    let line = String::from_utf8_lossy(&line).into_owned();
    let Some(name) = line.strip_prefix("OK ") else {
        return Err(io::Error::other(crate::tr!("The Replyzer GUI is running but could not connect to the device. Choose the port in the GUI and press Connect")));
    };
    stream.set_read_timeout(Some(Duration::from_millis(100)))?;
    Ok(Some((name.to_owned(), stream)))
}

/// GUI side.
pub struct Server {
    current: Arc<Mutex<Option<SharedPort>>>,
    host_rx: Receiver<Vec<u8>>,
    ui_rx: Receiver<UiSync>,
    /// Number of the client being served (0 = none).
    client: Arc<AtomicU64>,
    /// A client waits for the GUI to connect to the device.
    want_connect: Arc<AtomicBool>,
    /// Why the server is not listening (port in use: another GUI is running).
    pub error: Option<String>,
}

/// What the client threads share with the GUI side.
#[derive(Clone)]
struct Shared {
    current: Arc<Mutex<Option<SharedPort>>>,
    client: Arc<AtomicU64>,
    want_connect: Arc<AtomicBool>,
    host_tx: Sender<Vec<u8>>,
    ui_tx: Sender<UiSync>,
}

impl Server {
    pub fn start() -> Self {
        let current: Arc<Mutex<Option<SharedPort>>> = Default::default();
        let client = Arc::new(AtomicU64::new(0));
        let want_connect = Arc::new(AtomicBool::new(false));
        let (host_tx, host_rx) = mpsc::channel();
        let (ui_tx, ui_rx) = mpsc::channel();
        let sh = Shared { current: current.clone(), client: client.clone(), want_connect: want_connect.clone(), host_tx, ui_tx };
        let error = match TcpListener::bind(addr()) {
            Ok(l) => thread::Builder::new()
                .name("bridge".into())
                .spawn(move || accept_loop(l, sh))
                .err()
                .map(|e| e.to_string()),
            Err(e) => Some(e.to_string()),
        };
        Self { current, host_rx, ui_rx, client, want_connect, error }
    }

    /// Settings the client set up since the last call.
    pub fn ui_updates(&self) -> Vec<UiSync> {
        self.ui_rx.try_iter().collect()
    }

    /// A client asked the GUI to connect to the device (cleared by this call).
    pub fn take_connect_request(&self) -> bool {
        self.want_connect.swap(false, Ordering::Relaxed)
    }

    /// Call every frame with the GUI's link. A changed or closed link ends the client.
    pub fn sync(&self, link: Option<&Link>) {
        let mut cur = self.current.lock().unwrap();
        let new = link.map(Link::shared);
        let same = match (&*cur, &new) {
            (Some(a), Some(b)) => a.same(b),
            (None, None) => true,
            _ => false,
        };
        if !same {
            if let Some(old) = cur.as_ref() {
                *old.tap.lock().unwrap() = None;
            }
            *cur = new;
        }
    }

    /// Messages the client sent to the device since the last call.
    pub fn host_messages(&self) -> Vec<HostMsg> {
        self.host_rx
            .try_iter()
            .filter_map(|mut f| {
                let n = f.len().checked_sub(1)?;
                let p = frame::decode_in_place(&mut f[..n]).ok()?;
                HostMsg::decode(p).ok()
            })
            .collect()
    }

    pub fn client_connected(&self) -> bool {
        self.client.load(Ordering::Relaxed) != 0
    }
}

fn accept_loop(l: TcpListener, sh: Shared) {
    let mut next = 0u64;
    for s in l.incoming().flatten() {
        next += 1;
        let (sh, id) = (sh.clone(), next);
        let _ = thread::Builder::new().name("bridge-client".into()).spawn(move || {
            let _ = serve(s, &sh, id);
        });
    }
}

/// The GUI's device; when it has none, asks the GUI to connect and waits for it.
fn wait_port(sh: &Shared) -> Option<SharedPort> {
    let end = Instant::now() + CONNECT_WAIT;
    loop {
        if let Some(p) = sh.current.lock().unwrap().clone() {
            return Some(p);
        }
        if Instant::now() >= end {
            sh.want_connect.store(false, Ordering::Relaxed);
            return None;
        }
        sh.want_connect.store(true, Ordering::Relaxed);
        thread::sleep(Duration::from_millis(50));
    }
}

fn serve(mut s: TcpStream, sh: &Shared, id: u64) -> io::Result<()> {
    s.set_nodelay(true)?;
    let Some(port) = wait_port(sh) else {
        s.write_all(b"NO\n")?;
        return Ok(());
    };
    let (client, host_tx) = (&sh.client, &sh.host_tx);
    s.write_all(format!("OK {}\n", port.name).as_bytes())?;
    let (tx, rx) = mpsc::channel::<Vec<u8>>();
    // replaces (and so ends) the previous client
    *port.tap.lock().unwrap() = Some((id, tx));
    client.store(id, Ordering::Relaxed);

    // device -> client; ends when the tap is cleared or replaced
    let mut out = s.try_clone()?;
    thread::Builder::new().name("bridge-tx".into()).spawn(move || {
        for b in rx {
            if out.write_all(&b).is_err() {
                break;
            }
        }
        let _ = out.shutdown(Shutdown::Both);
    })?;

    // client -> device, whole frames only (the GUI writes to the same port)
    let mut r = BufReader::new(s);
    let mut f = Vec::new();
    loop {
        f.clear();
        match r.read_until(0, &mut f) {
            Ok(0) | Err(_) => break,
            Ok(_) if f.last() != Some(&0) => break,
            Ok(_) => {
                // settings for the GUI: not sent to the device
                let mut c = f[..f.len() - 1].to_vec();
                if let Ok(p) = frame::decode_in_place(&mut c) {
                    if p.first() == Some(&UI_SYNC) {
                        if let Ok(u) = serde_json::from_slice::<UiSync>(&p[1..]) {
                            let _ = sh.ui_tx.send(u);
                        }
                        continue;
                    }
                }
                if port.write(&f).is_err() {
                    break;
                }
                let _ = host_tx.send(f.clone());
            }
        }
    }
    let mut tap = port.tap.lock().unwrap();
    if tap.as_ref().is_some_and(|(t, _)| *t == id) {
        *tap = None;
    }
    let _ = client.compare_exchange(id, 0, Ordering::Relaxed, Ordering::Relaxed);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::link::Incoming;

    /// Demo device held by the "GUI"; a client talks to it through the bridge, and the GUI still
    /// receives the device's replies and sees the client's commands.
    #[test]
    fn client_reaches_the_device_through_the_gui() {
        let server = Server::start();
        if let Some(e) = &server.error {
            eprintln!("bridge test skipped: {e} (a Replyzer GUI is running?)");
            return;
        }
        let gui_link = Link::open_demo(true);
        // no device yet: the GUI is asked to connect; it does not, so refused after the wait
        assert!(Link::open_bridge().is_err());
        assert!(!server.take_connect_request()); // cleared when the wait ended
        server.sync(Some(&gui_link));
        let mut client = Link::open_bridge().unwrap().expect("bridge listening");
        client.send(HostMsg::Hello).unwrap();
        let got = (0..20).find_map(|_| match client.recv_timeout(Duration::from_millis(100)) {
            Some(Incoming::Info(i)) => Some(i),
            _ => None,
        });
        assert!(got.is_some(), "no reply through the bridge");
        assert!(server.client_connected());
        assert!(gui_link.try_iter().any(|m| matches!(m, Incoming::Info(_))));
        assert!(matches!(server.host_messages().as_slice(), [HostMsg::Hello]));
        // settings for the GUI's panels: to the GUI only, not to the device
        let mut slot = TrigSlot::new(0);
        slot.name = "from the AI".into();
        client.send_ui(&UiSync { triggers: Some(vec![slot]), ..Default::default() }).unwrap();
        let got = (0..20).find_map(|_| {
            thread::sleep(Duration::from_millis(50));
            server.ui_updates().pop()
        });
        assert_eq!(got.and_then(|u| u.triggers).map(|t| t[0].name.clone()).as_deref(), Some("from the AI"));
        assert!(server.host_messages().is_empty());
        // the GUI disconnects: the client is closed
        server.sync(None);
        let closed = (0..20).any(|_| matches!(client.recv_timeout(Duration::from_millis(100)), Some(Incoming::Closed(_))));
        assert!(closed);
    }
}
