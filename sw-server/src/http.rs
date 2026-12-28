//! `server.httpGet` of the addons (1.15.27): a GET to `127.0.0.1` on a port,
//! made on a thread of its own, its answer handed to every addon's
//! `httpReply(port, request, reply)`.
//!
//! * `sub_1404C14E0` (the Lua function, which names itself "httpSend") ->
//!   host vt+560 `sub_1405B0600` -> `sub_1404A37E0`: a task
//!   (`mm_http_manager_task`, `sub_140192FA0`) with the host `127.0.0.1`,
//!   the request, the port and a timeout of 5000 ms (`sub_1400E1EC0`),
//!   appended to the game's waiting ring (`game+440`).
//! * Each tick, after every addon's `onTick` (`sub_1404A3530`, called just
//!   before the vehicle setters' records): while fewer than 10 are under
//!   way, the first one waiting is handed to the "http" thread
//!   (`sub_1400D0050(+168, "http")`: one thread, which runs its tasks one
//!   after another, `sub_1400D0490`); then every task under way whose run
//!   is over and whose result is set (`+224` not 0) is handed to host
//!   vt+568 `sub_1405B19F0`: `httpReply(port, request, reply)` for every
//!   addon in the ring (`sub_1404C4820`), and taken out. A task whose run
//!   ended with no result stays under way for good (a slot lost).
//! * The task's run (`sub_1400E1C50`) is happyhttp's `Connection`:
//!   `GET <request> HTTP/1.1` with the headers `Host: 127.0.0.1`,
//!   `Accept-Encoding: identity`, `Connection: close`, `Content-type:
//!   application/x-www-form-urlencoded`, `Accept: text/plain`; then a pump
//!   (`sub_1400E0EB0`: a select of no wait, a `recv` of up to 2048 bytes)
//!   every 10 ms while the response is not over; the body's bytes make the
//!   reply (`sub_1400E1BA0`), its end sets the result 1 (`sub_1400E1C40`),
//!   and past 5000 ms from the run's start with no result the reply is
//!   "timeout" (result 2). A happyhttp error (`Wobbly`, "connect():
//!   Connection refused" and the like, `sub_1400DFFE0` + `sub_1400E0040`)
//!   is the reply in its place [I: the catch of `sub_1400E1C50` is not in
//!   the decompile; scripts test their replies against those
//!   texts].

use std::collections::VecDeque;
use std::io::{ErrorKind, Read, Write};
use std::sync::mpsc::{channel, Sender};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

/// Tasks under way at most (`sub_1404A3530`: `< 0xA`).
pub const MOST_UNDER_WAY: usize = 10;
/// The task's timeout (`sub_1404A37E0` hands 5000 to `sub_1400E1EC0`).
pub const TIMEOUT_MS: u128 = 5000;

/// What a run left: whether it is over (the thread task's `+8`), the
/// result (`+224`: 0 none, 1 the response's end, 2 timeout or error) and
/// the reply (`+232`).
#[derive(Debug, Default)]
struct Outcome {
    over: bool,
    result: u32,
    reply: Vec<u8>,
}

/// One request.
#[derive(Debug)]
pub struct Task {
    /// As the script gave it (`(int)` of its number), told back as such.
    pub port: u32,
    pub request: Vec<u8>,
    outcome: Arc<Mutex<Outcome>>,
}

/// The game's requests (`game+440`): those waiting and those under way.
#[derive(Default)]
pub struct Requests {
    waiting: VecDeque<Task>,
    under_way: Vec<Task>,
}

/// Has the "http" thread do something after what it was given before. There
/// is one in the whole program (`+168` of the platform's one object,
/// v1.15.33 0x140151DC0): the addons' requests (0x1404F78D0) and the
/// microprocessors' (0x14024CD20) wait for each other.
fn on_thread(job: impl FnOnce() + Send + 'static) {
    static THREAD: OnceLock<Sender<Box<dyn FnOnce() + Send>>> = OnceLock::new();
    let thread = THREAD.get_or_init(|| {
        let (tx, rx) = channel::<Box<dyn FnOnce() + Send>>();
        let run = move || rx.into_iter().for_each(|job| job());
        std::thread::Builder::new().name("http".into()).spawn(run).expect("the http thread starts");
        tx
    });
    let _ = thread.send(Box::new(job));
}

impl Requests {
    /// `sub_1404A37E0`: a request to wait its turn.
    pub fn add(&mut self, port: u32, request: Vec<u8>) {
        self.waiting.push_back(Task { port, request, outcome: Arc::default() });
    }

    /// `sub_1404A3530`, once a tick: one more set off when there is room,
    /// then the answers of those that are done, in their order, for
    /// `httpReply(port, request, reply)`.
    pub fn tick(&mut self) -> Vec<(u32, Vec<u8>, Vec<u8>)> {
        if !self.waiting.is_empty() && self.under_way.len() < MOST_UNDER_WAY {
            let task = self.waiting.pop_front().expect("one is waiting");
            let (port, request, outcome) = (task.port, task.request.clone(), task.outcome.clone());
            on_thread(move || {
                let (result, reply) = run(port as u16, &request, TIMEOUT_MS);
                if let Ok(mut o) = outcome.lock() {
                    (o.result, o.reply, o.over) = (result, reply, true);
                }
            });
            self.under_way.push(task);
        }
        let mut answers = Vec::new();
        let mut k = 0;
        while k < self.under_way.len() {
            let done = self.under_way[k].outcome.lock().ok().and_then(|o| (o.over && o.result != 0).then(|| o.reply.clone()));
            match done {
                Some(reply) => {
                    let task = self.under_way.remove(k);
                    answers.push((task.port, task.request, reply));
                }
                None => k += 1,
            }
        }
        answers
    }

    /// How many wait and how many are under way.
    pub fn counts(&self) -> (usize, usize) {
        (self.waiting.len(), self.under_way.len())
    }
}

/// A `Wobbly`: happyhttp's error, its text cut to 255 bytes (`sub_1400E0350`).
#[derive(Debug, PartialEq)]
pub struct Wobbly(String);

fn wobbly(text: String) -> Wobbly {
    let mut text = text;
    if text.len() > 255 {
        let mut end = 255;
        while !text.is_char_boundary(end) {
            end -= 1;
        }
        text.truncate(end);
    }
    Wobbly(text)
}

/// `sub_1400DFFE0`: "<context>: <the Winsock error's text>".
fn socket_error(context: &str, e: &std::io::Error) -> Wobbly {
    wobbly(format!("{context}: {}", winsock_text(winsock_code(e))))
}

/// The Winsock code of an error: Windows' own, or the BSD number a
/// Unix one has under Winsock (10000 + the BSD errno).
fn winsock_code(e: &std::io::Error) -> i32 {
    let Some(code) = e.raw_os_error() else {
        return match e.kind() {
            ErrorKind::ConnectionRefused => 10061,
            ErrorKind::ConnectionReset => 10054,
            ErrorKind::ConnectionAborted => 10053,
            ErrorKind::TimedOut => 10060,
            ErrorKind::AddrNotAvailable => 10049,
            ErrorKind::AddrInUse => 10048,
            _ => -1,
        };
    };
    if cfg!(windows) {
        return code;
    }
    // Linux errno -> the BSD errno Winsock's codes follow.
    let bsd = match code {
        4 => 4,    // EINTR
        9 => 9,    // EBADF
        13 => 13,  // EACCES
        14 => 14,  // EFAULT
        22 => 22,  // EINVAL
        24 => 24,  // EMFILE
        11 => 35,  // EAGAIN / EWOULDBLOCK
        115 => 36, // EINPROGRESS
        114 => 37, // EALREADY
        88 => 38,  // ENOTSOCK
        89 => 39,  // EDESTADDRREQ
        90 => 40,  // EMSGSIZE
        91 => 41,  // EPROTOTYPE
        92 => 42,  // ENOPROTOOPT
        93 => 43,  // EPROTONOSUPPORT
        94 => 44,  // ESOCKTNOSUPPORT
        95 => 45,  // EOPNOTSUPP
        96 => 46,  // EPFNOSUPPORT
        97 => 47,  // EAFNOSUPPORT
        98 => 48,  // EADDRINUSE
        99 => 49,  // EADDRNOTAVAIL
        100 => 50, // ENETDOWN
        101 => 51, // ENETUNREACH
        102 => 52, // ENETRESET
        103 => 53, // ECONNABORTED
        104 => 54, // ECONNRESET
        105 => 55, // ENOBUFS
        106 => 56, // EISCONN
        107 => 57, // ENOTCONN
        // A send on a socket the other end closed: Winsock reports the
        // reset (EPIPE has no Winsock code).
        32 => 54,
        108 => 58, // ESHUTDOWN
        109 => 59, // ETOOMANYREFS
        110 => 60, // ETIMEDOUT
        111 => 61, // ECONNREFUSED
        40 => 62,  // ELOOP
        36 => 63,  // ENAMETOOLONG
        112 => 64, // EHOSTDOWN
        113 => 65, // EHOSTUNREACH
        _ => return -1,
    };
    10000 + bsd
}

/// `sub_1400E0040`: the text of a Winsock error.
fn winsock_text(code: i32) -> &'static str {
    match code {
        0 => "No error",
        10004 => "Interrupted system call",
        10009 => "Bad file number",
        10013 => "Permission denied",
        10014 => "Bad address",
        10022 => "Invalid argument",
        10024 => "Too many open sockets",
        10035 => "Operation would block",
        10036 => "Operation now in progress",
        10037 => "Operation already in progress",
        10038 => "Socket operation on non-socket",
        10039 => "Destination address required",
        10040 => "Message too long",
        10041 => "Protocol wrong type for socket",
        10042 => "Bad protocol option",
        10043 => "Protocol not supported",
        10044 => "Socket type not supported",
        10045 => "Operation not supported on socket",
        10046 => "Protocol family not supported",
        10047 => "Address family not supported",
        10048 => "Address already in use",
        10049 => "Can't assign requested address",
        10050 => "Network is down",
        10051 => "Network is unreachable",
        10052 => "Net connection reset",
        10053 => "Software caused connection abort",
        10054 => "Connection reset by peer",
        10055 => "No buffer space available",
        10056 => "Socket is already connected",
        10057 => "Socket is not connected",
        10058 => "Can't send after socket shutdown",
        10059 => "Too many references, can't splice",
        10060 => "Connection timed out",
        10061 => "Connection refused",
        10062 => "Too many levels of symbolic links",
        10063 => "File name too long",
        10064 => "Host is down",
        10065 => "No route to host",
        10066 => "Directory not empty",
        10067 => "Too many processes",
        10068 => "Too many users",
        10069 => "Disc quota exceeded",
        10070 => "Stale NFS file handle",
        10071 => "Too many levels of remote in path",
        10091 => "Network system is unavailable",
        10092 => "Winsock version out of range",
        10093 => "WSAStartup not yet called",
        10101 => "Graceful shutdown in progress",
        11001 => "Host not found",
        11004 => "No host data of that type was found",
        _ => "unknown",
    }
}

/// The text a request goes out as (`sub_1400E0550`, `sub_1400E0870`,
/// `sub_1400E0A70`): each line ended by CR LF, then an empty one.
pub fn request_text(request: &[u8]) -> Vec<u8> {
    let mut out = b"GET ".to_vec();
    out.extend_from_slice(request);
    out.extend_from_slice(b" HTTP/1.1\r\n");
    for (name, value) in [
        ("Host", "127.0.0.1"),
        ("Accept-Encoding", "identity"),
        ("Connection", "close"),
        ("Content-type", "application/x-www-form-urlencoded"),
        ("Accept", "text/plain"),
    ] {
        out.extend_from_slice(format!("{name}: {value}\r\n").as_bytes());
    }
    out.extend_from_slice(b"\r\n");
    out
}

/// The parts of a response (happyhttp's `Response`): `+0` its state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum State {
    StatusLine = 0,
    Headers = 1,
    Body = 2,
    ChunkLen = 3,
    ChunkEnd = 4,
    Trailers = 5,
    Complete = 6,
}

/// A response being read.
#[derive(Debug)]
pub struct Response {
    state: State,
    line: Vec<u8>,
    accum: Vec<u8>,
    version: Vec<u8>,
    /// `+80`: 11, or 10 for "HTTP:/1.0".
    version_11: bool,
    status: i32,
    headers: std::collections::BTreeMap<Vec<u8>, Vec<u8>>,
    chunked: bool,
    chunk_left: i32,
    length: i32,
    read: i32,
    pub will_close: bool,
    /// What the body callback took (`+232`).
    pub body: Vec<u8>,
}

impl Default for Response {
    fn default() -> Self {
        Response {
            state: State::StatusLine,
            line: Vec::new(),
            accum: Vec::new(),
            version: Vec::new(),
            version_11: false,
            status: 0,
            headers: Default::default(),
            chunked: false,
            chunk_left: 0,
            length: -1,
            read: 0,
            will_close: false,
            body: Vec::new(),
        }
    }
}

/// `atoi` (`sub_14082B664`): leading blanks, a sign, digits.
fn atoi(text: &[u8]) -> i32 {
    let mut i = 0;
    while i < text.len() && matches!(text[i], b' ' | b'\t' | b'\n' | b'\r' | 0x0B | 0x0C) {
        i += 1;
    }
    let negative = i < text.len() && text[i] == b'-';
    if i < text.len() && matches!(text[i], b'-' | b'+') {
        i += 1;
    }
    let mut n: i64 = 0;
    while i < text.len() && text[i].is_ascii_digit() {
        n = (n * 10 + i64::from(text[i] - b'0')).min(i64::from(i32::MAX) + 1);
        i += 1;
    }
    let n = if negative { -n } else { n };
    n.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

/// `strtol(text, 0, 16)`, kept to 32 bits as the task stores it.
fn strtol16(text: &[u8]) -> i32 {
    let mut i = 0;
    while i < text.len() && matches!(text[i], b' ' | b'\t' | b'\n' | b'\r' | 0x0B | 0x0C) {
        i += 1;
    }
    let negative = i < text.len() && text[i] == b'-';
    if i < text.len() && matches!(text[i], b'-' | b'+') {
        i += 1;
    }
    if i + 1 < text.len() && text[i] == b'0' && matches!(text[i + 1], b'x' | b'X') && text.get(i + 2).is_some_and(u8::is_ascii_hexdigit) {
        i += 2;
    }
    let mut n: i64 = 0;
    while i < text.len() && text[i].is_ascii_hexdigit() {
        n = (n * 16 + i64::from((text[i] as char).to_digit(16).unwrap_or(0))).min(i64::from(i32::MAX) + 1);
        i += 1;
    }
    // MSVC's `long` is 32 bits: out of range is LONG_MAX / LONG_MIN.
    let n = if negative { -n } else { n };
    n.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32
}

fn is_space(b: u8) -> bool {
    matches!(b, b' ' | b'\t' | b'\n' | b'\r' | 0x0B | 0x0C)
}

impl Response {
    pub fn completed(&self) -> bool {
        self.state == State::Complete
    }

    fn header(&self, name: &str) -> Option<&[u8]> {
        self.headers.get(name.as_bytes()).map(Vec::as_slice)
    }

    /// `sub_1400E1260`: takes bytes; how many it used.
    pub fn pump(&mut self, data: &[u8]) -> Result<usize, Wobbly> {
        let mut at = 0;
        while at < data.len() {
            match self.state {
                State::Complete => break,
                State::Body => {
                    let left = data.len() - at;
                    let n = if self.chunked {
                        let n = left.min(self.chunk_left.max(0) as usize);
                        self.body.extend_from_slice(&data[at..at + n]);
                        self.read = self.read.wrapping_add(n as i32);
                        self.chunk_left -= n as i32;
                        if self.chunk_left == 0 {
                            self.state = State::ChunkEnd;
                        }
                        n
                    } else {
                        let mut n = left;
                        if self.length != -1 && n as i64 > i64::from(self.length) - i64::from(self.read) {
                            n = (i64::from(self.length) - i64::from(self.read)).max(0) as usize;
                        }
                        self.body.extend_from_slice(&data[at..at + n]);
                        self.read = self.read.wrapping_add(n as i32);
                        if self.length != -1 && self.read == self.length {
                            self.state = State::Complete;
                        }
                        n
                    };
                    at += n;
                }
                _ => {
                    // A line, CR left out, up to LF.
                    let mut ended = false;
                    while at < data.len() {
                        let c = data[at];
                        at += 1;
                        if c == b'\n' {
                            ended = true;
                            break;
                        }
                        if c != b'\r' {
                            self.line.push(c);
                        }
                    }
                    if !ended {
                        return Ok(at);
                    }
                    let line = std::mem::take(&mut self.line);
                    match self.state {
                        State::StatusLine => self.status_line(&line)?,
                        State::Headers => self.header_line(&line),
                        State::ChunkLen => {
                            self.chunk_left = strtol16(&line);
                            if self.chunk_left != 0 {
                                self.state = State::Body;
                            } else {
                                self.state = State::Trailers;
                                self.accum.clear();
                            }
                        }
                        State::ChunkEnd => self.state = State::ChunkLen,
                        State::Trailers => {
                            if line.is_empty() {
                                self.state = State::Complete;
                            }
                        }
                        State::Body | State::Complete => {}
                    }
                }
            }
        }
        Ok(at)
    }

    /// `sub_1400E14C0`.
    fn status_line(&mut self, line: &[u8]) -> Result<(), Wobbly> {
        let line_text = line.split(|b| *b == 0).next().unwrap_or(&[]);
        let mut p = 0;
        let l = line_text;
        while p < l.len() && l[p] == b' ' {
            p += 1;
        }
        while p < l.len() && l[p] != b' ' {
            self.version.push(l[p]);
            p += 1;
        }
        while p < l.len() && l[p] == b' ' {
            p += 1;
        }
        let mut status = Vec::new();
        while p < l.len() && l[p] != b' ' {
            status.push(l[p]);
            p += 1;
        }
        self.status = atoi(&status);
        if (self.status.wrapping_sub(100) as u32) > 0x383 {
            return Err(wobbly(format!("BadStatusLine ({})", String::from_utf8_lossy(l))));
        }
        // happyhttp's "HTTP:/1.0" (sic) is 1.0; anything else of "HTTP/1." is 1.1.
        let ten = self.version == b"HTTP:/1.0";
        if !ten && !(self.version.len() >= 7 && &self.version[..7] == b"HTTP/1.") {
            return Err(wobbly(format!("UnknownProtocol ({})", String::from_utf8_lossy(&self.version))));
        }
        self.version_11 = !ten;
        self.state = State::Headers;
        self.accum.clear();
        Ok(())
    }

    /// `sub_1400E1940`.
    fn header_line(&mut self, line: &[u8]) {
        let l = line.split(|b| *b == 0).next().unwrap_or(&[]);
        if !line.is_empty() {
            if is_space(l.first().copied().unwrap_or(0)) {
                let mut p = 1;
                while p < l.len() && is_space(l[p]) {
                    p += 1;
                }
                self.accum.push(b' ');
                self.accum.extend_from_slice(&l[p..]);
            } else {
                self.flush_header();
                self.accum = l.to_vec();
            }
            return;
        }
        self.flush_header();
        if self.status == 100 {
            self.state = State::StatusLine;
            return;
        }
        self.chunked = false;
        self.length = -1;
        self.will_close = false;
        if self.header("transfer-encoding").is_some_and(|v| v.eq_ignore_ascii_case(b"chunked")) {
            self.chunked = true;
            self.chunk_left = -1;
        }
        self.will_close = if self.version_11 {
            self.header("connection").is_some_and(|v| v.eq_ignore_ascii_case(b"close"))
        } else {
            self.header("keep-alive").is_none()
        };
        if let Some(v) = self.header("content-length") {
            if !self.chunked {
                self.length = atoi(v);
            }
        }
        // A GET: no "HEAD" case here.
        if self.status == 204 || self.status == 304 || (self.status.wrapping_sub(100) as u32) <= 0x63 {
            self.length = 0;
        }
        if !self.will_close && !self.chunked && self.length == -1 {
            self.will_close = true;
        }
        self.state = if self.chunked { State::ChunkLen } else { State::Body };
    }

    /// `sub_1400E1710`: the header gathered so far into the map, its name
    /// in lower case up to ':', its value past the blanks after it.
    fn flush_header(&mut self) {
        if self.accum.is_empty() {
            return;
        }
        let a = std::mem::take(&mut self.accum);
        let a = a.split(|b| *b == 0).next().unwrap_or(&[]).to_vec();
        let mut p = 0;
        let mut name = Vec::new();
        while p < a.len() {
            let c = a[p];
            p += 1;
            if c == b':' {
                while p < a.len() && matches!(a[p], b' ' | b'\t') {
                    p += 1;
                }
                break;
            }
            name.push(c.to_ascii_lowercase());
        }
        self.headers.insert(name, a[p..].to_vec());
    }

    /// The connection closed (`sub_1400E0EB0`, `recv` 0): the end of a body
    /// that runs to the close; anything else is an error.
    pub fn closed(&mut self) -> Result<(), Wobbly> {
        if self.state == State::Complete {
            return Ok(());
        }
        if self.state != State::Body || self.chunked || self.length != -1 {
            return Err(wobbly("Connection closed unexpectedly".into()));
        }
        self.state = State::Complete;
        Ok(())
    }
}

/// `sub_1400E1C50`: the request made and pumped; (result, reply).
pub fn run(port: u16, request: &[u8], timeout: u128) -> (u32, Vec<u8>) {
    let start = Instant::now();
    let mut response = Response::default();
    match exchange(port, request, start, timeout, &mut response) {
        Ok(Some(())) => (1, response.body),
        Ok(None) => (2, b"timeout".to_vec()),
        Err(Wobbly(text)) => (2, text.into_bytes()),
    }
}

/// Connects, sends, pumps; `None` for the timeout.
fn exchange(port: u16, request: &[u8], start: Instant, timeout: u128, response: &mut Response) -> Result<Option<()>, Wobbly> {
    let address = std::net::SocketAddr::from(([127, 0, 0, 1], port));
    let mut stream = std::net::TcpStream::connect(address).map_err(|e| socket_error("connect()", &e))?;
    let text = request_text(request);
    stream.write_all(&text).map_err(|e| socket_error("send()", &e))?;
    stream.set_nonblocking(true).map_err(|e| socket_error("recv()", &e))?;
    let mut buf = [0u8; 2048];
    loop {
        // One pump: what is there, if anything.
        match stream.read(&mut buf) {
            Ok(0) => {
                response.closed()?;
                return Ok(Some(()));
            }
            Ok(n) => {
                let mut used = 0;
                while used < n && !response.completed() {
                    used += response.pump(&buf[used..n])?;
                }
                if response.completed() {
                    return Ok(Some(()));
                }
            }
            Err(e) if e.kind() == ErrorKind::WouldBlock => {}
            Err(e) if e.kind() == ErrorKind::Interrupted => {}
            Err(e) => return Err(socket_error("recv()", &e)),
        }
        if start.elapsed().as_millis() > timeout {
            return Ok(None);
        }
        std::thread::sleep(Duration::from_millis(10));
    }
}

/// The timeout of a script block's request (v1.15.33 0x14024CB60).
pub const CHIP_TIMEOUT_MS: u128 = 1000;

/// Makes the requests of the microprocessors' scripts
/// ([`sw_script::requests`]), one after another: measured on the original,
/// which has a slow one's timeout pass before it sends the next. Like the
/// addons' they go to 127.0.0.1 and nowhere else.
pub fn serve_scripts() {
    sw_script::requests::serve(|port, request, reply| {
        let request = request.to_vec();
        on_thread(move || {
            // Nobody waits for it any more: its script is gone.
            if Arc::strong_count(&reply) > 1 {
                let _ = reply.set(run(port, &request, CHIP_TIMEOUT_MS).1);
            }
        });
    });
}

/// How long a test waits for an answer: every test's requests go one after
/// another on the one thread, and Windows takes some 2 s to refuse a
/// connection to a closed local port, a silent one the whole timeout.
#[cfg(test)]
pub(crate) const TEST_PATIENCE: Duration = Duration::from_secs(60);

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    fn read(text: &[u8]) -> Result<Response, Wobbly> {
        let mut r = Response::default();
        let mut at = 0;
        while at < text.len() && !r.completed() {
            at += r.pump(&text[at..])?;
        }
        Ok(r)
    }

    #[test]
    fn responses_are_read_as_happyhttp_reads_them() {
        let r = read(b"HTTP/1.1 200 OK\r\nContent-Length: 5\r\n\r\nhello and more").unwrap();
        assert!(r.completed());
        assert_eq!(r.body, b"hello");
        let r = read(b"HTTP/1.1 404 Not Found\r\nTransfer-Encoding: chunked\r\n\r\n3\r\nabc\r\n2\r\nde\r\n0\r\n\r\n").unwrap();
        assert!(r.completed());
        assert_eq!(r.body, b"abcde");
        // A body that runs to the close.
        let mut r = read(b"HTTP/1.1 200 OK\r\n\r\npart").unwrap();
        assert!(!r.completed());
        r.closed().unwrap();
        assert_eq!(r.body, b"part");
        // A length of 0 never ends but by the close, which is then an
        // error (happyhttp's own bug, kept).
        let mut r = read(b"HTTP/1.1 200 OK\r\nContent-Length: 0\r\n\r\n").unwrap();
        assert_eq!(r.closed(), Err(Wobbly("Connection closed unexpectedly".into())));
        assert_eq!(read(b"HTTP/1.1 99 x\r\n").unwrap_err(), Wobbly("BadStatusLine (HTTP/1.1 99 x)".into()));
        assert_eq!(read(b"HTTP/2 200 x\r\n").unwrap_err(), Wobbly("UnknownProtocol (HTTP/2)".into()));
        // A 100 Continue is followed by the real status.
        let r = read(b"HTTP/1.1 100 Continue\r\n\r\nHTTP/1.1 200 OK\r\ncontent-length: 2\r\n\r\nok").unwrap();
        assert_eq!(r.body, b"ok");
    }

    #[test]
    fn a_request_goes_to_the_local_port_and_its_reply_comes_back_in_a_tick() {
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let server = std::thread::spawn(move || {
            let (mut s, _) = listener.accept().unwrap();
            let mut got = Vec::new();
            let mut buf = [0u8; 512];
            while !got.ends_with(b"\r\n\r\n") {
                let n = s.read(&mut buf).unwrap();
                got.extend_from_slice(&buf[..n]);
            }
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 4\r\nConnection: close\r\n\r\npong").unwrap();
            got
        });
        let mut requests = Requests::default();
        requests.add(u32::from(port), b"/api/ping?x=1".to_vec());
        let (start, mut answers) = (Instant::now(), Vec::new());
        while answers.is_empty() && start.elapsed() < TEST_PATIENCE {
            answers = requests.tick();
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!(answers, [(u32::from(port), b"/api/ping?x=1".to_vec(), b"pong".to_vec())]);
        let sent = server.join().unwrap();
        assert_eq!(sent, request_text(b"/api/ping?x=1"));
        assert!(sent.starts_with(b"GET /api/ping?x=1 HTTP/1.1\r\nHost: 127.0.0.1\r\nAccept-Encoding: identity\r\n"));
        // Nobody on a port: the error's text, as Winsock words it.
        let closed = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = closed.local_addr().unwrap().port();
        drop(closed);
        assert_eq!(run(port, b"/", TIMEOUT_MS), (2, b"connect(): Connection refused".to_vec()));
    }

    #[test]
    fn one_request_is_set_off_a_tick_and_ten_at_most_are_under_way() {
        let mut requests = Requests::default();
        // Port 0 cannot be connected to: each fails at once.
        for k in 0..12 {
            requests.add(0, format!("/{k}").into_bytes());
        }
        requests.tick();
        assert_eq!(requests.counts(), (11, 1));
    }

    /// A microprocessor's script asks a port of this machine, and gives up
    /// on one that says nothing after a second (v1.15.33 0x14024CB60).
    #[test]
    fn a_script_asks_over_the_wire() {
        use sw_script::{Composite, Script};
        serve_scripts();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let silent = TcpListener::bind("127.0.0.1:0").unwrap();
        let silence = silent.local_addr().unwrap().port();
        let asked = std::thread::spawn(move || {
            let (mut stream, _) = listener.accept().unwrap();
            let mut text = vec![0; 1000];
            let n = stream.read(&mut text).unwrap();
            stream.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n42").unwrap();
            text.truncate(n);
            text
        });
        let source = format!(
            "async.httpGet({port}, '/a?b=c d') async.httpGet({silence}, '/') function onTick() output.setNumber(1, n or 0) output.setBool(1, late or false) end
             function httpReply(p, q, r) if p == {port} then n = r + #q else late = r == 'timeout' end end"
        );
        let mut script = Script::new(source, Vec::new());
        let (start, mut out) = (Instant::now(), Composite::default());
        while out.bools == 0 && start.elapsed() < TEST_PATIENCE {
            script.tick(&Composite::default(), &mut out);
            std::thread::sleep(Duration::from_millis(5));
        }
        assert_eq!((script.error(), out.numbers[0], out.bools), (None, 50.0, 1));
        assert!(start.elapsed().as_millis() > CHIP_TIMEOUT_MS);
        assert_eq!(asked.join().unwrap(), request_text(b"/a?b=c d"));
    }
}
