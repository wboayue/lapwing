//! A minimal HTTP server for the metadata QGC downloads, the flight controller's diagnostics
//! and params, and the host's own routes: see `serve` and [`Routes`].

use std::io::{self, BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, PoisonError, RwLock};
use std::thread::{self, JoinHandle};
use std::time::Duration;

use lapwing_link::autotune::AutotuneRequest;
use lapwing_link::diagnostics::DiagnosticsRequest;
use log::{debug, warn};
use serde::Serialize;

use crate::autotune_calls::{AutotuneAnswer, AutotuneCallError, AutotuneClient};
use crate::diagnostics::{DiagnosticsAnswer, DiagnosticsClient, DiagnosticsError};
use crate::param_calls::{Outcomes, ParamAnswer, ParamCall, ParamCallError, ParamClient, SetCall};

#[cfg(test)]
mod tests;

/// How long a client may take to send its request or read the response.
const CLIENT_TIMEOUT: Duration = Duration::from_secs(5);
/// Longest request head (request line and headers) read; a longer one is cut off.
const MAX_REQUEST_HEAD: u64 = 8 * 1024;
/// Longest request body read, in bytes: a QGC plan of a few thousand items; a longer one is
/// `413`.
pub const MAX_REQUEST_BODY: usize = 1024 * 1024;
/// Most bytes of a refused request's unread body discarded after the reply, so the client reads
/// the refusal rather than a reset; past it the connection closes anyway.
const MAX_DRAINED: u64 = 8 * 1024 * 1024;

/// Files to answer with: URL path → body, all JSON.
pub(crate) type Files = Vec<(String, Vec<u8>)>;

/// The files a server answers with, shared with whoever publishes new ones (the
/// [`Pump`](crate::Pump), when the param metadata is built again): the latest set, and the one
/// before it for a ground station that read its URI just before the change.
#[derive(Debug, Clone, Default)]
pub(crate) struct ServedFiles(Arc<RwLock<ServedSets>>);

/// The latest set of files and the one before it.
#[derive(Debug, Default)]
struct ServedSets {
    latest: Files,
    previous: Files,
}

impl ServedFiles {
    /// Serves `files` until [`publish`](Self::publish) replaces them.
    pub(crate) fn new(files: Files) -> Self {
        Self(Arc::new(RwLock::new(ServedSets {
            latest: files,
            previous: Files::new(),
        })))
    }

    /// Serves `files` from now on, and the latest set until the next publish.
    pub(crate) fn publish(&self, files: Files) {
        // A panic while holding the lock leaves whole sets: serve on.
        let mut sets = self.0.write().unwrap_or_else(PoisonError::into_inner);
        sets.previous = std::mem::replace(&mut sets.latest, files);
    }

    /// The body served at `path`, from the latest set first.
    pub(crate) fn get(&self, path: &str) -> Option<Vec<u8>> {
        let sets = self.0.read().unwrap_or_else(PoisonError::into_inner);
        sets.latest
            .iter()
            .chain(&sets.previous)
            .find(|(p, _)| p == path)
            .map(|(_, body)| body.clone())
    }
}

/// The diagnostics routes: path, the method it takes, and the request it sends.
const DIAGNOSTICS_ROUTES: [(&str, &str, DiagnosticsRequest); 11] = [
    ("/diagnostics/health", "GET", DiagnosticsRequest::Health),
    ("/diagnostics/crash", "GET", DiagnosticsRequest::CrashReport),
    (
        "/diagnostics/raw-sensors",
        "GET",
        DiagnosticsRequest::RawSensors,
    ),
    (
        "/diagnostics/reboot",
        "POST",
        DiagnosticsRequest::Reboot {
            to_bootloader: false,
        },
    ),
    (
        "/diagnostics/dfu",
        "POST",
        DiagnosticsRequest::Reboot {
            to_bootloader: true,
        },
    ),
    ("/diagnostics/params", "GET", DiagnosticsRequest::ParamStore),
    (
        "/diagnostics/params/save",
        "POST",
        DiagnosticsRequest::SaveParams,
    ),
    (
        "/diagnostics/params/erase",
        "POST",
        DiagnosticsRequest::EraseParams,
    ),
    ("/diagnostics/log", "GET", DiagnosticsRequest::FlightLog),
    (
        "/diagnostics/stages",
        "GET",
        DiagnosticsRequest::StageTiming,
    ),
    (
        "/diagnostics/stages/reset",
        "POST",
        DiagnosticsRequest::StageTimingReset,
    ),
];

/// The autotune routes, both `POST`: path, and the request it sends.
const AUTOTUNE_ROUTES: [(&str, AutotuneRequest); 2] = [
    ("/autotune/start", AutotuneRequest::Start),
    ("/autotune/stop", AutotuneRequest::Stop),
];

/// A status line, such as `"200 OK"`, and a JSON body.
pub type Response = (&'static str, Vec<u8>);

/// Routes a host adds to the bridge's HTTP server
/// ([`BridgeArgs::start`](crate::BridgeArgs::start)), answered on the server's thread, one
/// request at a time.
///
/// # Examples
///
/// ```
/// use lapwing_bridge::http::{Response, Routes};
///
/// struct Status;
///
/// impl Routes for Status {
///     fn route(&self, method: &str, path: &str, _query: &str, _body: &[u8]) -> Option<Response> {
///         (method == "GET" && path == "/status").then(|| ("200 OK", br#"{"ok":true}"#.to_vec()))
///     }
/// }
///
/// assert!(Status.route("GET", "/status", "", b"").is_some());
/// assert!(Status.route("GET", "/other", "", b"").is_none());
/// ```
pub trait Routes: Send + 'static {
    /// The response to `method` on `path`, with `query` the text after `?` (empty without one)
    /// and `body` the request's body (empty without a `Content-Length`); `None` leaves the
    /// request to the bridge's own routes, then `404`.
    fn route(&self, method: &str, path: &str, query: &str, body: &[u8]) -> Option<Response>;
}

/// The server's ends of its channels to the pump, which reaches the flight controller.
#[derive(Debug)]
pub(crate) struct Clients {
    pub(crate) diagnostics: DiagnosticsClient,
    pub(crate) params: ParamClient,
    pub(crate) autotune: AutotuneClient,
}

/// Serves `files` and, with `clients`, the flight controller's diagnostics and params on
/// `listener` from a thread of its own, one connection at a time, until the process exits. Every
/// response is JSON and closes its connection.
///
/// - `GET` of a served file is `200` with the body. QGC fetches a file once per CRC.
/// - The diagnostics routes (`GET /diagnostics/health`, `GET /diagnostics/crash`,
///   `GET /diagnostics/raw-sensors`, `POST /diagnostics/reboot`, `POST /diagnostics/dfu`,
///   `GET /diagnostics/params`, `POST /diagnostics/params/save`,
///   `POST /diagnostics/params/erase`, `GET /diagnostics/log`, `GET /diagnostics/stages`,
///   `POST /diagnostics/stages/reset`) send
///   their request over the link and wait for the reply: `200` with the reply (`DiagnosticsReply` as JSON, e.g.
///   `{"Reboot":"Unsupported"}`); `503` with no flight controller on the link, or the bridge
///   not taking requests; `409` with another request in flight, or one of the same kind just
///   timed out (its late reply could answer this one); `504` when the flight
///   controller doesn't reply in time. Serving one connection at a time keeps one request in
///   flight from here.
/// - `GET /params` is every param the bridge holds, `{"complete": true, "params": {"<name>":
///   {"value", "default", "index"}}}`. `POST /params`, a JSON object of param values, sets them
///   on the flight controller, without saving: `200` with `{"<name>": {"sent", "echo",
///   "accepted"}}`, a rejected value included; `400` for a body or query it can't take; `409`
///   with another call setting params, or with `?require=disarmed` while armed (its body then
///   `{"error", "armed": true}`); `503` with no
///   flight controller or a stalled bridge; `504`, with `"unanswered"` and `"params"` beside the
///   error, when the flight controller didn't answer for every param.
/// - `POST /autotune/start` and `POST /autotune/stop` start or stop the flight controller's
///   autotune (an `AutotuneRequest`) and wait for its answer: `200` with the
///   `AutotuneProgress` as JSON (`"Started"`, `{"Refused": "NotArmed"}`, `"Reverted"`,
///   `"Idle"`); `503` with no flight controller or the bridge not taking requests; `409` with
///   another autotune request in flight; `504` when the flight controller doesn't answer in
///   time.
/// - `routes`, the host's, answer before any of these, with the request's body: as many bytes
///   as its `Content-Length` says, `400` for one that isn't a number or a body cut short, `413`
///   past [`MAX_REQUEST_BODY`], and `411` for a chunked body, which isn't read.
/// - A request other than `GET` with an `Origin` header is `403`: a browser sends one, and a
///   web page must not reboot the flight controller or start a mission. QGC and agents
///   (curl, scripts) send none.
/// - Any other path is `404`, and a listed path with another method `405`.
///
/// Every error's body is `{"error": "<why>"}`.
pub(crate) fn serve(
    listener: TcpListener,
    files: ServedFiles,
    clients: Option<Clients>,
    routes: Option<Box<dyn Routes>>,
) -> io::Result<JoinHandle<()>> {
    thread::Builder::new()
        .name("bridge-http".into())
        .spawn(move || {
            for stream in listener.incoming() {
                match stream {
                    Ok(stream) => {
                        let served = Served {
                            files: &files,
                            clients: clients.as_ref(),
                            routes: routes.as_deref(),
                        };
                        if let Err(e) = respond(stream, &served) {
                            debug!("HTTP request failed: {e}");
                        }
                    }
                    Err(e) => warn!("HTTP server accept failed: {e}"),
                }
            }
        })
}

/// What the server answers from.
struct Served<'a> {
    files: &'a ServedFiles,
    clients: Option<&'a Clients>,
    routes: Option<&'a dyn Routes>,
}

/// Reads one request from `stream` and answers it from `served`.
fn respond(stream: TcpStream, served: &Served<'_>) -> io::Result<()> {
    stream.set_read_timeout(Some(CLIENT_TIMEOUT))?;
    stream.set_write_timeout(Some(CLIENT_TIMEOUT))?;
    let mut reader = BufReader::new(stream.take(MAX_REQUEST_HEAD));
    let mut request_line = String::new();
    reader.read_line(&mut request_line)?;
    // Drain the headers, up to the blank line, so the client sees its request consumed.
    let mut header = String::new();
    let mut head = Head::default();
    while reader.read_line(&mut header)? > 0 && header.trim_end() != "" {
        head.read(&header);
        header.clear();
    }

    let mut parts = request_line.split_whitespace();
    let (method, target) = (parts.next().unwrap_or(""), parts.next().unwrap_or(""));
    let (path, query) = target.split_once('?').unwrap_or((target, ""));
    // A refusal before the body is read leaves it unread.
    let ((status, body), unread) = if method != "GET" && head.origin {
        let why = "a request from a web page (with an Origin header) isn't served";
        (("403 Forbidden", error_body(why)), true)
    } else if head.chunked {
        let why = "a body needs a Content-Length; chunked bodies aren't read";
        (("411 Length Required", error_body(why)), true)
    } else {
        match read_body(&mut reader, head.content_length.as_deref())? {
            Ok(request_body) => (route(method, path, query, &request_body, served), false),
            Err(refused) => refused,
        }
    };
    debug!("HTTP {method} {path}: {status}");

    let mut stream = reader.into_inner().into_inner();
    write!(
        stream,
        "HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n",
        body.len()
    )?;
    stream.write_all(&body)?;
    stream.flush()?;
    if unread {
        // Closing with the body still arriving would reset the connection and lose the reply:
        // say it's done, then discard what the client still sends, up to a cap.
        stream.shutdown(std::net::Shutdown::Write)?;
        io::copy(&mut (&stream).take(MAX_DRAINED), &mut io::sink())?;
    }
    Ok(())
}

/// The request headers the server reads.
#[derive(Debug, Default)]
struct Head {
    /// `Content-Length`'s value.
    content_length: Option<String>,
    /// An `Origin` header came: a browser sent the request.
    origin: bool,
    /// `Transfer-Encoding` names `chunked`.
    chunked: bool,
}

impl Head {
    /// Notes `line`, one header, if it is one of these.
    fn read(&mut self, line: &str) {
        let Some((name, value)) = line.split_once(':') else {
            return;
        };
        let (name, value) = (name.trim(), value.trim());
        if name.eq_ignore_ascii_case("content-length") {
            self.content_length = Some(value.to_owned());
        } else if name.eq_ignore_ascii_case("origin") {
            self.origin = true;
        } else if name.eq_ignore_ascii_case("transfer-encoding") {
            self.chunked = value.to_ascii_lowercase().contains("chunked");
        }
    }
}

/// Reads the body `content_length` (a `Content-Length` header's value) announces from
/// `reader`, past the request head: empty without one, or the response refusing it and whether
/// the body is left unread.
fn read_body(
    reader: &mut BufReader<io::Take<TcpStream>>,
    content_length: Option<&str>,
) -> io::Result<Result<Vec<u8>, (Response, bool)>> {
    let Some(value) = content_length else {
        return Ok(Ok(Vec::new()));
    };
    let Ok(length) = value.parse::<usize>() else {
        let why = format!("Content-Length {value} is not a number");
        return Ok(Err((("400 Bad Request", error_body(&why)), true)));
    };
    if length > MAX_REQUEST_BODY {
        let why = format!("a body of {length} bytes is past the {MAX_REQUEST_BODY} this takes");
        return Ok(Err((("413 Content Too Large", error_body(&why)), true)));
    }
    // Part of the body may already sit in the reader's buffer, read with the head; let the
    // stream give only the rest.
    let buffered = reader.buffer().len();
    let rest = u64::try_from(length.saturating_sub(buffered)).unwrap_or(u64::MAX);
    reader.get_mut().set_limit(rest);
    let mut body = vec![0; length];
    match reader.read_exact(&mut body) {
        Ok(()) => Ok(Ok(body)),
        Err(e) if e.kind() == io::ErrorKind::UnexpectedEof => {
            let why = format!("the body ended before its Content-Length of {length} bytes");
            Ok(Err((("400 Bad Request", error_body(&why)), false)))
        }
        Err(e) => Err(e),
    }
}

/// The status line and body for `method` on `path`, with `query` after its `?` and the
/// request's `body`.
fn route(method: &str, path: &str, query: &str, body: &[u8], served: &Served<'_>) -> Response {
    if let Some(response) = served
        .routes
        .and_then(|routes| routes.route(method, path, query, body))
    {
        return response;
    }
    if let Some(clients) = served.clients
        && path == "/params"
    {
        return route_params(method, query, body, &clients.params);
    }
    if let Some(clients) = served.clients
        && let Some(&(_, takes, request)) = DIAGNOSTICS_ROUTES.iter().find(|r| r.0 == path)
    {
        if method != takes {
            return method_not_allowed(takes);
        }
        let answer = clients.diagnostics.ask(request);
        return diagnostics_response(answer.unwrap_or(Err(DiagnosticsError::BridgeStopped)));
    }
    if let Some(clients) = served.clients
        && let Some(&(_, request)) = AUTOTUNE_ROUTES.iter().find(|r| r.0 == path)
    {
        if method != "POST" {
            return method_not_allowed("POST");
        }
        let answer = clients.autotune.ask(request);
        return autotune_response(answer.unwrap_or(Err(AutotuneCallError::BridgeStopped)));
    }
    if method != "GET" {
        return method_not_allowed("GET");
    }
    match served.files.get(path) {
        Some(body) => ("200 OK", body),
        None => ("404 Not Found", error_body(&format!("no {path} here"))),
    }
}

/// The response to `method` on `/params`.
fn route_params(method: &str, query: &str, body: &[u8], client: &ParamClient) -> Response {
    let call = match method {
        "GET" => ParamCall::List,
        "POST" => match SetCall::parse(query, body) {
            Ok(call) => ParamCall::Set(call),
            Err(why) => return ("400 Bad Request", error_body(&why)),
        },
        _ => return method_not_allowed("GET or POST"),
    };
    params_response(
        client
            .ask(call)
            .unwrap_or(Err(ParamCallError::BridgeStopped)),
    )
}

/// `405`, saying which method the path takes.
pub fn method_not_allowed(takes: &str) -> Response {
    let why = format!("this path takes {takes}");
    ("405 Method Not Allowed", error_body(&why))
}

/// `{"error": "<why>"}`, the body of every error response.
pub fn error_body(why: &str) -> Vec<u8> {
    serde_json::json!({ "error": why }).to_string().into_bytes()
}

/// The status line and JSON body for a diagnostics answer.
fn diagnostics_response(answer: DiagnosticsAnswer) -> Response {
    let error = match answer {
        // A reply has no map keys or other shape JSON can't hold, so it always serializes.
        Ok(reply) => return ("200 OK", serde_json::to_vec(&reply).unwrap_or_default()),
        Err(error) => error,
    };
    let status = match error {
        DiagnosticsError::NoFlightController | DiagnosticsError::BridgeStopped => {
            "503 Service Unavailable"
        }
        DiagnosticsError::Busy | DiagnosticsError::RecentTimeout => "409 Conflict",
        DiagnosticsError::Timeout(_) => "504 Gateway Timeout",
    };
    (status, error_body(&error.to_string()))
}

/// The status line and JSON body for an autotune request's answer.
fn autotune_response(answer: AutotuneAnswer) -> Response {
    let error = match answer {
        // Gains and plain enums: it always serializes.
        Ok(progress) => return ("200 OK", serde_json::to_vec(&progress).unwrap_or_default()),
        Err(error) => error,
    };
    let status = match error {
        AutotuneCallError::NoFlightController | AutotuneCallError::BridgeStopped => {
            "503 Service Unavailable"
        }
        AutotuneCallError::Busy => "409 Conflict",
        AutotuneCallError::Timeout(_) => "504 Gateway Timeout",
    };
    (status, error_body(&error.to_string()))
}

/// The status line and JSON body for a param call's answer.
fn params_response(answer: ParamAnswer) -> Response {
    let error = match answer {
        // String keys and plain numbers: it always serializes.
        Ok(reply) => return ("200 OK", serde_json::to_vec(&reply).unwrap_or_default()),
        Err(error) => error,
    };
    let why = error.to_string();
    match error {
        ParamCallError::NoFlightController | ParamCallError::BridgeStopped => {
            ("503 Service Unavailable", error_body(&why))
        }
        ParamCallError::Busy => ("409 Conflict", error_body(&why)),
        // Machine-readable, so a client tells it from a busy bridge without matching the text.
        ParamCallError::Armed => (
            "409 Conflict",
            serde_json::json!({ "error": why, "armed": true })
                .to_string()
                .into_bytes(),
        ),
        ParamCallError::Timeout(_, partial) | ParamCallError::FcReappeared(partial) => {
            let body = PartialBody {
                error: &why,
                unanswered: &partial.unanswered,
                params: &partial.outcomes,
            };
            let body = serde_json::to_vec(&body).unwrap_or_default();
            ("504 Gateway Timeout", body)
        }
    }
}

/// A `504`'s body: the params unanswered, and what became of the others.
#[derive(Serialize)]
struct PartialBody<'a> {
    error: &'a str,
    unanswered: &'a [String],
    params: &'a Outcomes,
}
