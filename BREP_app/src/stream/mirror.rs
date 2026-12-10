//! The CAD window, streamed: the desktop app's own window shown to browsers
//! (the project workspace's Open CAD), on the same wire as `--stream`.
//!
//! Unlike the headless host (`super::run`), nothing here runs passes: the
//! window's real passes (eframe's, through the desktop loop's `Shell`) are
//! the stream's.
//!
//! - **Input.** What the controlling page sends becomes events of the
//!   window's next pass ([`Mirror::before_pass`], from `raw_input_hook`). The
//!   hub's waker asks the window to repaint, so input is applied at once.
//! - **Frames.** After a pass that a viewer has not yet seen, the mirror asks
//!   eframe for a screenshot of the window (at most every `SHOT_PACE`).
//!   eframe hands it to the pass after; the mirror takes it out of that
//!   pass's input before the app sees it and hands it to its own thread,
//!   which diffs, encodes and sends the tiles (and the settled refreshes),
//!   so a watched window draws as fast as an unwatched one.
//! - **Size.** The window keeps its own size: a page's `resize` is not
//!   applied. Pages are told the window's surface (`{"t":"surface"}`, CSS
//!   pixels and density) and scale it to fit.
//!
//! A window the compositor is not showing draws no frames, so it sends none;
//! input still reaches it.
use super::encode::Screen;
use super::input::{ClientMsg, InputState};
use super::server::Hub;
use crate::app::BrepApp;
use std::net::SocketAddr;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc;
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

/// Screenshots are asked for at most this often.
const SHOT_PACE: Duration = Duration::from_millis(50);
/// A screenshot not delivered by then (the window was hidden) is given up.
const SHOT_TIMEOUT: Duration = Duration::from_secs(1);
/// With nothing seen to change, the window is still looked at this often:
/// the app can redraw on its own (a rebuild finishing, an agent's command).
const IDLE_LOOK: Duration = Duration::from_secs(1);
/// How long the "agent is driving" badge stays after the agent's last input.
const AGENT_LINGER: Duration = Duration::from_millis(1500);

/// Marks the mirror's own screenshot requests.
pub(crate) struct MirrorShot;

/// The window's stream, once started ([`start`]).
pub struct Mirror {
    hub: Arc<Hub>,
    addr: SocketAddr,
    token: String,
    state: Mutex<State>,
    /// To the thread that owns the tiles ([`frames`]).
    frames: Mutex<mpsc::Sender<Job>>,
    /// The last screenshot differed from the one before: the picture is moving.
    moving: Arc<AtomicBool>,
}

/// Work for the frames thread.
enum Job {
    /// A screenshot of the window, with the 3D view's pixel rect.
    Shot(Arc<egui::ColorImage>, Option<[u32; 4]>, f32),
    /// Send what the pages have not seen (a page joined, or acked a frame).
    Round,
}

#[derive(Default)]
struct State {
    input: InputState,
    /// When the screenshot in flight was asked for.
    shot_asked: Option<Instant>,
    last_shot: Option<Instant>,
    /// Something may have changed that no screenshot has shown yet: input,
    /// a page joining, a document or selection change, or the last
    /// screenshot itself differing (the picture is still moving). The
    /// mirror's own passes (pacing, settling, a page's acks) are not reasons:
    /// counting them screenshotted an idle window back to back.
    dirty: bool,
    /// The 3D view, in pixels, as of the last pass.
    view: Option<[u32; 4]>,
    cursor: Option<egui::CursorIcon>,
    surface: Option<(u32, u32, f32)>,
    doc: Option<(u64, usize, (u64, u64), bool, u64)>,
    selection: Option<serde_json::Value>,
    agent_passes: u64,
    agent_at: Option<Instant>,
    agent_on: bool,
    /// Files a page uploaded, for the app to open.
    uploaded: Vec<std::path::PathBuf>,
    /// The screenshot asked for is to be drawn off screen by the desktop loop.
    offscreen: bool,
}

static MIRROR: OnceLock<Arc<Mirror>> = OnceLock::new();

/// The running mirror, if [`start`] started one.
pub fn get() -> Option<&'static Arc<Mirror>> {
    MIRROR.get()
}

/// Stream the window of `ctx` on a loopback port (once; later calls answer
/// the same). Returns its address and bearer token.
pub fn start(ctx: &egui::Context) -> Result<(SocketAddr, String), String> {
    static STARTING: Mutex<()> = Mutex::new(());
    let _one = STARTING.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(m) = MIRROR.get() {
        return Ok((m.addr, m.token.clone()));
    }
    let listener = std::net::TcpListener::bind(("127.0.0.1", 0)).map_err(|e| format!("window stream: {e}"))?;
    let addr = listener.local_addr().map_err(|e| format!("window stream: {e}"))?;
    let token = uuid::Uuid::new_v4().simple().to_string();
    let waker: crate::desktop_loop::Waker = {
        let ctx = ctx.clone();
        Arc::new(move || wake(&ctx))
    };
    let hub = Hub::new(token.clone(), Vec::new(), waker);
    super::server::start(listener, hub.clone())?;
    let (jobs, inbox) = mpsc::channel();
    let moving = Arc::new(AtomicBool::new(false));
    {
        let (hub, moving, ctx) = (hub.clone(), moving.clone(), ctx.clone());
        std::thread::Builder::new()
            .name("window-stream".into())
            .spawn(move || frames(inbox, &hub, &moving, &ctx))
            .map_err(|e| format!("window stream: {e}"))?;
    }
    let mirror = Mirror { hub, addr, token: token.clone(), state: Mutex::default(), frames: Mutex::new(jobs), moving };
    let _ = MIRROR.set(Arc::new(mirror));
    ctx.request_repaint();
    Ok((addr, token))
}

impl Mirror {
    fn watched(&self) -> bool {
        !self.hub.lock().clients.is_empty()
    }

    /// Take the request for an off-screen screenshot of the pass just run.
    pub fn take_offscreen_shot(&self) -> bool {
        std::mem::take(&mut self.state.lock().unwrap_or_else(|e| e.into_inner()).offscreen)
    }

    /// Whether a page watches and the mirror has work for a pass: input or a
    /// page to serve, a change no screenshot has shown, or the idle look.
    /// The desktop loop runs such passes itself while the window draws no
    /// frames of its own (minimised), so the pages keep working.
    pub fn wants_pass(&self) -> bool {
        {
            let hub = self.hub.lock();
            if hub.clients.is_empty() {
                return false;
            }
            let inbox = &hub.inbox;
            if !inbox.input.is_empty() || inbox.joined || inbox.acked || !inbox.uploaded.is_empty() || !inbox.opens.is_empty() {
                return true;
            }
        }
        if self.moving.load(Ordering::Relaxed) {
            return true;
        }
        let state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        if state.offscreen {
            return true;
        }
        if let Some(asked) = state.shot_asked {
            // The screenshot's own event brings the next pass.
            return asked.elapsed() > SHOT_TIMEOUT;
        }
        let since = state.last_shot.map(|t| t.elapsed());
        (state.dirty && since.is_none_or(|t| t >= SHOT_PACE))
            || since.is_none_or(|t| t >= IDLE_LOOK)
            || state.agent_at.is_some_and(|t| t.elapsed() < AGENT_LINGER)
    }

    /// Before a real pass: the pages' input in, the mirror's screenshot out.
    pub fn before_pass(&self, ctx: &egui::Context, raw: &mut egui::RawInput) {
        let inbox = std::mem::take(&mut self.hub.lock().inbox);
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let zoom = ctx.zoom_factor();
        let before = raw.events.len();
        for msg in &inbox.input {
            if matches!(msg, ClientMsg::Focus { .. }) {
                // The page's focus is its own; the window keeps the desktop's.
                continue;
            }
            state.input.events(msg, zoom, &mut raw.events);
        }
        let input = raw.events.len() > before;
        if input {
            raw.modifiers = state.input.mods;
        }
        let send = inbox.joined || inbox.acked;
        if inbox.joined {
            // A page that joins is told the state as it is now.
            state.surface = None;
            state.doc = None;
            state.selection = None;
            state.cursor = None;
            state.dirty = true;
        }
        let mut shot = None;
        raw.events.retain(|event| match event {
            egui::Event::Screenshot { user_data, image, .. }
                if user_data.data.as_ref().is_some_and(|d| d.downcast_ref::<MirrorShot>().is_some()) =>
            {
                shot = Some(image.clone());
                false
            }
            _ => true,
        });
        if !raw.events.is_empty() {
            if std::env::var_os("BREP_REPAINT_TRACE").is_some() {
                let kinds: Vec<String> = raw.events.iter().map(|e| format!("{e:?}").chars().take(60).collect()).collect();
                eprintln!("mirror: dirty by {kinds:?}");
            }
            state.dirty = true;
        }
        if let Some(image) = shot {
            state.shot_asked = None;
            self.job(Job::Shot(image, state.view, ctx.pixels_per_point()));
        } else if send {
            self.job(Job::Round);
        }
        state.uploaded.extend(inbox.uploaded);
        for open in inbox.opens {
            let _ = open.reply.send(Err("This CAD is a desktop window; open the revision there.".into()));
        }
    }

    /// After the app's pass: tell the pages what changed, and ask for a
    /// screenshot of what this pass drew.
    pub fn after_pass(&self, app: &mut BrepApp, ctx: &egui::Context) {
        if !self.watched() {
            return;
        }
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        for path in std::mem::take(&mut state.uploaded) {
            app.open_uploaded_file(&path);
        }
        let ppp = ctx.pixels_per_point();
        let native = ctx.native_pixels_per_point().unwrap_or(1.0);
        state.view = app.view_rect().map(|r| {
            let px = |v: f32| (v * ppp).round().max(0.0) as u32;
            [px(r.min.x), px(r.min.y), px(r.max.x), px(r.max.y)]
        });
        // The surface in CSS pixels (points × zoom) and its density.
        let size = ctx.content_rect().size() * ctx.zoom_factor();
        let surface = (size.x.round() as u32, size.y.round() as u32, native);
        if state.surface != Some(surface) {
            state.surface = Some(surface);
            state.dirty = true;
            trace_dirty("surface");
            self.hub.to_all(serde_json::json!({"t": "surface", "w": surface.0, "h": surface.1, "dpr": surface.2}));
        }
        let (cursor, commands) = ctx.output(|o| (o.cursor_icon, o.commands.clone()));
        if state.cursor != Some(cursor) {
            state.cursor = Some(cursor);
            self.hub.to_controller(serde_json::json!({"t": "cursor", "css": super::input::css_cursor(cursor)}));
        }
        for command in commands {
            match command {
                egui::OutputCommand::CopyText(text) => self.hub.to_controller(serde_json::json!({"t": "clipboard", "s": text})),
                egui::OutputCommand::OpenUrl(open) => {
                    self.hub.to_controller(serde_json::json!({"t": "open_url", "url": open.url, "new_tab": open.new_tab}))
                }
                egui::OutputCommand::CopyImage(_) => {}
            }
        }
        let key = app.stream_doc_key();
        if state.doc != Some(key) {
            state.doc = Some(key);
            state.dirty = true;
            trace_dirty("doc");
            let mut doc = app.stream_doc();
            self.hub.lock().documents = doc.clone();
            doc["t"] = "doc".into();
            self.hub.to_all(doc);
        }
        let selection = app.stream_selection();
        if state.selection.as_ref() != Some(&selection) {
            self.hub.to_all(serde_json::json!({"t": "selection", "selection": selection}));
            state.selection = Some(selection);
            state.dirty = true;
            trace_dirty("selection");
        }
        let passes = app.automation().agent_input_passes();
        if passes != state.agent_passes {
            state.agent_passes = passes;
            state.agent_at = Some(Instant::now());
            state.dirty = true;
            trace_dirty("agent");
        }
        let agent_on = state.agent_at.is_some_and(|t| t.elapsed() < AGENT_LINGER);
        if agent_on != state.agent_on {
            state.agent_on = agent_on;
            self.hub.to_all(serde_json::json!({"t": "agent", "on": agent_on}));
        }
        if agent_on {
            ctx.request_repaint_after(AGENT_LINGER);
        }
        // Look again until two pictures agree.
        let moving = self.moving.swap(false, Ordering::Relaxed);
        if moving || state.last_shot.is_none_or(|t| t.elapsed() >= IDLE_LOOK) {
            trace_dirty(if moving { "moving" } else { "idle look" });
            state.dirty = true;
        }
        if state.shot_asked.is_some_and(|t| t.elapsed() > SHOT_TIMEOUT) {
            state.shot_asked = None;
        }
        if state.dirty && state.shot_asked.is_none() {
            let wait = state.last_shot.map_or(Duration::ZERO, |t| SHOT_PACE.saturating_sub(t.elapsed()));
            if wait.is_zero() {
                state.dirty = false;
                state.shot_asked = Some(Instant::now());
                state.last_shot = Some(Instant::now());
                if crate::desktop_loop::window_drawing() {
                    ctx.send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::UserData::new(MirrorShot)));
                } else {
                    // Asked of a window that draws nothing, it would never come:
                    // the desktop loop draws this pass off screen instead.
                    state.offscreen = true;
                    crate::desktop_loop::wake_loop();
                }
            } else {
                ctx.request_repaint_after(wait);
            }
        }
    }

    fn job(&self, job: Job) {
        let _ = self.frames.lock().unwrap_or_else(|e| e.into_inner()).send(job);
    }
}

/// The frames thread: owns the tiles, so diffing and encoding never hold up
/// the window. Sends a round per changed screenshot, per `Round`, and when
/// still tiles are due their sharp refresh.
fn frames(jobs: mpsc::Receiver<Job>, hub: &Hub, moving: &AtomicBool, ctx: &egui::Context) {
    let mut screen = Screen::default();
    // The settle time already given its round (`settles_at` keeps the last one).
    let mut settled: Option<Instant> = None;
    loop {
        // Wake for the next settle refresh, or (watched) for the idle look:
        // the window is asked for one pass, which takes the look.
        let settle = screen.settles_at().filter(|at| settled != Some(*at));
        let wait = settle.map_or(IDLE_LOOK, |at| at.saturating_duration_since(Instant::now()).min(IDLE_LOOK));
        let job = match jobs.recv_timeout(wait) {
            Ok(job) => Some(job),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(mpsc::RecvTimeoutError::Disconnected) => return,
        };
        match job {
            Some(Job::Shot(image, view, ppp)) => {
                let [w, h] = image.size;
                let mut rgba = Vec::with_capacity(w * h * 4);
                for p in &image.pixels {
                    rgba.extend_from_slice(&[p.r(), p.g(), p.b(), 255]);
                }
                *hub.surface.lock().unwrap() = (w as u32, h as u32, ppp);
                let changed = screen.update(w as u32, h as u32, rgba, view, Instant::now());
                if std::env::var_os("BREP_REPAINT_TRACE").is_some() {
                    eprintln!("mirror: shot {w}x{h} view {view:?}, {changed} tiles changed");
                }
                if changed > 0 {
                    moving.store(true, Ordering::Relaxed);
                    wake(ctx);
                }
                super::send_round(&screen, hub);
            }
            Some(Job::Round) => super::send_round(&screen, hub),
            None => {
                if settle.is_some_and(|at| at <= Instant::now()) {
                    settled = settle;
                    super::send_round(&screen, hub);
                } else if !hub.lock().clients.is_empty() {
                    wake(ctx);
                }
            }
        }
    }
}

/// Ask the window for a pass: a drawn one through egui, and the desktop loop
/// directly, which runs the pass itself while the window draws nothing
/// (minimised, or on a hidden workspace).
fn wake(ctx: &egui::Context) {
    ctx.request_repaint();
    crate::desktop_loop::wake_loop();
}

fn trace_dirty(reason: &str) {
    if std::env::var_os("BREP_REPAINT_TRACE").is_some() {
        eprintln!("mirror: dirty by {reason}");
    }
}
