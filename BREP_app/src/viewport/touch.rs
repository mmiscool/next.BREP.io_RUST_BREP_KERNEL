//! Touch-only camera navigation. A single contact keeps the existing tap/drag
//! routing (including sketch tools and gizmos). Two contacts capture navigation
//! until ALL fingers lift; a leftover finger must never become a click or orbit.
use egui::{Event, Pos2, TouchDeviceId, TouchId, TouchPhase};

pub(crate) const TARGET: f32 = 44.0;
pub(super) const CURSOR_OFFSET: f64 = 36.0;


pub(crate) fn enabled(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<bool>(egui::Id::new("brep-touch-input"))).unwrap_or(false)
}

/// Below this window width (points) a layout is NARROW even with a mouse.
pub(crate) const NARROW_WIDTH: f32 = 650.0;

/// Touch input or a window narrower than [`NARROW_WIDTH`]: the layouts in
/// which the side panels would cover the view, so a dialog's reference pick
/// takes the view over (`panels::pick_bar`).
pub(crate) fn narrow(ctx: &egui::Context) -> bool {
    enabled(ctx) || ctx.content_rect().width() < NARROW_WIDTH
}

/// Whether the shell drew NO chrome this frame (a focused reference pick,
/// `panels::pick_bar`): the page's own full-screen button, which the toolbar
/// places, must not float over the view then.
pub(crate) fn set_chrome_hidden(ctx: &egui::Context, hidden: bool) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("brep-chrome-hidden"), hidden));
}

pub(crate) fn chrome_hidden(ctx: &egui::Context) -> bool {
    ctx.data(|d| d.get_temp::<bool>(egui::Id::new("brep-chrome-hidden"))).unwrap_or(false)
}

/// The page's full-screen button shows only beside the toolbar that places
/// it: never under a modal, never while the chrome is hidden.
#[cfg_attr(not(target_arch = "wasm32"), allow(dead_code))]
pub(crate) fn fullscreen_button_visible(ctx: &egui::Context) -> bool {
    !chrome_hidden(ctx) && ctx.memory(|m| m.top_modal_layer().is_none())
}

/// The compact (phone) layout: the browser's mobile policy in the web build,
/// and natively the streamed page's wish (`set_stream_touch`).
pub(crate) fn compact(ctx: &egui::Context) -> bool {
    enabled(ctx)
}

/// Below this short side (points), a compact layout is a PHONE (mobile
/// editing, 2026-12-06): the feature form is a bottom sheet. A tablet keeps the
/// form in the side drawer. The integrator's choice; the owner may move it.
pub(crate) const PHONE_SHORT_SIDE: f32 = 600.0;

/// The compact layout on a phone-sized screen ([`PHONE_SHORT_SIDE`]). Width
/// alone never selects it: the touch layout must already be on.
pub(crate) fn phone(ctx: &egui::Context) -> bool {
    let screen = ctx.content_rect();
    compact(ctx) && screen.width().min(screen.height()) < PHONE_SHORT_SIDE
}

/// A streamed session (`stream`): the controlling page asks for the touch
/// layout, as web/index.html's mobile policy asks for it in the web build.
#[cfg(not(target_arch = "wasm32"))]
pub(crate) fn set_stream_touch(ctx: &egui::Context, on: bool) {
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("brep-stream-touch"), on));
}

/// The STYLUS (mobile editing B6): whether a pen has been seen this session
/// and whether the pointer now driving the app is one. Once a pen has been
/// seen, the pen draws and selects and a finger navigates: a finger tap in a
/// sketch's draw tool places nothing and a finger drag orbits. A pen is a
/// precise pointer, so it picks with the mouse's radius and draws at its tip
/// (no lifted finger cursor). Pressure is not read. Fed by the browser
/// (`pointerType`, web/index.html), the streamed page (`pen` on its pointer
/// messages) and the automation pointer (`pointer_kind`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub(crate) struct Pen {
    pub seen: bool,
    pub active: bool,
}

impl Pen {
    /// A finger while a pen is around: it navigates and never draws.
    pub(crate) fn finger_navigates(self) -> bool {
        self.seen && !self.active
    }
}

pub(crate) fn pen(ctx: &egui::Context) -> Pen {
    ctx.data(|d| d.get_temp::<Pen>(egui::Id::new("brep-pen"))).unwrap_or_default()
}

/// The pointer now driving the app is a pen (`true`) or a finger or mouse.
/// The first pen marks the session as having one, for good.
pub(crate) fn note_pointer(ctx: &egui::Context, is_pen: bool) {
    let now = pen(ctx);
    let next = Pen { seen: now.seen || is_pen, active: is_pen };
    if next != now {
        ctx.data_mut(|d| d.insert_temp(egui::Id::new("brep-pen"), next));
    }
}

pub(crate) fn target_size(ctx: &egui::Context, desktop: egui::Vec2) -> egui::Vec2 {
    if enabled(ctx) { desktop.max(egui::Vec2::splat(TARGET)) } else { desktop }
}

pub(crate) fn text_edit_margin(ui: &egui::Ui) -> egui::Margin {
    // egui 0.35 currently ignores TextEdit.min_size.y. Padding must provide
    // the actual contact height; the desktop value is TextEdit's own default.
    let pad = if enabled(ui.ctx()) { ((TARGET - ui.text_style_height(&egui::TextStyle::Body)) * 0.5).ceil().max(2.0) as i8 } else { 2 };
    egui::Margin::symmetric(4, pad)
}

/// The browser's mobile policy selects the sizing layer. Desktop browser width
/// and touch hardware never opt in; web/index.html owns identity and URL override
/// (natively: the streamed page, through `set_stream_touch`).
pub(crate) fn prepare_browser_input(ui: &mut egui::Ui) {
    #[cfg(target_arch = "wasm32")]
    let active = web_sys::window().and_then(|w| w.document())
        .and_then(|d| d.document_element())
        .is_some_and(|e| e.has_attribute("data-brep-touch"));
    #[cfg(not(target_arch = "wasm32"))]
    let active = ui.ctx().data(|d| d.get_temp::<bool>(egui::Id::new("brep-stream-touch"))).unwrap_or(false);
    // The page's capture-phase pointer listener names the last pointer kind
    // (web/index.html: data-brep-pointer = pen | touch | mouse).
    #[cfg(target_arch = "wasm32")]
    if let Some(kind) = web_sys::window().and_then(|w| w.document()).and_then(|d| d.document_element()).and_then(|e| e.get_attribute("data-brep-pointer")) {
        note_pointer(ui.ctx(), kind == "pen");
    }
    apply_sizing(ui, active);
}

/// Shared browser seam for every focused egui text editor. egui already masks
/// password values before emitting widget output.
#[cfg(target_arch = "wasm32")]
pub(crate) fn publish_editor(ctx: &egui::Context) {
    use wasm_bindgen::{JsCast, JsValue};
    if !enabled(ctx) { return; }
    if let Some(rect) = ctx.data(|d| d.get_temp::<egui::Rect>(egui::Id::new("brep-mobile-fullscreen-slot"))) {
        if let Some(window) = web_sys::window() {
            if let Ok(callback) = js_sys::Reflect::get(window.as_ref(), &JsValue::from_str("__brepMobileFullscreenRect")) {
                if let Ok(callback) = callback.dyn_into::<js_sys::Function>() {
                    let zoom = ctx.zoom_factor();
                    let style = ctx.global_style();
                    let payload = serde_json::json!({ "x": rect.left() * zoom, "y": rect.top() * zoom,
                        "bg": style.visuals.widgets.inactive.bg_fill.to_array(), "fg": style.visuals.text_color().to_array(),
                        "visible": fullscreen_button_visible(ctx) }).to_string();
                    let _ = callback.call1(&JsValue::NULL, &JsValue::from_str(&payload));
                }
            }
        }
    }
    let focused = ctx.memory(|m| m.focused());
    let selection = focused.and_then(|id| egui::TextEdit::load_state(ctx, id))
        .and_then(|state| state.cursor.char_range()).map(|range| range.as_sorted_char_range());
    let payload = ctx.output(|output| {
        if output.ime.is_none() || focused.is_none() { return "null".to_string(); }
        let text = output.events.iter().rev().find_map(|event| event.widget_info().current_text_value.clone());
        let reopen = output.events.iter().any(|event| {
            event.widget_info().current_text_value.is_some() && matches!(event,
                egui::output::OutputEvent::Clicked(_) | egui::output::OutputEvent::DoubleClicked(_) |
                egui::output::OutputEvent::FocusGained(_))
        });
        serde_json::json!({ "id": format!("{:?}", focused.unwrap()), "text": text, "reopen": reopen,
            "selection": selection.map(|range| [range.start, range.end]) }).to_string()
    });
    let cache = egui::Id::new("brep-mobile-editor-output");
    if ctx.data(|d| d.get_temp::<String>(cache)).as_deref() == Some(&payload) { return; }
    if let Some(window) = web_sys::window() {
        if let Ok(callback) = js_sys::Reflect::get(window.as_ref(), &JsValue::from_str("__brepMobileEditor")) {
            if let Ok(callback) = callback.dyn_into::<js_sys::Function>() {
                if callback.call1(&JsValue::NULL, &JsValue::from_str(&payload)).is_ok() {
                    ctx.data_mut(|d| d.insert_temp(cache, payload));
                }
            }
        }
    }
}

fn apply_sizing(ui: &mut egui::Ui, active: bool) {
    let ctx = ui.ctx().clone();
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("brep-touch-input"), active));
    let key = egui::Id::new(("brep-touch-desktop-spacing", format!("{:?}", ctx.theme())));
    let saved = ctx.data(|d| d.get_temp::<egui::style::Spacing>(key));
    if active {
        let mut spacing = saved.unwrap_or_else(|| {
            let spacing = ctx.style_of(ctx.theme()).spacing.clone();
            ctx.data_mut(|d| d.insert_temp(key, spacing.clone()));
            spacing
        });
        spacing.interact_size = spacing.interact_size.max(egui::Vec2::splat(TARGET));
        spacing.button_padding.x = spacing.button_padding.x.max(14.0);
        spacing.item_spacing.y = spacing.item_spacing.y.max(6.0);
        spacing.slider_width = spacing.slider_width.max(120.0);
        spacing.scroll.bar_width = spacing.scroll.bar_width.max(16.0);
        ctx.style_mut_of(ctx.theme(), |style| style.spacing = spacing.clone());
        *ui.spacing_mut() = spacing;
    } else if let Some(spacing) = saved {
        ctx.style_mut_of(ctx.theme(), |style| style.spacing = spacing.clone());
        *ui.spacing_mut() = spacing;
        ctx.data_mut(|d| d.remove::<egui::style::Spacing>(key));
    }
}

/// Broaden the app's handle acquisition without changing engine/render defaults.
/// The caller retains this offset for the whole drag so acquisition never jumps.
pub(super) fn handle_target(state: &brep_render::engine_state::EngineState, x: f64, y: f64) -> Option<(f64, f64)> {
    let mut points: Vec<(f64, f64)> = state.transform_handle_points().into_iter().map(|(_, p)| p).collect();
    points.extend(state.transform_gizmo_anchor());
    points.extend(state.dimension_handle_points().into_iter().map(|(_, p)| p));
    points.extend(state.dimension_origin_points().into_iter().map(|(_, p)| p));
    if let Ok(serde_json::Value::Object(handles)) = serde_json::from_str(&state.constraint_handle_points_json()) {
        points.extend(handles.values().filter_map(|p| Some((p[0].as_f64()?, p[1].as_f64()?))));
    }
    points.into_iter().filter_map(|p| {
        let d = (p.0 - x).hypot(p.1 - y);
        (d <= f64::from(TARGET) * 0.5).then_some((d, p))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, p)| p)
}

/// The visible cursor leads a drawing finger, then snaps to the nearest visible
/// solved point. All tolerances are screen pixels, independent of model scale.
pub(super) fn sketch_target(state: &brep_render::engine_state::EngineState, x: f64, y: f64, drawing: bool) -> (f64, f64) {
    let y = if drawing { (y - CURSOR_OFFSET).clamp(0.0, state.camera.height.max(0.0)) } else { y };
    let Some(session) = state.sketch_edit_session() else { return (x, y) };
    session.doc.points.iter().filter_map(|p| {
        let world = session.plane.to_world(p.x, p.y);
        if !state.camera.label_anchor_visible(world) { return None; }
        let (sx, sy, _) = state.camera.project(world);
        let distance = (sx - x).hypot(sy - y);
        (distance <= f64::from(TARGET) * 0.5).then_some((distance, (sx, sy)))
    }).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, p)| p).unwrap_or((x, y))
}

#[derive(Clone, Copy)]
struct Contact {
    device: TouchDeviceId,
    id: TouchId,
    pos: Pos2,
    admitted: bool,
}

/// How far two fingers must turn together (radians, about 12 degrees) before a
/// twist rolls the view. A pinch or a two-finger pan turns the fingers' line a
/// little by accident; under this nothing rolls, and once past it the roll
/// follows every later turn of the gesture (the dead zone itself is not
/// applied, so the view does not jump when the roll starts).
pub(super) const TWIST_DEAD_ZONE: f32 = 0.21;

/// Fingers closer than this (points) give no reliable angle: the turn between
/// such frames is not counted (as their spread is not, for a pinch).
const TWIST_MIN_SPAN: f32 = 24.0;

#[derive(Default)]
pub(super) struct TouchNavigation {
    contacts: Vec<Contact>,
    captured: bool,
    /// The fingers' turn so far in this gesture while it is still inside
    /// [`TWIST_DEAD_ZONE`] (radians, screen y down: clockwise positive).
    twist: f32,
    /// The gesture's turn passed the dead zone: every later turn rolls.
    rolling: bool,
    last_frame: Option<(u64, bool)>,
    /// Whether the window had focus last frame. Only LOSING focus ends a
    /// gesture (its releases may go elsewhere): a window that never had it
    /// still takes touches. winit starts unfocused and an X11 session with
    /// no window manager never focuses it, so a level test dropped every
    /// contact each frame there and a pinch never moved the camera.
    had_focus: bool,
}

#[derive(Default)]
pub(super) struct TouchFrame {
    pub suppress_pointer: bool,
    pub started: bool,
    pub motion: Option<(Pos2, Pos2, f64)>,
    /// A two-finger twist this frame, once the gesture is past the dead zone:
    /// the fingers' midpoint and their turn in radians (screen y down, so
    /// clockwise is positive).
    pub roll: Option<(Pos2, f32)>,
}

impl TouchNavigation {
    /// egui can lay out the same frame more than once. Consume motion once,
    /// while retaining pointer suppression on every pass, including release.
    pub fn update_for_frame(
        &mut self,
        frame: u64,
        events: &[Event],
        focused: bool,
        any_touches: bool,
        admit: impl Fn(Pos2) -> bool,
    ) -> TouchFrame {
        if let Some((previous, suppressed)) = self.last_frame {
            if previous == frame {
                return TouchFrame {
                    suppress_pointer: suppressed,
                    ..Default::default()
                };
            }
            if previous + 1 != frame {
                // A hidden/docked viewport may have missed touch releases.
                *self = Self { had_focus: self.had_focus, ..Self::default() };
            }
        }
        let result = self.update(events, focused, any_touches, admit);
        self.last_frame = Some((frame, result.suppress_pointer));
        result
    }

    fn pair(&self) -> Option<(Pos2, f32)> {
        let [a, b] = self.contacts.as_slice() else {
            return None;
        };
        if !a.admitted || !b.admitted || a.device != b.device {
            return None;
        }
        Some((a.pos + (b.pos - a.pos) * 0.5, a.pos.distance(b.pos)))
    }

    /// The line from the first held finger to the second, when [`Self::pair`] holds.
    fn pair_line(&self) -> Option<egui::Vec2> {
        self.pair()?;
        let [a, b] = self.contacts.as_slice() else { return None };
        Some(b.pos - a.pos)
    }

    /// Count one frame's turn of the fingers' line from `from` to `to`; the
    /// roll to apply, if the gesture is past [`TWIST_DEAD_ZONE`].
    fn twist_step(&mut self, from: egui::Vec2, to: egui::Vec2) -> Option<f32> {
        if from.length() < TWIST_MIN_SPAN || to.length() < TWIST_MIN_SPAN {
            return None;
        }
        let turn = (from.x * to.y - from.y * to.x).atan2(from.x * to.x + from.y * to.y);
        if !turn.is_finite() || turn == 0.0 {
            return None;
        }
        if self.rolling {
            return Some(turn);
        }
        self.twist += turn;
        if self.twist.abs() >= TWIST_DEAD_ZONE {
            self.rolling = true;
        }
        None
    }

    pub fn update(
        &mut self,
        events: &[Event],
        focused: bool,
        any_touches: bool,
        admit: impl Fn(Pos2) -> bool,
    ) -> TouchFrame {
        let mut result = TouchFrame {
            suppress_pointer: self.captured,
            ..Default::default()
        };
        let lost_focus = !focused
            && (self.had_focus || events.iter().any(|e| matches!(e, Event::WindowFocused(false))));
        self.had_focus = focused;
        if lost_focus {
            result.started = self.contacts.iter().any(|c| c.admitted);
            result.suppress_pointer |= result.started;
            *self = Self::default();
            return result;
        }
        let before = self.pair();
        let line_before = self.pair_line();
        let mut membership_changed = false;
        for event in events {
            let Event::Touch {
                device_id,
                id,
                phase,
                pos,
                ..
            } = *event
            else {
                continue;
            };
            let index = self
                .contacts
                .iter()
                .position(|c| c.device == device_id && c.id == id);
            match phase {
                TouchPhase::Start => {
                    membership_changed = true;
                    if index.is_none() {
                        self.contacts.push(Contact {
                            device: device_id,
                            id,
                            pos,
                            admitted: pos.is_finite() && admit(pos),
                        });
                    }
                    // Latch even when both fingers start and end in one frame.
                    if self.pair().is_some() && !self.captured {
                        self.captured = true;
                        result.started = true;
                        result.suppress_pointer = true;
                    }
                }
                TouchPhase::Move => {
                    if let Some(index) = index {
                        if pos.is_finite() {
                            self.contacts[index].pos = pos;
                        }
                    }
                }
                TouchPhase::End | TouchPhase::Cancel => {
                    membership_changed = true;
                    if let Some(index) = index {
                        if phase == TouchPhase::Cancel && self.contacts[index].admitted {
                            // Some backends send no synthetic mouse-up on cancel.
                            // Close even a single-finger camera/tool capture.
                            result.started = true;
                            result.suppress_pointer = true;
                            self.captured = true;
                        }
                        self.contacts.remove(index);
                    }
                }
            }
        }
        if self.captured && !membership_changed {
            if let (Some((from, old_distance)), Some((to, distance))) = (before, self.pair()) {
                // Nearly coincident fingers have no reliable scale. Keep panning,
                // then establish a new baseline before accepting pinch ratios.
                let scale = if old_distance >= 4.0 && distance >= 4.0 {
                    f64::from(distance) / f64::from(old_distance)
                } else {
                    1.0
                };
                if from != to || scale != 1.0 {
                    result.motion = Some((from, to, scale));
                }
                if let (Some(a), Some(b)) = (line_before, self.pair_line()) {
                    if let Some(turn) = self.twist_step(a, b) {
                        result.roll = Some((to, turn));
                    }
                }
            }
        }
        // Also recover if the viewport was hidden when the release arrived.
        if !any_touches || self.contacts.is_empty() {
            *self = Self { had_focus: self.had_focus, ..Self::default() };
        }
        result
    }
}

/// When a finger went down and came up, for the presses this pass handles, in
/// egui's time. An app too busy to draw takes a tap late, and egui stamps it
/// with the pass that takes it; whoever received the touch knows better.
#[derive(Clone, Copy, Default)]
struct FingerTimes {
    down: Option<f64>,
    up: Option<f64>,
}

/// A moment on the clock touches are timed by: in a browser, seconds on
/// `performance.now()`'s clock, which is egui's.
#[cfg(target_arch = "wasm32")]
type Moment = f64;
#[cfg(not(target_arch = "wasm32"))]
type Moment = std::time::Instant;

thread_local! {
    /// The last finger down and the last finger up not yet taken by a pass.
    static FINGER: std::cell::Cell<(Option<Moment>, Option<Moment>)> = const { std::cell::Cell::new((None, None)) };
}

/// A finger went down, or came up, at `at`. Called on the thread that runs the
/// passes, by whoever received the touch: the page, the desktop event loop or
/// the stream.
pub(crate) fn note_finger(down: bool, at: Moment) {
    FINGER.with(|finger| {
        let (pressed, released) = finger.get();
        finger.set(if down { (Some(at), released) } else { (pressed, Some(at)) });
    });
}

/// Keep the browser's own time of every touch. Called once, as the page starts;
/// it listens in the capture phase because the canvas stops the events.
#[cfg(target_arch = "wasm32")]
pub(crate) fn listen_for_finger_times(document: &web_sys::Document) -> Result<(), wasm_bindgen::JsValue> {
    use wasm_bindgen::{closure::Closure, JsCast};
    for (name, down) in [("touchstart", true), ("touchend", false)] {
        let keep = Closure::<dyn FnMut(web_sys::Event)>::new(move |event: web_sys::Event| {
            note_finger(down, event.time_stamp() / 1000.0);
        });
        document.add_event_listener_with_callback_and_bool(name, keep.as_ref().unchecked_ref(), true)?;
        keep.forget();
    }
    Ok(())
}

/// Hand this pass the finger times that came with its touches. Called by the
/// app's `raw_input_hook`. A pass without touches leaves them for the one that
/// has them.
pub(crate) fn take_finger_times(ctx: &egui::Context, raw: &egui::RawInput) {
    let touched = raw.events.iter().any(|event| matches!(event, Event::Touch { .. }));
    let (down, up) = if touched { FINGER.with(std::cell::Cell::take) } else { (None, None) };
    #[cfg(target_arch = "wasm32")]
    let time = |at: Moment| Some(at);
    #[cfg(not(target_arch = "wasm32"))]
    let time = |at: Moment| raw.time.map(|now| now - at.elapsed().as_secs_f64());
    let times = FingerTimes { down: down.and_then(time), up: up.and_then(time) };
    ctx.data_mut(|d| d.insert_temp(egui::Id::new("brep-finger-times"), times));
}

/// The longest (seconds) a busy app is believed to sit on a touch.
pub(crate) const LATEST_TOUCH: f64 = 10.0;

/// Tells the second tap of a double tap on a folder from a tap of its own. One
/// tap enters a folder, and the second lands on whatever row the folder draws
/// under the finger: it must not select or open that.
#[derive(Clone, Copy, Default)]
pub(crate) struct FolderTaps {
    pressed: Option<f64>,
    released: Option<f64>,
    /// The tap that changed the folder: when it was released, and the pass
    /// that took it.
    entered: Option<(f64, f64)>,
    /// The first pass after that one, which draws the new folder.
    drawn: Option<f64>,
}

impl FolderTaps {
    /// Take this pass's presses. Call it once a pass, before the rows.
    pub(crate) fn note(&mut self, ctx: &egui::Context) {
        let times = ctx.data(|d| d.get_temp::<FingerTimes>(egui::Id::new("brep-finger-times"))).unwrap_or_default();
        let (now, pressed, released) = ctx.input(|i| (i.time, i.pointer.any_pressed(), i.pointer.any_released()));
        self.note_at(now, pressed.then(|| times.down.unwrap_or(now)), released.then(|| times.up.unwrap_or(now)));
    }

    fn note_at(&mut self, now: f64, pressed: Option<f64>, released: Option<f64>) {
        // A time after the pass, or long before it, is from a browser whose
        // event clock is not the page's: go by the pass.
        let real = |at: f64| if at <= now && now - at < LATEST_TOUCH { at } else { now };
        self.pressed = pressed.map(real).or(self.pressed);
        self.released = released.map(real).or(self.released);
        if self.drawn.is_none() && self.entered.is_some_and(|(_, taken)| now > taken) {
            self.drawn = Some(now);
        }
    }

    /// The tap being handled changed the folder.
    pub(crate) fn entered(&mut self, ctx: &egui::Context) {
        self.entered_at(ctx.input(|i| i.time));
    }

    fn entered_at(&mut self, now: f64) {
        self.entered = Some((self.released.unwrap_or(now), now));
        self.drawn = None;
    }

    /// Whether the tap being handled was meant for the folder just left: the
    /// finger pressed within egui's double-click delay of the tap that entered,
    /// or before the new folder was drawn.
    pub(crate) fn is_second_of_double_tap(&self, ctx: &egui::Context) -> bool {
        self.is_second(ctx.options(|o| o.input_options.max_double_click_delay))
    }

    fn is_second(&self, delay: f64) -> bool {
        let (Some((entered, _)), Some(pressed)) = (self.entered, self.pressed) else { return false };
        pressed - entered <= delay || self.drawn.is_none_or(|drawn| pressed < drawn)
    }
}

