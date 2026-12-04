//! Serialization shared by widget hit-rectangle publishers.

use eframe::egui;
use serde_json::{Map, Value};

/// Publish rectangles as `[left, top, width, height]` in egui points.
/// Iteration order is preserved; when keys repeat, the last rectangle wins.
pub(crate) fn hits_json<'a>(
    hits: impl IntoIterator<Item = (&'a String, &'a egui::Rect)>,
) -> String {
    let map: Map<String, Value> = hits
        .into_iter()
        .map(|(key, rect)| {
            (
                key.clone(),
                serde_json::json!([rect.min.x, rect.min.y, rect.width(), rect.height()]),
            )
        })
        .collect();
    Value::Object(map).to_string()
}

/// Every floating area on screen: the windows (egui `Order::Middle`) and the
/// modals, menus and popups (`Order::Foreground`), each as `[left, top, width,
/// height]` in egui points, sorted top to bottom, beside the screen rect:
/// `{"screen": [...], "windows": [[...], ...], "modals": [[...], ...]}`. A
/// phone-width check asserts every one lies inside the screen without each
/// dialog publishing a key of its own. Rects are the areas' last measured
/// size, which egui keeps for a frame after an area closes.
pub(crate) fn floating_areas_json(ctx: &egui::Context) -> String {
    let screen = ctx.content_rect();
    let (mut windows, mut modals) = (Vec::new(), Vec::new());
    ctx.memory(|m| {
        for layer in m.areas().visible_layer_ids() {
            let list = match layer.order {
                egui::Order::Middle => &mut windows,
                egui::Order::Foreground => &mut modals,
                _ => continue,
            };
            if let Some(rect) = m.area_rect(layer.id) {
                list.push(rect);
            }
        }
    });
    let json = |list: &mut Vec<egui::Rect>| {
        list.sort_by(|a, b| (a.min.y, a.min.x).partial_cmp(&(b.min.y, b.min.x)).unwrap_or(std::cmp::Ordering::Equal));
        list.iter().map(|r| serde_json::json!([r.min.x, r.min.y, r.width(), r.height()])).collect::<Vec<_>>()
    };
    serde_json::json!({
        "screen": [screen.min.x, screen.min.y, screen.width(), screen.height()],
        "windows": json(&mut windows),
        "modals": json(&mut modals),
    })
    .to_string()
}

