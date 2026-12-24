// BREP remote GUI stream client, protocol v1.
// Dependency-free ES module: connect({url, token, canvas, role}) draws the session into
// `canvas` and sends every interaction on it back.

const PROTOCOL = 1;

// The phone/tablet layout, decided as the web build decides it
// (BREP_app/web/index.html): the browser's identity, or ?mobile=1 / ?mobile=0
// on the page's address. Width or a coarse pointer alone never switch a
// desktop browser into it.
export function mobileBrowser(search = location.search, nav = navigator) {
  const override = new URLSearchParams(search).get("mobile");
  if (override !== null) return !["0", "false", "off"].includes(override.toLowerCase());
  return nav.userAgentData?.mobile === true ||
    /Android|iPhone|iPad|iPod/i.test(nav.userAgent || "") ||
    (nav.platform === "MacIntel" && nav.maxTouchPoints > 1);
}

function mods(e) {
  return { c: !!e.ctrlKey, s: !!e.shiftKey, a: !!e.altKey, m: !!e.metaKey };
}

export function connect({ url, token, canvas, role = "control", onEvent, touch = mobileBrowser() } = {}) {
  if (!canvas) throw new Error("connect: canvas is required");
  const listeners = new Map();
  const emit = (type, detail) => {
    (listeners.get(type) || []).forEach((fn) => fn(detail));
    if (onEvent) onEvent(type, detail);
  };
  const g = canvas.getContext("2d");
  const stats = { frames: 0, bytes: 0, lastSeq: 0 };
  let ws = null;
  let closed = false;
  let myRole = role;
  let backoff = 250;
  // Frames are decoded concurrently but drawn strictly in order, each one whole.
  let drawChain = Promise.resolve();

  // A hidden textarea holds keyboard focus so IME and paste work.
  const ime = document.createElement("textarea");
  ime.setAttribute("autocapitalize", "off");
  ime.setAttribute("autocomplete", "off");
  ime.setAttribute("spellcheck", "false");
  Object.assign(ime.style, { position: "fixed", left: "0px", top: "0px", width: "1px", height: "1px", opacity: "0", border: "0", padding: "0", resize: "none", pointerEvents: "none" });
  // On a phone the on-screen keyboard shows only while the session has a
  // text field focused (`ime_area`), not on every tap: the textarea keeps
  // focus but asks for no keyboard until then.
  if (touch) {
    ime.inputMode = "none";
    if ("virtualKeyboardPolicy" in ime) ime.virtualKeyboardPolicy = "manual";
  }
  document.body.appendChild(ime);
  let composing = false;
  let typing = false;
  // The session has a text field focused (its last `ime_area` had a place).
  let fieldFocused = false;
  const keyboard = (on) => {
    // A blur clears `typing` but leaves the input mode: compare both, so a
    // field left after a blur still puts the keyboard away.
    if (!touch || (on === typing && ime.inputMode === (on ? "text" : "none"))) return;
    typing = on;
    ime.inputMode = on ? "text" : "none";
    const vk = navigator.virtualKeyboard;
    if (on) {
      // The tap that focused the field is still the page's user activation:
      // focusing again raises the keyboard where `show` is missing.
      if (document.activeElement !== ime) ime.focus({ preventScroll: true });
      if (vk && vk.show) vk.show(); else { ime.blur(); ime.focus({ preventScroll: true }); }
    } else if (vk && vk.hide) {
      vk.hide();
    }
  };

  const send = (msg) => {
    if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg));
  };
  const control = () => myRole === "control";
  const cssSize = () => {
    const r = canvas.parentElement ? canvas.parentElement.getBoundingClientRect() : canvas.getBoundingClientRect();
    return { w: Math.max(64, Math.floor(r.width)), h: Math.max(64, Math.floor(r.height)), dpr: window.devicePixelRatio || 1 };
  };
  // The session's density: what the controller last asked for.
  let ppp = window.devicePixelRatio || 1;
  // Page CSS px -> session points (equal unless the frame is drawn scaled).
  const pos = (e) => {
    const r = canvas.getBoundingClientRect();
    const k = canvas.width ? canvas.width / ppp / Math.max(1, r.width) : 1;
    const kh = canvas.height ? canvas.height / ppp / Math.max(1, r.height) : 1;
    return { x: (e.clientX - r.left) * k, y: (e.clientY - r.top) * kh };
  };
  const sendResize = () => {
    const s = cssSize();
    ppp = s.dpr;
    send({ t: "resize", ...s, touch });
  };

  async function onFrame(buf) {
    const dv = new DataView(buf);
    if (dv.getUint8(0) !== 1) return;
    const keyframe = (dv.getUint8(1) & 1) === 1;
    const n = dv.getUint16(2, true);
    const seq = dv.getUint32(4, true);
    const w = dv.getUint16(8, true);
    const h = dv.getUint16(10, true);
    let off = 12;
    const tiles = [];
    for (let i = 0; i < n; i++) {
      const x = dv.getUint16(off, true), y = dv.getUint16(off + 2, true);
      const tw = dv.getUint16(off + 4, true), th = dv.getUint16(off + 6, true);
      const codec = dv.getUint8(off + 8);
      const len = dv.getUint32(off + 10, true);
      off += 14;
      const blob = new Blob([new Uint8Array(buf, off, len)], { type: codec === 2 ? "image/jpeg" : "image/png" });
      off += len;
      tiles.push({ x, y, tw, th, bitmap: createImageBitmap(blob) });
    }
    stats.bytes += buf.byteLength;
    const decoded = Promise.all(tiles.map((t) => t.bitmap));
    drawChain = drawChain.then(async () => {
      const bitmaps = await decoded;
      if (canvas.width !== w || canvas.height !== h) {
        canvas.width = w;
        canvas.height = h;
      }
      tiles.forEach((t, i) => {
        g.drawImage(bitmaps[i], t.x, t.y);
        bitmaps[i].close && bitmaps[i].close();
      });
      stats.frames++;
      stats.lastSeq = seq;
      send({ t: "ack", seq });
      emit("frame", { seq, keyframe, tiles: n, w, h });
    }).catch((e) => console.warn("brep-stream: frame", e));
  }

  function onControl(msg) {
    switch (msg.t) {
      case "welcome":
        backoff = 250;
        myRole = msg.role;
        if (msg.role !== "control" && msg.ppp) ppp = msg.ppp;
        emit("ready", msg);
        emit("role", { role: myRole });
        if (control()) sendResize();
        break;
      case "role":
        myRole = msg.role;
        emit("role", { role: myRole });
        if (control()) sendResize();
        break;
      case "cursor":
        canvas.style.cursor = msg.css;
        break;
      case "clipboard":
        if (navigator.clipboard && navigator.clipboard.writeText) navigator.clipboard.writeText(msg.s).catch(() => {});
        emit("clipboard", { text: msg.s });
        break;
      case "layout":
        // The session draws the compact (touch) layout, or the desktop one.
        stats.compact = msg.compact;
        emit("layout", msg);
        break;
      case "open_url":
        window.open(msg.url, "_blank", "noopener");
        break;
      case "ime_area": {
        const r = canvas.getBoundingClientRect();
        if (msg.x !== undefined) Object.assign(ime.style, { left: `${r.left + msg.x}px`, top: `${r.top + msg.y + msg.h}px` });
        fieldFocused = msg.x !== undefined;
        keyboard(fieldFocused);
        break;
      }
      case "upload": {
        // The head of the upload queue was accepted: its bytes go by POST.
        const head = uploads.shift();
        if (head) postUpload(head, msg.id);
        break;
      }
      case "error":
        if (msg.code === "upload" && uploads.length) {
          // Refused: the upload's promise says why (a dropped file's refusal is emitted by the drop).
          uploads.shift().reject(new Error(msg.msg));
          pumpUploads();
          break;
        }
        emit("error", msg);
        if (msg.code === "auth" || msg.code === "version") closed = true;
        break;
      default:
        emit(msg.t, msg);
    }
  }

  function open() {
    const { w, h, dpr } = cssSize();
    ws = new WebSocket(url);
    ws.binaryType = "arraybuffer";
    ws.onopen = () => ws.send(JSON.stringify({ t: "hello", v: PROTOCOL, token: token || "", role, w, h, dpr, touch }));
    ws.onmessage = (ev) => {
      if (typeof ev.data === "string") onControl(JSON.parse(ev.data));
      else onFrame(ev.data);
    };
    ws.onclose = () => {
      // An announced upload dies with its socket: refuse what waits, so a
      // reconnected page starts a fresh queue.
      for (const item of uploads.splice(0)) item.reject(new Error("the connection closed"));
      announcing = null;
      emit("close", {});
      if (!closed) {
        setTimeout(open, backoff);
        backoff = Math.min(backoff * 2, 5000);
      }
    };
  }

  // ---- files ---------------------------------------------------------------
  // HTTP beside the socket (/stream/ws -> /stream): file bytes never queue input.
  const httpBase = url.replace(/^ws/, "http").replace(/\/ws(\?.*)?$/, "");
  // No token: a proxy in front holds it and adds it (the PLM's CAD sessions),
  // so the page sends no Authorization of its own.
  const auth = token ? { Authorization: `Bearer ${token}` } : {};
  // Uploads go one at a time: the server answers each `drop` in order.
  const uploads = [];
  let announcing = null;
  function pumpUploads() {
    announcing = uploads[0] || null;
    if (announcing) send({ t: "drop", name: announcing.file.name, size: announcing.file.size });
  }
  function postUpload(item, id) {
    fetch(`${httpBase}/uploads/${id}`, { method: "POST", headers: auth, body: item.file })
      .then(async (r) => { if (!r.ok) throw new Error(await r.text()); return r.json(); })
      .then(item.resolve, item.reject)
      .finally(pumpUploads);
  }
  function upload(file) {
    return new Promise((resolve, reject) => {
      if (!control()) return reject(new Error("only the controlling page uploads"));
      uploads.push({ file, resolve, reject });
      if (uploads.length === 1 && !announcing) pumpUploads();
    });
  }
  // Fetch an offered export with the token in a header (never in a URL), then save it.
  async function download(id, name) {
    const r = await fetch(`${httpBase}/downloads/${id}`, { headers: auth });
    if (!r.ok) throw new Error(await r.text());
    const blob = await r.blob();
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = name || "download";
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 10000);
    return blob.size;
  }
  canvas.addEventListener("dragover", (e) => { if (control()) e.preventDefault(); });
  canvas.addEventListener("drop", (e) => {
    if (!control()) return;
    e.preventDefault();
    for (const file of e.dataTransfer ? e.dataTransfer.files : []) {
      upload(file).catch((err) => emit("error", { code: "upload", name: file.name, msg: String(err.message || err) }));
    }
  });

  // ---- input -------------------------------------------------------------
  const buttons = { 0: 0, 2: 1, 1: 2, 3: 3, 4: 4 };
  canvas.style.touchAction = "none";
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointermove", (e) => {
    if (!control()) return;
    if (e.pointerType === "touch") return sendTouch(e, "move");
    const events = e.getCoalescedEvents ? e.getCoalescedEvents() : [e];
    const last = events[events.length - 1] || e;
    send({ t: "pm", ...pos(last), ...pen(e) });
  });
  canvas.addEventListener("pointerdown", (e) => {
    if (!control()) return;
    ime.focus({ preventScroll: true });
    canvas.setPointerCapture(e.pointerId);
    if (e.pointerType === "touch") return sendTouch(e, "start");
    e.preventDefault();
    send({ t: "pb", ...pos(e), b: buttons[e.button] ?? 0, down: true, mods: mods(e), ...pen(e) });
  });
  canvas.addEventListener("pointerup", (e) => {
    if (!control()) return;
    if (e.pointerType === "touch") {
      // The keyboard was closed by hand while the field kept its focus: a tap
      // (a user gesture, which a phone needs) brings it back.
      if (fieldFocused && !typing) keyboard(true);
      return sendTouch(e, "end");
    }
    send({ t: "pb", ...pos(e), b: buttons[e.button] ?? 0, down: false, mods: mods(e), ...pen(e) });
  });
  canvas.addEventListener("pointercancel", (e) => {
    if (control() && e.pointerType === "touch") sendTouch(e, "cancel");
  });
  canvas.addEventListener("pointerleave", (e) => {
    if (control() && e.pointerType !== "touch") send({ t: "leave" });
  });
  // A stylus: the session lets the pen draw and a finger navigate (B6).
  function pen(e) {
    return e.pointerType === "pen" ? { pen: true } : {};
  }
  function sendTouch(e, phase) {
    send({ t: "touch", id: e.pointerId, phase, ...pos(e), force: e.pressure || null, ms: e.timeStamp });
  }
  canvas.addEventListener("wheel", (e) => {
    if (!control()) return;
    e.preventDefault();
    send({ t: "wheel", dx: e.deltaX, dy: e.deltaY, mode: e.deltaMode, mods: mods(e) });
  }, { passive: false });

  ime.addEventListener("keydown", (e) => {
    // keyCode 229: the key that starts an IME composition; the browser must keep it.
    if (!control() || composing || e.isComposing || e.keyCode === 229) return;
    send({ t: "key", key: e.key, code: e.code, down: true, repeat: e.repeat, mods: mods(e) });
    const printable = e.key.length === 1 || (e.key.length === 2 && e.key.codePointAt(0) > 0xffff);
    if (printable && !e.ctrlKey && !e.metaKey) send({ t: "text", s: e.key });
    // Keep the browser from acting on keys the session takes, but let paste reach the textarea.
    const paste = (e.ctrlKey || e.metaKey) && (e.key === "v" || e.key === "V");
    if (!paste) e.preventDefault();
  });
  ime.addEventListener("keyup", (e) => {
    if (!control() || composing) return;
    send({ t: "key", key: e.key, code: e.code, down: false, mods: mods(e) });
  });
  ime.addEventListener("compositionstart", () => { composing = true; send({ t: "ime", phase: "start" }); });
  ime.addEventListener("compositionupdate", (e) => send({ t: "ime", phase: "update", s: e.data || "" }));
  ime.addEventListener("compositionend", (e) => {
    composing = false;
    send({ t: "ime", phase: "commit", s: e.data || "" });
    ime.value = "";
  });
  ime.addEventListener("paste", (e) => {
    e.preventDefault();
    const s = e.clipboardData ? e.clipboardData.getData("text/plain") : "";
    if (control() && s) send({ t: "paste", s });
  });
  // A soft keyboard often sends no usable keydown (key "Unidentified", code
  // 229): its typing arrives as input. Keys the keydown handler took never
  // get here (it prevented them), so nothing is sent twice.
  ime.addEventListener("beforeinput", (e) => {
    if (!control() || composing || e.isComposing) return;
    const press = (key) => {
      send({ t: "key", key, code: key, down: true, mods: mods(e) });
      send({ t: "key", key, code: key, down: false, mods: mods(e) });
    };
    if (e.inputType === "insertText" && e.data) send({ t: "text", s: e.data });
    else if (e.inputType === "deleteContentBackward") press("Backspace");
    else if (e.inputType === "deleteContentForward") press("Delete");
    else if (e.inputType === "insertLineBreak" || e.inputType === "insertParagraph") press("Enter");
    else return;
    e.preventDefault();
  });
  ime.addEventListener("input", () => { if (!composing) ime.value = ""; });
  // A phone's keyboard closing blurs the textarea; the session keeps its
  // field focused (as a desktop window keeps focus while typing elsewhere
  // on the page would not).
  ime.addEventListener("focus", () => { if (!touch) send({ t: "focus", on: true }); });
  ime.addEventListener("blur", () => {
    if (!touch) send({ t: "focus", on: false });
    else typing = false;
  });

  let resizeTimer = 0;
  const ro = new ResizeObserver(() => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(() => { if (control()) sendResize(); }, 50);
  });
  ro.observe(canvas.parentElement || canvas);

  open();
  return {
    on(type, fn) { if (!listeners.has(type)) listeners.set(type, []); listeners.get(type).push(fn); return this; },
    takeControl() { send({ t: "take_control" }); },
    quality(jpeg) { send({ t: "quality", jpeg }); },
    upload,
    download,
    focus() { ime.focus({ preventScroll: true }); },
    get role() { return myRole; },
    get touch() { return touch; },
    stats,
    close() { closed = true; ro.disconnect(); ime.remove(); if (ws) ws.close(); },
  };
}
