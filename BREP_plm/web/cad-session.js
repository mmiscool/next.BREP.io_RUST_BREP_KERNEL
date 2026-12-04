// A CAD session that runs on the PLM server, shown in this page
// (BREP_plm src/api/cad_sessions.rs). The session's own stream client
// (stream.js) draws it and sends every interaction back. The page holds no
// token: the PLM checks this browser's sign-in and adds the session's token
// on its way to the session, so nothing secret is in this page.

const $ = (id) => document.getElementById(id);
const match = location.pathname.match(/^\/cad\/s\/([^/]+)\//);
const id = match ? match[1] : '';
const base = `/cad/s/${id}`;
let csrf = '';
let session = null;
let closing = false;

function notice(text) {
  $('notice-text').textContent = text;
  $('notice').hidden = false;
}

// Why the session is gone, in the server's words, when it can say.
async function explainClose() {
  try {
    const response = await fetch(`/api/cad/sessions/${encodeURIComponent(id)}`, { credentials: 'same-origin' });
    const answer = await response.json();
    if (answer.ended) return notice(answer.ended);
    if (!response.ok) return notice('This CAD session has ended. Open the part again from the PLM.');
    return false;
  } catch {
    return notice('The PLM server cannot be reached.');
  }
}

async function start() {
  try {
    const me = await (await fetch('/api/me', { credentials: 'same-origin' })).json();
    csrf = me.csrf || '';
  } catch { /* the close button then says why it cannot */ }
  let module;
  try {
    module = await import(`${base}/stream.js`);
  } catch {
    await explainClose();
    return;
  }
  const url = `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${base}/ws`;
  session = module.connect({ url, token: null, canvas: $('screen'), role: 'control' });
  window.brepStream = session;
  session
    .on('ready', () => { $('notice').hidden = true; session.focus(); })
    .on('role', ({ role }) => {
      $('role').hidden = role === 'control';
      $('take').hidden = role === 'control';
      if (role === 'control') session.focus();
    })
    .on('doc', ({ title, dirty }) => {
      $('doc').textContent = `${title || ''}${dirty ? ' •' : ''}`;
      document.title = `${title || 'CAD session'} — next.BREP.io PLM`;
    })
    .on('agent', ({ on }) => { $('agent').hidden = !on; })
    .on('download', ({ id: offered, name }) => {
      session.download(offered, name).catch((e) => console.warn('download', e));
    })
    .on('error', (e) => { if (e.code === 'auth') explainClose(); })
    .on('close', async () => {
      if (closing) return;
      // The stream reconnects on its own; a session that ended does not come back.
      const gone = await explainClose();
      if (gone !== false) session.close();
    });
}

$('take').addEventListener('click', () => session && session.takeControl());
$('close').addEventListener('click', async () => {
  if (!confirm('Close this CAD session? Save first: unsaved work in it is lost.')) return;
  closing = true;
  if (session) session.close();
  try {
    const response = await fetch(`/api/cad/sessions/${encodeURIComponent(id)}`, {
      method: 'DELETE', credentials: 'same-origin', headers: { 'X-CSRF-Token': csrf },
    });
    if (!response.ok) throw new Error((await response.json()).error || response.statusText);
    notice('The CAD session is closed.');
  } catch (error) {
    notice(`Could not close the session: ${error.message}`);
  }
});

start();
