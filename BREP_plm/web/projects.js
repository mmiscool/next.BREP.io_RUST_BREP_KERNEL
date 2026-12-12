// Projects: the list (`#/projects`) and one project's page (`#/projects/<id>`).
// Loaded after app.js and uses its helpers (`api`, `act`, `escape`, `$`, `me`).
//
// As everywhere on this page, the server decides what may be done: the
// project answers `may_manage` and `may_link`, and the page only hides what
// the server would refuse.

'use strict';

const Projects = (() => {
  let current = null;      // the open project, as the server answered it
  let workspace = null;    // its workspace status
  let picked = null;       // the part chosen in the add-link search
  let searchTimer = null;

  const when = (t) => (t ? new Date(t * 1000).toLocaleString() : '');
  const who = (p) => escape(p.display_name || p.username || p.user_id);

  async function render(id) {
    $('projects-list-view').hidden = !!id;
    $('project-detail').hidden = !id;
    if (id) return renderProject(id);
    const list = await api('GET', `/api/projects${$('projects-archived').checked ? '?archived=true' : ''}`);
    $('project-add').hidden = !list.may_create;
    $('projects-empty').hidden = list.projects.length > 0;
    $('projects-rows').innerHTML = list.projects.map((p) => `<tr data-project="${escape(p.id)}" class="clickable">
      <td><a href="#/projects/${encodeURIComponent(p.id)}"><strong>${escape(p.name)}</strong></a>${p.archived ? ' <span class="badge">archived</span>' : ''}
        ${p.description ? `<div class="muted">${escape(p.description)}</div>` : ''}</td>
      <td>${who(p.owner)}</td><td>${escape(p.my_role)}</td><td>${p.members}</td><td>${p.links}</td><td>${escape(when(p.modified_at))}</td></tr>`).join('');
  }

  async function renderProject(id) {
    current = (await api('GET', `/api/projects/${encodeURIComponent(id)}`)).project;
    workspace = await api('GET', `/api/projects/${encodeURIComponent(id)}/workspace`);
    paint();
  }

  function paint() {
    const p = current;
    $('project-title').textContent = p.name;
    $('project-archived-badge').hidden = !p.archived;
    $('project-description').textContent = p.description || '';
    $('project-meta').textContent = `Owner ${p.owner.display_name || p.owner.username} · you are ${p.my_role === 'owner' && p.owner.user_id !== me.id ? 'an administrator (owner rights)' : `the ${p.my_role}`} · created ${when(p.created_at)} · changed ${when(p.modified_at)}`;
    $('project-edit').hidden = !p.may_manage || p.archived;
    $('project-owner').hidden = !p.may_manage || p.archived;
    $('project-archive').hidden = !p.may_manage;
    $('project-archive').textContent = p.archived ? 'Un-archive' : 'Archive';
    const w = workspace;
    $('project-open-workspace').hidden = !w.enabled || p.archived;
    $('project-stop-workspace').hidden = !(w.running && w.may_stop);
    $('project-workspace-status').textContent = !w.enabled
      ? `Project workspaces are turned off on this server; an administrator turns them on in Settings.${w.ended ? ` Last time: ${w.ended}` : ''}`
      : w.running
        ? `The workspace is running${w.status ? ` since ${when(w.status.started_at)}` : ''}. You join it as ${w.joins_as === 'manager' ? 'its manager' : w.joins_as === 'invite' ? 'an editor' : 'a viewer'}.`
        : `The workspace is not running; opening it starts it.${w.ended ? ` Last time: ${w.ended}` : ''}`;
    // One Codex sign-in serves every project: say so before an agent fails.
    $('project-codex-signin').hidden = !(w.enabled && w.codex_signed_in === false);
    // Members: the owner first, then the members by role.
    const rows = [`<tr><td>${who(p.owner)}</td><td>owner</td><td></td></tr>`].concat(p.members.map((m) => {
      const self = m.user_id === me.id;
      const role = p.may_manage && !p.archived
        ? `<select data-role="${escape(m.user_id)}" aria-label="Role of ${escape(m.username)}"><option value="editor"${m.role === 'editor' ? ' selected' : ''}>editor</option><option value="viewer"${m.role === 'viewer' ? ' selected' : ''}>viewer</option></select>`
        : escape(m.role);
      const remove = (p.may_manage && !p.archived) || self ? `<button type="button" class="link" data-remove-member="${escape(m.user_id)}">${self ? 'Leave' : 'Remove'}</button>` : '';
      return `<tr><td>${who(m)}</td><td>${role}</td><td>${remove}</td></tr>`;
    }));
    $('project-members').innerHTML = rows.join('');
    $('project-member-add').hidden = !p.may_manage || p.archived;
    $('project-links-empty').hidden = p.links.length > 0;
    $('project-links').innerHTML = p.links.map((l) => {
      const t = l.target;
      const href = t.missing ? '' : (l.kind === 'part' || l.kind === 'revision') && t.part_id
        ? `#/part/${encodeURIComponent(t.part_id)}${l.kind === 'revision' ? `/${encodeURIComponent(t.revision_id)}` : ''}`
        : l.kind === 'workspace_entry' ? `#/workspace/${encodeURIComponent(t.entry_id)}`
          : l.kind === 'attachment' ? `#/attachment/${encodeURIComponent(t.attachment_id)}` : '';
      const title = href ? `<a href="${href}">${escape(t.title)}</a>` : escape(t.title);
      const detail = l.kind === 'part' && t.revision_label ? ` <span class="muted">· now rev ${escape(t.revision_label)}</span>` : '';
      const removable = !p.archived && (p.may_manage || (p.may_link && l.added_by.user_id === me.id));
      return `<tr><td>${title}${detail}${t.missing ? ' <span class="badge">missing</span>' : ''}</td><td>${escape(l.kind.replace('_', ' '))}</td>
        <td>${escape(l.note)}</td><td>${who(l.added_by)} <span class="muted">${escape(when(l.added_at))}</span></td>
        <td>${removable ? `<button type="button" class="link" data-remove-link="${escape(l.id)}">Remove</button>` : ''}</td></tr>`;
    }).join('');
    $('project-link-add').hidden = !p.may_link;
    syncLinkForm();
  }

  // ------------------------------------------------------------- add a link

  function syncLinkForm() {
    const form = $('project-link-add');
    const kind = form.elements.kind.value;
    const partBased = kind !== 'workspace_entry';
    form.elements.search.hidden = !partBased;
    form.elements.revision.hidden = kind !== 'revision' || !picked;
    form.elements.attachment.hidden = kind !== 'attachment' || !picked;
    form.elements.entry.hidden = partBased;
    if (!partBased) { $('project-link-results').innerHTML = ''; $('project-link-picked').textContent = ''; }
  }

  async function pickPart(id) {
    const part = await api('GET', `/api/parts/${encodeURIComponent(id)}`);
    const detail = part.part || part;
    picked = { id: detail.id, number: detail.number, name: detail.name, revisions: detail.revisions || [] };
    $('project-link-results').innerHTML = '';
    $('project-link-picked').textContent = `Picked ${picked.number} ${picked.name}`;
    const form = $('project-link-add');
    form.elements.revision.innerHTML = picked.revisions.slice().reverse().map((r) => `<option value="${escape(r.id)}">rev ${escape(r.label)} (${escape(r.lifecycle)})</option>`).join('');
    const files = await api('GET', `/api/parts/${encodeURIComponent(picked.id)}/attachments`);
    const options = (files.part || []).map((a) => `<option value="${escape(a.id)}">${escape(a.name)}</option>`);
    // A revision's attachments: the newest revision's, asked for separately.
    const newest = picked.revisions[picked.revisions.length - 1];
    if (newest) {
      const rev = await api('GET', `/api/parts/${encodeURIComponent(picked.id)}/attachments?revision=${encodeURIComponent(newest.id)}`);
      for (const a of rev.revision || []) options.push(`<option value="${escape(a.id)}" data-revision="${escape(newest.id)}">rev ${escape(newest.label)}: ${escape(a.name)}</option>`);
    }
    form.elements.attachment.innerHTML = options.join('') || '<option value="">(no attachments)</option>';
    syncLinkForm();
  }

  async function search() {
    const q = $('project-link-add').elements.search.value.trim();
    if (!q) { $('project-link-results').innerHTML = ''; return; }
    const found = (await api('GET', `/api/parts?q=${encodeURIComponent(q)}&limit=8`)).parts;
    $('project-link-results').innerHTML = found.length
      ? found.map((p) => `<li><button type="button" data-pick="${escape(p.id)}"><strong class="mono">${escape(p.number)}</strong> ${escape(p.name)}
          <span class="muted">· rev ${escape(p.latest_label)}</span></button></li>`).join('')
      : '<li class="muted">No part matches.</li>';
  }

  async function loadEntries() {
    const [folders, files] = await Promise.all([api('GET', '/api/workspace/folders'), api('GET', '/api/workspace/files')]);
    const option = (e, kind) => `<option value="${escape(e.id)}">${kind}: ${escape(e.name)}</option>`;
    $('project-link-add').elements.entry.innerHTML = (folders.entries || folders.folders || []).map((e) => option(e, 'Folder'))
      .concat((files.entries || files.files || []).map((e) => option(e, 'File'))).join('') || '<option value="">(no folders or files)</option>';
  }

  async function addLink(form) {
    const kind = form.elements.kind.value;
    const body = { kind, note: form.elements.note.value.trim() };
    if (kind === 'workspace_entry') {
      body.entry = form.elements.entry.value;
      if (!body.entry) throw new Error('Pick a folder or file.');
    } else {
      if (!picked) throw new Error('Search for a part and pick it first.');
      body.part = picked.id;
      if (kind === 'revision') body.revision = form.elements.revision.value;
      if (kind === 'attachment') {
        const option = form.elements.attachment.selectedOptions[0];
        body.attachment = form.elements.attachment.value;
        body.revision = option?.dataset.revision || '';
        if (!body.attachment) throw new Error('That part has no attachment to link.');
      }
    }
    await api('POST', `/api/projects/${encodeURIComponent(current.id)}/links`, body);
    form.elements.note.value = '';
    form.elements.search.value = '';
    picked = null;
    $('project-link-picked').textContent = '';
    await renderProject(current.id);
  }

  // ----------------------------------------------------------------- wiring

  $('projects-archived').addEventListener('change', () => act(() => render(null)));
  $('project-add').addEventListener('submit', (event) => {
    event.preventDefault();
    const form = event.target;
    act(async () => {
      const made = await api('POST', '/api/projects', { name: form.elements.name.value.trim(), description: form.elements.description.value.trim() });
      form.reset();
      location.hash = `#/projects/${encodeURIComponent(made.project.id)}`;
    });
  });
  $('project-open-workspace').addEventListener('click', () => {
    // Opened now, in the click, so the browser does not block it; pointed at
    // the room once the server answers.
    const tab = window.open('about:blank', '_blank');
    act(async () => {
      try {
        const answer = await api('POST', `/api/projects/${encodeURIComponent(current.id)}/workspace`);
        if (tab) { tab.opener = null; tab.location.href = answer.url; } else location.href = answer.url;
        workspace = await api('GET', `/api/projects/${encodeURIComponent(current.id)}/workspace`);
        paint();
      } catch (error) {
        tab?.close();
        throw error;
      }
    });
  });
  $('project-stop-workspace').addEventListener('click', () => act(async () => {
    if (!confirm('Stop the workspace for everyone in it? Its folder is kept.')) return;
    await api('DELETE', `/api/projects/${encodeURIComponent(current.id)}/workspace`);
    await renderProject(current.id);
  }));
  $('project-edit').addEventListener('click', () => act(async () => {
    const name = prompt('Project name', current.name); if (name === null) return;
    const description = prompt('Description', current.description); if (description === null) return;
    await api('PATCH', `/api/projects/${encodeURIComponent(current.id)}`, { name, description });
    await renderProject(current.id);
  }));
  $('project-owner').addEventListener('click', () => act(async () => {
    const owner = prompt('Give the project to (username). You stay on as an editor.'); if (!owner) return;
    await api('PATCH', `/api/projects/${encodeURIComponent(current.id)}`, { owner });
    await renderProject(current.id);
  }));
  $('project-archive').addEventListener('click', () => act(async () => {
    const archived = !current.archived;
    if (archived && !confirm('Archive this project? Its workspace stops and nothing in it can change until it is un-archived. Nothing is deleted.')) return;
    await api('PATCH', `/api/projects/${encodeURIComponent(current.id)}`, { archived });
    await renderProject(current.id);
  }));
  $('project-member-add').addEventListener('submit', (event) => {
    event.preventDefault();
    const form = event.target;
    act(async () => {
      await api('POST', `/api/projects/${encodeURIComponent(current.id)}/members`, { user: form.elements.user.value.trim(), role: form.elements.role.value });
      form.reset();
      await renderProject(current.id);
    });
  });
  $('project-members').addEventListener('change', (event) => {
    const select = event.target.closest('select[data-role]');
    if (!select) return;
    act(async () => {
      await api('POST', `/api/projects/${encodeURIComponent(current.id)}/members`, { user: select.dataset.role, role: select.value });
      await renderProject(current.id);
    });
  });
  $('project-members').addEventListener('click', (event) => {
    const button = event.target.closest('button[data-remove-member]');
    if (!button) return;
    act(async () => {
      const leaving = button.dataset.removeMember === me.id;
      if (!confirm(leaving ? 'Leave this project?' : 'Remove this member from the project?')) return;
      await api('DELETE', `/api/projects/${encodeURIComponent(current.id)}/members/${encodeURIComponent(button.dataset.removeMember)}`);
      if (leaving) location.hash = '#/projects'; else await renderProject(current.id);
    });
  });
  $('project-links').addEventListener('click', (event) => {
    const button = event.target.closest('button[data-remove-link]');
    if (!button) return;
    act(async () => {
      await api('DELETE', `/api/projects/${encodeURIComponent(current.id)}/links/${encodeURIComponent(button.dataset.removeLink)}`);
      await renderProject(current.id);
    });
  });
  $('project-link-add').elements.kind.addEventListener('change', () => act(async () => {
    syncLinkForm();
    if ($('project-link-add').elements.kind.value === 'workspace_entry') await loadEntries();
  }));
  $('project-link-add').elements.search.addEventListener('input', () => {
    clearTimeout(searchTimer);
    searchTimer = setTimeout(() => act(search), 200);
  });
  $('project-link-results').addEventListener('click', (event) => {
    const button = event.target.closest('button[data-pick]');
    if (button) act(() => pickPart(button.dataset.pick));
  });
  $('project-link-add').addEventListener('submit', (event) => {
    event.preventDefault();
    act(() => addLink(event.target));
  });

  return { render, title: () => current?.name || '' };
})();
