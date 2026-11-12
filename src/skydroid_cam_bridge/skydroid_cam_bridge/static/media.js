(function (root) {
  'use strict';

  // The Media page lists the media folder by camera folder, with each folder's System storage files and each camera's card.

  const enc = encodeURIComponent;
  // A page loads ui.js and app.js first; a require of this file alone loads them by path.
  const SkyUI = root.SkyUI || require('./ui.js');
  const Sky = root.Sky || require('./app.js');
  const { queryString, fmtBytes, fmtDuration, finite, streamText } = Sky;

  const ROUTES = {
    events: '/api/events',
    schema: '/api/schema',
    overview: '/api/media',
    list: (folder, query) => '/api/media/' + enc(folder) + '?' + queryString(query),
    access: (folder) => '/api/media/' + enc(folder) + '/access',
    thumbnail: (folder, item) => '/api/media/' + enc(folder) + '/thumbnail?' + queryString({ name: item.name, source: item.source }),
    download: (folder, item, inline) => '/api/media/' + enc(folder) + '/download?' +
      queryString({ name: item.name, source: item.source, inline: inline ? 1 : null }),
    zip: (folder, items) => '/api/media/' + enc(folder) + '/zip?' +
      queryString({ name: items.map((i) => i.name), source: items.length ? items[0].source : null }),
    fetch: (folder) => '/api/media/' + enc(folder) + '/fetch',
    remove: (folder) => '/api/media/' + enc(folder) + '/delete',
  };

  const SORTS = [['newest', 'Newest first'], ['oldest', 'Oldest first'], ['name', 'Name'], ['size', 'Largest first']];
  const TYPES = [['', 'All types'], ['pictures', 'Pictures'], ['videos', 'Videos']];
  // Card thumbnails load one at a time per lane, so a picture never waits behind a video.
  const THUMB_LANES = ['pictures', 'videos'];
  const CARD_BACKENDS = ['ftp'];
  // Videos the browser plays in its video element only rarely; they open with the Download way out at once.
  const UNPLAYABLE = ['.mkv', '.ts', '.avi', '.h264', '.h265', '.flv', '.wmv'];
  // The browser opens the folder picker at the folder last selected under this id, in later sessions too.
  const PICKER_ID = 'skydroid-media';
  const WRITING_POLL_MS = 10000;
  const ACCESS_POLL_MS = 2000;
  // Each request ends after this long without an answer; a list on a lost link would otherwise wait indefinitely.
  const REQUEST_TIMEOUT_MS = 30000;
  // The bridge walks a card for up to 120 s.
  const CARD_TIMEOUT_MS = 150000;

  // Fallback label and help of each page control; the schema's controls replace them once read.
  const TEXTS = {
    'media-folder': ['Media folder', ''],
    'media-type': ['Type', ''],
    'media-sort': ['Sort', ''],
    'media-rescan': ['Rescan', ''],
    'media-host': ['System storage', ''],
    'media-card': ['Camera storage', ''],
    'media-select-all': ['Select all', ''],
    'media-download': ['Download to this computer', ''],
    'media-download-browser': ['', ''],
    'media-fetch': ['Copy to system storage', ''],
    'media-delete': ['Delete', ''],
    'media-viewer-close': ['Close', ''],
  };

  function fmtTime(iso) {
    const m = /^(\d{4}-\d{2}-\d{2})T(\d{2}:\d{2}(:\d{2})?)/.exec(String(iso || ''));
    return m ? m[1] + ' ' + m[2] : '-';
  }

  function filesText(n) {
    return n + ' ' + (n === 1 ? 'file' : 'files');
  }

  // '/home/pilot/skydroid_media/c12': the folder of one camera in the media folder.
  function folderPath(mediaFolder, folder) {
    return mediaFolder ? String(mediaFolder).replace(/\/+$/, '') + '/' + folder : String(folder || '');
  }

  // The camera of a group as every page names it: 'C12' unnamed, 'Nose (C12)' named.
  function groupHeading(g) {
    return SkyUI.cameraLabel(g.camera || g.folder, g.model, g.profile) || String(g.folder || '');
  }

  function itemType(item) {
    if (item.type === 'pictures' || item.type === 'videos') return item.type;
    return item.kind === 'video' ? 'videos' : 'pictures';
  }

  // The tile's chip: none for a file on the card, From card for a copy, else its stream.
  function tileChip(item) {
    if (item.source === 'camera') return '';
    if (item.card) return 'From card';
    return item.stream && item.stream !== 'card' ? streamText(item.stream) : '';
  }

  // Duration for a video, resolution for a picture; both arrive with a card file's thumbnail.
  function tileFacts(item) {
    const parts = [];
    if (itemType(item) === 'videos' && finite(item.duration)) parts.push(fmtDuration(item.duration));
    else if (Array.isArray(item.resolution) && item.resolution.length === 2) parts.push(item.resolution[0] + ' x ' + item.resolution[1]);
    parts.push(fmtBytes(item.size));
    return parts.join('  ');
  }

  function itemStamp(item) {
    if (finite(item.stamp)) return item.stamp;
    const t = Date.parse(item.time || '');
    return isFinite(t) ? t / 1000 : 0;
  }

  function sortItems(items, sort) {
    const out = items.slice();
    const byName = (a, b) => (a.file < b.file ? -1 : a.file > b.file ? 1 : (a.name < b.name ? -1 : a.name > b.name ? 1 : 0));
    const newest = (a, b) => itemStamp(b) - itemStamp(a) || byName(a, b);
    const cmp = {
      newest: newest,
      oldest: (a, b) => itemStamp(a) - itemStamp(b) || byName(a, b),
      name: byName,
      size: (a, b) => (b.size || 0) - (a.size || 0) || byName(a, b),
    }[sort] || newest;
    return out.sort(cmp);
  }

  // The rows under the Type filter, in the chosen order.
  function shownItems(items, type, sort) {
    return sortItems((items || []).filter((i) => i && typeof i.name === 'string' && (!type || itemType(i) === type)), sort);
  }

  function rowsOf(reply) {
    const body = reply && reply.body !== undefined ? reply.body : reply;
    const rows = body && typeof body === 'object' ? body.items : null;
    return Array.isArray(rows) ? rows : [];
  }

  function deleteQuestion(n, camera, source) {
    return source === 'camera'
      ? 'Delete ' + filesText(n) + ' of ' + camera + ' from Camera storage?'
      : 'Delete ' + filesText(n) + ' of ' + camera + ' from System storage?';
  }

  // A file name the folder does not contain yet: the name, else name_1, name_2 before the extension.
  async function freeName(dir, name) {
    const dot = name.lastIndexOf('.');
    const stem = dot > 0 ? name.slice(0, dot) : name;
    const ext = dot > 0 ? name.slice(dot) : '';
    for (let n = 0; n < 1000; n++) {
      const candidate = n ? stem + '_' + n + ext : name;
      try {
        await dir.getFileHandle(candidate);
      } catch (e) {
        if (e && e.name === 'NotFoundError') return candidate;
      }
    }
    return stem + '_' + Date.now() + ext;
  }

  function cardAccess(v) {
    const s = typeof v === 'string' ? v.toLowerCase() : '';
    return CARD_BACKENDS.indexOf(s) >= 0 || s === 'none' ? s : 'unknown';
  }

  function notReached() {
    return 'Card not reached. Rescan.';
  }

  // The card block's state line: a fault, else ''.
  function cardState(c) {
    if (!c.connected) return 'Link down';
    // A camera without a card stops here; the checks below would read it as not reached.
    if (c.sdKnown && c.sdPresent === false) return '';
    if (c.access === 'none') return c.reason || notReached();
    if (c.error) return c.error;
    return '';
  }

  function unplayable(item) {
    const f = String(item.file || '').toLowerCase();
    return UNPLAYABLE.some((x) => f.slice(-x.length) === x);
  }

  // What the viewer offers for one file: play inline, or the reason with its way out.
  function viewerNote(item) {
    if (itemType(item) !== 'videos') return '';
    if (item.source === 'camera') return 'Card video not playable. Copy to system storage.';
    return unplayable(item) ? 'Not playable in this browser. Download to this computer.' : '';
  }

  // The fields of a camera's status that change when it saves to System storage.
  function saveMark(cam) {
    const pt = cam.photo_targets || {};
    const rt = cam.recording_targets || {};
    return JSON.stringify([pt.host_files || pt.host_file || '', rt.host || '', rt.host_files || rt.host_file || '',
      cam.image_count === undefined ? null : cam.image_count]);
  }

  // Milliseconds a request may wait for its answer; 0 waits as long as it takes.
  function requestTimeout(path, init) {
    const method = (init && init.method) || 'GET';
    const route = String(path).split('?')[0];
    // Copy to system storage reads whole files from the card.
    if (method === 'POST' && /\/fetch$/.test(route)) return 0;
    if (method === 'POST' || /\/access$/.test(route) || /[?&]source=camera(&|$)/.test(String(path))) return CARD_TIMEOUT_MS;
    return REQUEST_TIMEOUT_MS;
  }

  const SkyMedia = {
    ROUTES, CARD_BACKENDS, folderPath, groupHeading, tileChip, sortItems, rowsOf, deleteQuestion, cardState,
    requestTimeout,
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = SkyMedia;
  root.SkyMedia = SkyMedia;

  if (typeof document === 'undefined' || !document.getElementById('media-root')) return;

  const el = Sky.el;
  const $ = (id) => document.getElementById(id);

  function timedFetch(path, init) {
    const ms = requestTimeout(path, init);
    if (!ms || typeof root.AbortController !== 'function' || typeof root.setTimeout !== 'function') return root.fetch(path, init);
    const ctl = new root.AbortController();
    const timer = root.setTimeout(() => ctl.abort(), ms);
    return root.fetch(path, Object.assign({}, init, { signal: ctl.signal })).then((res) => {
      root.clearTimeout(timer);
      return res;
    }, (e) => {
      root.clearTimeout(timer);
      throw e && e.name === 'AbortError' ? new Error('no answer in ' + Math.round(ms / 1000) + ' s') : e;
    });
  }

  const api = Sky.makeApi(timedFetch);

  const ui = {};
  let controls = {};
  let overview = null;
  let overviewError = '';
  let servedFolder = null;
  let type = '';
  let sort = 'newest';
  // Per camera folder: its group view, host rows and card state.
  const groups = {};
  const marks = {};
  let viewing = null;

  function label(key) {
    const c = controls[key];
    return (c && c.label) || TEXTS[key][0];
  }

  function help(key) {
    const c = controls[key];
    return c && typeof c.help === 'string' ? c.help : TEXTS[key][1];
  }

  function titled(node, key) {
    const h = help(key);
    if (h) node.setAttribute('title', h);
    return node;
  }

  function absent(node, off) {
    node.classList.toggle('hidden', !!off);
  }

  // A failed action states its reason in its own block; the next action or a rescan clears it.
  function fault(block, text) {
    block.fault.textContent = text || '';
    absent(block.fault, !text);
  }

  function viewerFault(text) {
    ui.viewerNote.textContent = text || (viewing ? viewerNote(viewing.item) : '');
    absent(ui.viewerNote, !ui.viewerNote.textContent);
  }

  // Overview and groups

  async function loadOverview() {
    const reply = await api('GET', ROUTES.overview);
    if (!reply.ok) {
      overviewError = reply.message || 'Media folder not read. Rescan.';
      renderState();
      return;
    }
    overviewError = '';
    overview = reply;
    servedFolder = reply.folder;
    renderGroups();
  }

  function renderState() {
    const text = overviewError;
    ui.state.textContent = text;
    absent(ui.state, !text);
  }

  function newGroup(g) {
    const sec = SkyUI.section({ page: 'media', id: 'media.' + g.folder, title: groupHeading(g), cls: 'mp-group', open: true });
    const view = {
      folder: g.folder, info: g, sec: sec, rows: [], loaded: false, loading: false, error: '',
      selection: new Set(), failed: new Set(), card: null, asked: false,
    };
    sec.node.id = 'media-group-' + g.folder;
    view.host = storageBlock(view, 'host');
    sec.body.appendChild(view.host.node);
    if (g.card && g.camera) {
      view.card = newCard(view);
      sec.body.appendChild(view.card.block.node);
    }
    sec.node.addEventListener('toggle', () => {
      if (sec.node.open) rescanView(view);
    });
    return view;
  }

  // The rows of one storage: title, the folder path on System storage, Select all, count, actions, state line and grid.
  function storageBlock(view, source) {
    const card = source === 'camera';
    const key = card ? 'media-card' : 'media-host';
    const all = el('input', { type: 'checkbox', 'aria-label': label('media-select-all') + ' ' + label(key) });
    const count = el('span', { class: 'readout mp-count' });
    const download = titled(el('button', { type: 'button', text: label('media-download') }), downloadKey());
    const fetchBtn = card ? titled(el('button', { type: 'button', text: label('media-fetch') }), 'media-fetch') : null;
    const remove = titled(el('button', { type: 'button', class: 'danger', text: label('media-delete') }), 'media-delete');
    const tools = el('div', { class: 'row mp-actions' }, [
      titled(el('label', { class: 'inline' }, [all, label('media-select-all')]), 'media-select-all'), count, download, fetchBtn,
      remove]);
    const head = titled(el('h3', { class: 'mp-storage', text: label(key) }), key);
    const path = card ? null : titled(el('p', { class: 'mp-folder readout' }), 'media-folder');
    const faultLine = el('p', { class: 'readout refusal mp-fault hidden' });
    const state = el('p', { class: 'mp-state hidden' });
    const grid = el('ul', { class: 'mp-grid' });
    const node = el('div', { class: 'mp-storage-block', 'data-source': source }, [head, path, tools, faultLine, state, grid]);
    const block = { node, all, count, download, remove, fetch: fetchBtn, path, tools, fault: faultLine, state, grid, source };
    const owner = () => (card ? view.card : view);
    const show = (text) => fault(block, text);
    all.addEventListener('change', () => {
      const o = owner();
      shown(o).forEach((i) => { if (all.checked) o.selection.add(i.name); else o.selection.delete(i.name); });
      renderBlock(view, o, block);
    });
    download.addEventListener('click', () => downloadItems(view.folder, chosen(owner()), source, show));
    remove.addEventListener('click', () => deleteItems(view, chosen(owner()), source, show));
    if (fetchBtn) fetchBtn.addEventListener('click', () => fetchItems(view, chosen(owner()), show));
    return block;
  }

  function newCard(view) {
    const card = {
      name: groupHeading(view.info), access: 'unknown', reason: '', canDelete: true, rows: [], loaded: false,
      loading: false, error: '', selection: new Set(), thumbs: new Set(), failed: new Set(), pending: {},
      connected: !!view.info.connected, sdKnown: false, sdPresent: null,
    };
    card.block = storageBlock(view, 'camera');
    return card;
  }

  function dropGroup(folder) {
    const n = groups[folder].sec.node;
    if (n.parentNode) n.parentNode.removeChild(n);
    delete groups[folder];
  }

  function renderGroups() {
    if (!overview) return;
    const list = overview.groups || [];
    const keep = new Set(list.map((g) => g.folder));
    Object.keys(groups).forEach((f) => { if (!keep.has(f)) dropGroup(f); });
    list.forEach((g) => {
      let view = groups[g.folder];
      let fresh = false;
      if (!view || (!!view.card) !== !!(g.card && g.camera)) {
        if (view) dropGroup(g.folder);
        view = groups[g.folder] = newGroup(g);
        fresh = true;
      }
      view.info = g;
      const name = groupHeading(g);
      if (view.card) {
        const c = view.card;
        fresh = fresh || c.connected !== !!g.connected || c.name !== name || c.root !== overview.folder;
        c.connected = !!g.connected;
        c.name = name;
        c.root = overview.folder;
      }
      view.sec.setTitle(name);
      ui.groups.appendChild(view.sec.node);
      renderBlock(view, view, view.host);
      if (fresh) renderCard(view);
    });
    renderState();
    rescanOpen();
  }

  function shown(o) {
    return shownItems(o.rows, type, sort);
  }

  function chosen(o) {
    return o ? shown(o).filter((i) => o.selection.has(i.name)) : [];
  }

  function renderView(view) {
    renderBlock(view, view, view.host);
    renderCard(view);
  }

  // The card grid renders apart from System storage: a new grid starts every card thumbnail again.
  function renderCard(view) {
    if (view.card) renderBlock(view, view.card, view.card.block);
  }

  function renderCount(o, block, rows = shown(o)) {
    const n = rows.filter((i) => o.selection.has(i.name)).length;
    block.count.textContent = filesText(rows.length) + ', ' + n + ' selected';
    block.all.checked = rows.length > 0 && n === rows.length;
    [block.download, block.remove, block.fetch].forEach((b) => { if (b) b.disabled = n === 0; });
  }

  function renderBlock(view, o, block) {
    const rows = shown(o);
    const names = new Set(rows.map((i) => i.name));
    Array.from(o.selection).forEach((k) => { if (!names.has(k)) o.selection.delete(k); });
    renderCount(o, block, rows);
    let text;
    if (block.source === 'camera') {
      text = cardState(o);
      absent(block.tools, !o.loaded || !o.rows.length || !!cardState(o) || (o.sdKnown && o.sdPresent === false));
      absent(block.remove, !o.canDelete);
    } else {
      text = o.error;
      absent(block.tools, !o.loaded || !o.rows.length);
      block.path.textContent = overview && overview.folder ? folderPath(overview.folder, view.folder) : '';
      absent(block.path, !block.path.textContent);
    }
    block.state.textContent = text;
    absent(block.state, !text);
    block.grid.textContent = '';
    rows.forEach((item) => block.grid.appendChild(tile(view, o, item)));
    if (block.source === 'camera') pumpThumbs(view);
  }

  function pumpThumbs(view) {
    const c = view.card;
    if (!c || !view.sec.node.open) return;
    const waiting = Array.from(c.block.grid.querySelectorAll('img[data-src]'));
    const show = (img) => {
      img.src = img.getAttribute('data-src');
      img.removeAttribute('data-src');
    };
    waiting.filter((img) => c.thumbs.has(img.getAttribute('data-name'))).forEach(show);
    THUMB_LANES.forEach((lane) => {
      const next = waiting.find((img) => img.getAttribute('data-lane') === lane &&
        !c.thumbs.has(img.getAttribute('data-name')));
      if (c.pending[lane] || !next) return;
      const name = next.getAttribute('data-name');
      c.pending[lane] = name;
      const done = (ok) => {
        if (c.pending[lane] !== name) return;
        c.pending[lane] = null;
        (ok ? c.thumbs : c.failed).add(name);
        pumpThumbs(view);
      };
      next.addEventListener('load', () => done(true));
      next.addEventListener('error', () => done(false));
      show(next);
    });
  }

  function tile(view, o, item) {
    const card = item.source === 'camera';
    const video = itemType(item) === 'videos';
    const url = ROUTES.thumbnail(view.folder, item);
    const queued = card && !item.thumbnail && !o.thumbs.has(item.name);
    // A thumbnail that failed keeps the kind text until Rescan: a new request each render would read the card again.
    const img = o.failed.has(item.name) ? null
      : el('img', queued ? { alt: '', 'data-src': url, 'data-name': item.name, 'data-lane': itemType(item) }
        : { src: url, alt: '', loading: 'lazy' });
    if (img) {
      img.addEventListener('load', () => img.classList.add('loaded'));
      img.addEventListener('error', () => {
        o.failed.add(item.name);
        if (img.parentNode) img.parentNode.removeChild(img);
      });
    }
    const thumb = el('button', {
      type: 'button', class: 'mp-thumb', 'aria-label': (video ? 'Play ' : 'Show ') + item.file,
      onclick: () => openViewer(view, item),
    }, [
      el('span', { class: 'mp-thumb-kind', text: video ? 'Video' : 'Picture' }),
      img,
    ]);
    const check = el('input', { type: 'checkbox', 'aria-label': 'Select ' + item.file, checked: o.selection.has(item.name) });
    const li = el('li', { class: 'mp-tile' + (o.selection.has(item.name) ? ' selected' : ''), 'data-name': item.name });
    check.addEventListener('change', () => {
      if (check.checked) o.selection.add(item.name);
      else o.selection.delete(item.name);
      li.classList.toggle('selected', check.checked);
      // The count updates in place: a new grid would start every card thumbnail again.
      renderCount(o, card ? o.block : view.host);
    });
    const chip = tileChip(item);
    [thumb, el('div', { class: 'mp-meta' }, [
      el('label', { class: 'inline mp-name' }, [check, el('span', { text: item.file })]),
      el('div', { class: 'readout', text: fmtTime(item.time) }),
      el('div', { class: 'readout', text: tileFacts(item) }),
      chip ? el('div', { class: 'mp-chips' }, [el('span', { class: 'badge', text: chip })]) : null,
    ])].forEach((n) => li.appendChild(n));
    return li;
  }

  async function loadHost(view) {
    if (view.loading) {
      view.again = true;
      return;
    }
    view.loading = true;
    const reply = await api('GET', ROUTES.list(view.folder, { source: 'host', sort: sort }));
    view.loading = false;
    view.loaded = true;
    view.rows = reply.ok ? rowsOf(reply) : [];
    view.error = reply.ok ? '' : (reply.message || 'File list failed. Rescan.');
    if (groups[view.folder] === view) renderBlock(view, view, view.host);
    if (viewing && viewing.view === view && viewing.item.source !== 'camera' && reply.ok &&
        !view.rows.some((r) => r.name === viewing.item.name)) closeViewer();
    if (view.again) {
      view.again = false;
      loadHost(view);
    }
  }

  // Card

  async function askAccess(view) {
    const c = view.card;
    const reply = await api('GET', ROUTES.access(view.folder));
    if (!reply.ok) {
      c.access = 'none';
      c.reason = reply.message || notReached();
      return;
    }
    c.access = cardAccess(reply.card_access !== undefined ? reply.card_access : reply.access);
    c.reason = reply.reason || '';
    c.canDelete = reply.can_delete !== false && reply.delete !== false;
  }

  async function listCard(view, again) {
    const c = view.card;
    if (!c || c.loading) return;
    c.loading = true;
    c.error = '';
    if (again || CARD_BACKENDS.indexOf(c.access) < 0) await askAccess(view);
    if (c.access === 'unknown') {
      c.loading = false;
      renderCard(view);
      if (typeof root.setTimeout === 'function') {
        root.setTimeout(() => { if (groups[view.folder] === view && view.sec.node.open) listCard(view, false); }, ACCESS_POLL_MS);
      }
      return;
    }
    if (CARD_BACKENDS.indexOf(c.access) < 0) {
      c.loading = false;
      renderCard(view);
      return;
    }
    const reply = await api('GET', ROUTES.list(view.folder, { source: 'camera', sort: sort }));
    c.loading = false;
    c.loaded = true;
    c.rows = reply.ok ? rowsOf(reply) : [];
    c.error = reply.ok ? '' : (reply.message || notReached());
    renderCard(view);
  }

  // Opening the page or a group, and Rescan, read System storage and the card together.
  function rescanView(view) {
    view.asked = true;
    fault(view.host, '');
    view.failed.clear();
    if (!view.loading) loadHost(view);
    if (view.card) {
      fault(view.card.block, '');
      view.card.failed.clear();
      if (!view.card.loading) listCard(view, false);
    }
  }

  function rescanOpen() {
    Object.keys(groups).forEach((f) => {
      const v = groups[f];
      if (v.sec.node.open && !v.asked) rescanView(v);
    });
  }

  async function rescanAll() {
    Object.keys(groups).forEach((f) => { groups[f].asked = false; });
    await loadOverview();
    rescanOpen();
  }

  // Actions

  // The folder picker exists in Chromium browsers on a secure page only: localhost, or an https address.
  function canPickFolder() {
    return typeof root.showDirectoryPicker === 'function';
  }

  function downloadKey() {
    return canPickFolder() ? 'media-download' : 'media-download-browser';
  }

  function errorText(e) {
    return String((e && e.message) || e || 'unknown error').replace(/\.+$/, '');
  }

  async function saveToFolder(folder, items, show) {
    let dir;
    try {
      dir = await root.showDirectoryPicker({ id: PICKER_ID, mode: 'readwrite', startIn: 'downloads' });
    } catch (e) {
      if (e && e.name !== 'AbortError') show('Folder not opened: ' + errorText(e));
      return;
    }
    const failed = [];
    for (const item of items) {
      try {
        const reply = await root.fetch(ROUTES.download(folder, item, false));
        if (!reply.ok) {
          let text = '';
          try {
            text = JSON.parse(await reply.text()).message || '';
          } catch (e) {
            text = '';
          }
          throw new Error(text || 'HTTP ' + reply.status);
        }
        const file = await dir.getFileHandle(await freeName(dir, item.file), { create: true });
        await reply.body.pipeTo(await file.createWritable());
      } catch (e) {
        failed.push(item.file + ': ' + errorText(e));
      }
    }
    if (failed.length) show(filesText(failed.length) + ' not saved. ' + failed[0] + '.');
  }

  function downloadItems(folder, items, source, show) {
    show('');
    if (!items.length) return;
    if (canPickFolder()) {
      saveToFolder(folder, items, show);
      return;
    }
    const one = items.length === 1;
    ui.save.href = one ? ROUTES.download(folder, items[0], false) : ROUTES.zip(folder, items);
    ui.save.setAttribute('download', one ? items[0].file : folder + '_' + (source === 'camera' ? 'camera_card' : 'system_storage') + '.zip');
    ui.save.click();
  }

  async function deleteItems(view, items, source, show) {
    const o = source === 'camera' ? view.card : view;
    show('');
    if (!o || !items.length || (source === 'camera' && !o.canDelete)) return;
    if (!root.confirm(deleteQuestion(items.length, groupHeading(view.info), source))) return;
    const reply = await api('POST', ROUTES.remove(view.folder), { names: items.map((i) => i.name), source: source, confirm: true });
    if (reply.ok) o.selection.clear();
    else show(reply.message || 'Delete failed');
    if (reply.ok && viewing && items.some((i) => i.name === viewing.item.name && i.source === viewing.item.source)) closeViewer();
    if (source === 'camera') listCard(view, false);
    else loadHost(view);
    loadOverview();
  }

  async function fetchItems(view, items, show) {
    show('');
    if (!items.length) return;
    const reply = await api('POST', ROUTES.fetch(view.folder), { names: items.map((i) => i.name), source: 'camera' });
    if (reply.ok) view.card.selection.clear();
    else show(reply.message || 'Copy failed. Rescan.');
    loadHost(view);
    loadOverview();
  }

  // Viewer

  function openViewer(view, item) {
    stopViewer();
    viewing = { view: view, item: item };
    const note = viewerNote(item);
    const video = itemType(item) === 'videos';
    const play = video && !note;
    const url = ROUTES.download(view.folder, item, true);
    if (play) ui.video.src = url;
    else if (!video) ui.photo.src = url;
    absent(ui.video, !play);
    absent(ui.photo, video);
    ui.viewerName.textContent = item.file;
    ui.viewerFacts.textContent = [groupHeading(view.info), fmtTime(item.time), tileFacts(item)].join('  ');
    viewerFault('');
    const cardOnly = item.source === 'camera' && view.card && !view.card.canDelete;
    absent(ui.viewerDelete, cardOnly);
    absent(ui.viewer, false);
    if (ui.viewer.scrollIntoView) ui.viewer.scrollIntoView({ block: 'start' });
  }

  function stopViewer() {
    if (typeof ui.video.pause === 'function') ui.video.pause();
    ui.video.removeAttribute('src');
    // An emptied src keeps the old connection open until the element reloads.
    if (typeof ui.video.load === 'function') ui.video.load();
    ui.photo.removeAttribute('src');
  }

  function closeViewer() {
    stopViewer();
    viewing = null;
    absent(ui.viewer, true);
  }

  function onVideoError() {
    if (!viewing || !ui.video.getAttribute('src')) return;
    viewerFault('Not playable in this browser. Download to this computer.');
  }

  // Status: a camera's System storage list is read again when it saves, every 10 s while it records.

  function onStatus(data) {
    let msg;
    try {
      msg = typeof data === 'string' ? JSON.parse(data) : data;
    } catch (e) {
      return;
    }
    if (!msg || typeof msg !== 'object') return;
    const node = msg.node || {};
    const served = node.media && node.media.folder;
    if (served && servedFolder !== null && served !== servedFolder) {
      servedFolder = served;
      loadOverview();
    }
    let changed = false;
    Sky.normalizeStatus(msg).cameras.forEach((c) => {
      const name = c.name;
      const mark = saveMark(c);
      const saved = marks[name] !== undefined && marks[name] !== mark;
      marks[name] = mark;
      if (saved) changed = true;
      Object.keys(groups).forEach((f) => {
        const v = groups[f];
        if (v.info.camera !== name) return;
        if (saved && v.loaded) loadHost(v);
        if (!v.card) return;
        const up = !!c.connected;
        const relinked = up && !v.card.connected;
        const sdKnown = c.sd_known === true;
        const sdPresent = c.sd_present === undefined ? null : !!c.sd_present;
        const same = up === v.card.connected && sdKnown === v.card.sdKnown && sdPresent === v.card.sdPresent;
        v.card.connected = up;
        v.card.sdKnown = sdKnown;
        v.card.sdPresent = sdPresent;
        if (relinked && v.sec.node.open) listCard(v, true);
        else if (!same) renderCard(v);
      });
    });
    if (changed) loadOverview();
  }

  function writingTick() {
    if (document.hidden || !overview) return;
    let any = false;
    Object.keys(groups).forEach((f) => {
      const v = groups[f];
      if (v.info.writing) {
        any = true;
        if (v.loaded) loadHost(v);
      }
    });
    if (any) loadOverview();
  }

  function connectEvents() {
    SkyUI.events(ROUTES.events, {
      status: (data) => {
        ui.live.className = 'badge hidden';
        ui.live.textContent = '';
        onStatus(data);
      },
      // A camera created, removed or renamed elsewhere changes the folders and cards the page lists.
      cfg: (data) => {
        if (root.Sky.fleetEvent(data)) loadOverview();
      },
      lost: () => {
        ui.live.className = 'badge warn';
        ui.live.textContent = 'link lost';
      },
      // The link is back: the lists may have missed saves and deletes made meanwhile.
      restored: rescanAll,
    });
  }

  async function loadControls() {
    const reply = await api('GET', ROUTES.schema);
    const c = reply.ok && reply.controls && typeof reply.controls === 'object' ? reply.controls : {};
    controls = c;
    applyTexts();
  }

  function applyTexts() {
    [['media-type', ui.typeLabel, ui.type], ['media-sort', ui.sortLabel, ui.sort]].forEach(([key, node, select]) => {
      node.textContent = '';
      node.appendChild(document.createTextNode(label(key) + ' '));
      node.appendChild(select);
      titled(node, key);
    });
    ui.rescan.textContent = label('media-rescan');
    titled(ui.rescan, 'media-rescan');
    ui.viewerClose.textContent = label('media-viewer-close');
    ui.viewerDownload.textContent = label('media-download');
    titled(ui.viewerDownload, downloadKey());
    ui.viewerDelete.textContent = label('media-delete');
    Object.keys(groups).forEach((f) => dropGroup(f));
    renderGroups();
  }

  function openFromHash() {
    let want = '';
    try {
      want = decodeURIComponent(String((root.location && root.location.hash) || '').replace(/^#/, ''));
    } catch (e) {
      return;
    }
    if (!want) return;
    const view = groups[want];
    if (!view) return;
    view.sec.open(true);
    rescanView(view);
    if (view.sec.node.scrollIntoView) view.sec.node.scrollIntoView({ block: 'start' });
  }

  function boot() {
    ui.live = $('live');
    ui.type = $('media-type');
    ui.typeLabel = $('media-type-label');
    ui.sort = $('media-sort');
    ui.sortLabel = $('media-sort-label');
    ui.rescan = $('media-rescan');
    ui.viewer = $('media-viewer');
    ui.video = $('media-video');
    ui.photo = $('media-photo');
    ui.viewerName = $('media-viewer-name');
    ui.viewerFacts = $('media-viewer-facts');
    ui.viewerNote = $('media-viewer-note');
    ui.viewerDownload = $('media-viewer-download');
    ui.viewerDelete = $('media-viewer-delete');
    ui.viewerClose = $('media-viewer-close');
    ui.state = $('media-state');
    ui.groups = $('media-groups');
    ui.save = $('media-save');
    type = SkyUI.load('media.type', '');
    sort = SkyUI.load('media.sort', 'newest');
    if (!TYPES.some(([v]) => v === type)) type = '';
    if (!SORTS.some(([v]) => v === sort)) sort = 'newest';
    SkyUI.fillSelect(ui.type, TYPES.map(([v, t]) => ({ value: v, text: t })), type);
    SkyUI.fillSelect(ui.sort, SORTS.map(([v, t]) => ({ value: v, text: t })), sort);
    ui.type.addEventListener('change', () => {
      type = ui.type.value;
      SkyUI.save('media.type', type);
      Object.keys(groups).forEach((f) => renderView(groups[f]));
    });
    ui.sort.addEventListener('change', () => {
      sort = ui.sort.value;
      SkyUI.save('media.sort', sort);
      Object.keys(groups).forEach((f) => renderView(groups[f]));
    });
    ui.rescan.addEventListener('click', rescanAll);
    ui.viewerClose.addEventListener('click', closeViewer);
    ui.viewerDownload.addEventListener('click', () => {
      if (viewing) downloadItems(viewing.view.folder, [viewing.item], viewing.item.source, viewerFault);
    });
    ui.viewerDelete.addEventListener('click', () => {
      if (viewing) deleteItems(viewing.view, [viewing.item], viewing.item.source === 'camera' ? 'camera' : 'host', viewerFault);
    });
    ui.video.addEventListener('error', onVideoError);
    root.addEventListener('hashchange', openFromHash);
    loadControls().then(() => loadOverview()).then(openFromHash);
    connectEvents();
    root.setInterval(writingTick, WRITING_POLL_MS);
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', boot);
  else boot();
})(typeof window !== 'undefined' ? window : globalThis);
