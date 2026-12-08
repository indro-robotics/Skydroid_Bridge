(function (root) {
  'use strict';

  const SkyUI = root.SkyUI || (typeof require !== 'undefined' ? require('./ui.js') : null);

  const RATE_HZ = 10;
  const RATE_INFLIGHT = 2;
  // The bridge holds each rate for lease_s: 2.5 smoothed round trips, 0.3 to 1.0 s.
  const RATE_LEASE_RTTS = 2.5;
  const RATE_LEASE_RANGE_S = [0.3, 1.0];
  const JOYSTICK_DEADZONE = 0.08;
  const LOG_LIMIT = 200;
  const PREVIEW_RETRY_MS = 3000;
  const PANE_FIT_MS = 500;
  // Shape of a pane before its stream's first frame has decoded.
  const PANE_RATIO_UNKNOWN = 16 / 9;

  const enc = encodeURIComponent;

  const ROUTES = {
    fleetPage: '/',
    mediaPage: '/media',
    configPage: '/config',
    nodePage: '/node',
    aboutPage: '/static/about.html',
    status: '/api/status',
    events: '/api/events',
    config: '/api/config',
    discover: '/api/discover',
    schema: '/api/schema',
    node: '/api/node',
    action: (name, action) => '/api/cameras/' + enc(name) + '/' + action,
    settings: (name) => '/api/cameras/' + enc(name) + '/settings',
    stream: (name, stream) => '/stream/' + enc(name) + '/' + enc(stream) + '.mjpg',
    cameras: '/api/cameras',
    camera: (name) => '/api/cameras/' + enc(name),
    cameraModel: (name) => '/api/cameras/' + enc(name) + '/model',
    cameraReset: (name) => '/api/cameras/' + enc(name) + '/reset',
    cameraPreset: (name) => '/api/cameras/' + enc(name) + '/preset',
    cameraFollow: (name) => '/api/cameras/' + enc(name) + '/follow',
    onboard: (step) => '/api/onboard/' + enc(step),
    router: '/api/router',
    routerFile: '/api/router/file',
    presets: '/api/presets',
    presetsZip: '/api/presets.zip',
    presetsImport: '/api/presets/import',
    preset: (name) => '/api/presets/' + enc(name),
    presetFile: (name) => '/api/presets/' + enc(name) + '.yaml',
    service: (name) => '/api/services/' + enc(name),
    webApply: '/api/web/apply',
    webRestart: '/api/web/restart',
    calibration: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream),
    calibrationCapture: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/capture',
    calibrationCommit: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/commit',
    calibrationCalibrate: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/calibrate',
    calibrationMode: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/mode',
    calibrationCorners: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/corners',
    calibrationFile: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/file',
    calibrationLibrary: (camera, stream) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/library',
    calibrationEntry: (camera, stream, entry) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/library/' + enc(entry),
    calibrationEntryFile: (camera, stream, entry) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/library/' + enc(entry) + '.yaml',
    calibrationEntryRename: (camera, stream, entry) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/library/' + enc(entry) + '/rename',
    calibrationEntryActivate: (camera, stream, entry) => '/api/cameras/' + enc(camera) + '/calibration/' + enc(stream) + '/library/' + enc(entry) + '/activate',
  };

  // Query parameters without the '?'; a list value repeats its key, null and empty values are left out.
  function queryString(query) {
    const parts = [];
    Object.keys(query || {}).forEach((k) => {
      const v = query[k];
      (Array.isArray(v) ? v : [v]).forEach((x) => {
        if (x !== null && x !== undefined && x !== '') parts.push(enc(k) + '=' + enc(x));
      });
    });
    return parts.join('&');
  }

  // Plain words the action log names each camera action with.
  const ACTION_WORDS = {
    rate: 'gimbal rate', angle: 'point to angle', ptz: 'gimbal mode', center: 'center gimbal', point_down: 'point down',
    stop: 'stop gimbal', capture: 'take photo', record: 'record video', zoom: 'zoom', lens: 'lens', palette: 'palette',
    setting: 'camera setting', settings: 'camera settings',
    refresh: 'reload from camera', network_reset: 'reset network settings', reboot: 'reboot camera', mount: 'mount',
    calibrate: 'calibrate gimbal', network: 'write address',
    vignetting: 'correct thermal vignetting', targets: 'capture targets', restart: 'restart',
    range: 'measure distance', ranging: 'rangefinder', ai_enable: 'on-camera AI',
  };

  // Board fields per ROS camera_calibration pattern; circle grids count circles, the others the Count switch unit.
  const CAL_PATTERNS = {
    chessboard: { title: 'Chessboard', circles: false, fields: [['Columns', 'cols'], ['Rows', 'rows'], ['Square size, mm', 'square_mm']] },
    circles: { title: 'Circle grid', circles: true, fields: [['Columns', 'cols'], ['Rows', 'rows'], ['Spacing, mm', 'square_mm']] },
    acircles: { title: 'Asymmetric circle grid', circles: true, fields: [['Columns', 'cols'], ['Rows', 'rows'], ['Spacing, mm', 'square_mm']] },
    charuco: { title: 'ChArUco', circles: false, fields: [['Columns', 'cols'], ['Rows', 'rows'], ['Square size, mm', 'square_mm'], ['Marker size, mm', 'marker_mm'], ['Dictionary', 'dictionary']] },
  };
  // The Count switch: off counts inner corners, on counts squares; the words name the unit in the field labels.
  const CAL_COUNT_UNITS = { corners: 'inner corners', squares: 'squares' };
  // The bridge accepts 3 to 30 inner corners or circles on each axis, and a square size of 1 to 500 mm.
  const CAL_COUNTS = [3, 30];
  const CAL_SQUARE_MM = [1, 500];
  const CAL_LENS_MODELS = ['pinhole', 'fisheye'];
  const CAL_DICTIONARIES = ['aruco_orig', '4x4_50', '4x4_100', '4x4_250', '4x4_1000', '5x5_50', '5x5_100', '5x5_250',
    '5x5_1000', '6x6_50', '6x6_100', '6x6_250', '6x6_1000', '7x7_50', '7x7_100', '7x7_250', '7x7_1000'];
  // While a camera calibration runs, a read of the board corners starts this often when none is in flight.
  const CAL_POLL_MS = 200;
  // Wait before a board preview the bridge did not start is posted again, and after an edit before its post.
  const CAL_PREVIEW_RETRY_MS = 2000;
  const CAL_PREVIEW_EDIT_MS = 250;
  // The four coverage bars and the status value each one shows.
  const CAL_COVERAGE = [['camcalCoverX', 'x'], ['camcalCoverY', 'y'], ['camcalCoverSize', 'size'],
    ['camcalCoverSkew', 'skew']];
  // Fields Space leaves alone while a camera calibration runs: typing in them never captures a frame.
  const TYPING_INPUTS = ['text', 'number', 'search', 'email', 'url', 'password', 'tel'];

  const ZOOM_PRESETS = ['original', '1x', '2x', '3x', '4x'];
  const THERMAL_RATE_SCALE = 0.4;
  // The camera's 40 ms floor between two TOP commands.
  const ZOOM_FLOOR_MS = 40;
  const RESET_TEXT = '\u21ba';

  // A data-cap value is space-separated tokens that must all match; '|' joins alternatives within a token.
  const CAP_KINDS = ['cap', 'axis', 'stream', 'tag', 'setting', 'ai', 'zoom', 'ptz', 'mount', 'feature'];
  const ZOOM_TITLES = { digital: 'Digital zoom', hybrid: 'Hybrid zoom', optical: 'Optical zoom' };

  // The bridge answers within 44 s, a 40 s camera call plus 4 s; 4 s more lets its own refusal or timeout come first.
  const REQUEST_WAIT_MS = 48000;
  const LINK_LOST_TEXT = 'link lost';

  async function exchange(fetchFn, path, init) {
    let res;
    let text;
    try {
      res = await fetchFn(path, init);
      text = await res.text();
    } catch (e) {
      return { ok: false, status: 0, message: 'no reply from the bridge' };
    }
    let parsed;
    try {
      parsed = text ? JSON.parse(text) : {};
    } catch (e) {
      parsed = { message: text.slice(0, 200) };
    }
    const data = parsed !== null && typeof parsed === 'object' && !Array.isArray(parsed) ? Object.assign({}, parsed) : { data: parsed };
    if (data.ok === undefined) data.ok = res.ok;
    if (!res.ok && !data.message) data.message = 'HTTP ' + res.status;
    data.status = res.status;
    Object.defineProperty(data, 'body', { value: parsed, enumerable: false });
    return data;
  }

  // With waitMs, a request without an answer in that time ends as no reply, and abortAll ends every pending one.
  function makeApi(fetchFn, waitMs) {
    const pending = new Set();
    const api = async function api(method, path, body, contentType, headers) {
      const init = { method: method, headers: Object.assign({}, headers || {}) };
      if (body !== undefined) {
        init.headers['Content-Type'] = contentType || 'application/json';
        init.body = contentType ? body : JSON.stringify(body);
      }
      if (!(waitMs > 0)) return exchange(fetchFn, path, init);
      const ctl = typeof root.AbortController === 'function' ? new root.AbortController() : null;
      if (ctl) init.signal = ctl.signal;
      let stop = null;
      const stopped = new Promise((resolve) => { stop = resolve; });
      const entry = (message) => {
        if (ctl) ctl.abort();
        stop({ ok: false, status: 0, message: message });
      };
      pending.add(entry);
      const timer = setTimeout(() => entry('no reply from the bridge in ' + Math.round(waitMs / 1000) + ' s'), waitMs);
      try {
        return await Promise.race([exchange(fetchFn, path, init), stopped]);
      } finally {
        clearTimeout(timer);
        pending.delete(entry);
      }
    };
    api.abortAll = (message) => Array.from(pending).forEach((end) => end(message || LINK_LOST_TEXT));
    return api;
  }

  function finite(v) {
    return typeof v === 'number' && isFinite(v);
  }

  function has(obj, key) {
    return Object.prototype.hasOwnProperty.call(obj, key);
  }

  function joystickVector(dx, dy, radius, maxRate, axes) {
    if (!(radius > 0)) return { yaw_dps: 0, pitch_dps: 0 };
    let nx = axes && axes.indexOf('yaw') < 0 ? 0 : dx / radius;
    let ny = axes && axes.indexOf('pitch') < 0 ? 0 : dy / radius;
    const mag = Math.hypot(nx, ny);
    if (mag > 1) {
      nx /= mag;
      ny /= mag;
    }
    if (mag < JOYSTICK_DEADZONE) return { yaw_dps: 0, pitch_dps: 0 };
    const round = (v) => Math.round(v * 10) / 10 + 0;
    // Screen y grows downward; gimbal pitch is up positive.
    return { yaw_dps: round(nx * maxRate), pitch_dps: round(-ny * maxRate) };
  }

  class RateSender {
    constructor(post, opts) {
      opts = opts || {};
      this.post = post;
      this.hz = opts.hz || RATE_HZ;
      this.depth = opts.depth || RATE_INFLIGHT;
      this.now = opts.now || (() => (typeof performance !== 'undefined' ? performance.now() : Date.now()));
      this.setTimer = opts.setInterval || ((fn, ms) => setInterval(fn, ms));
      this.clearTimer = opts.clearInterval || ((id) => clearInterval(id));
      this.vector = { yaw_dps: 0, pitch_dps: 0 };
      this.timer = null;
      this.inflight = new Set();
      this.target = null;
      // The bridge orders seq per client: another tab's numbers never supersede these.
      this.client = Math.random().toString(36).slice(2);
      this.seq = 0;
      this.rttMs = null;
    }

    get held() {
      return this.timer !== null;
    }

    // Before the first reply the link is unmeasured: the longest lease.
    get lease() {
      const s = this.rttMs === null ? RATE_LEASE_RANGE_S[1] : RATE_LEASE_RTTS * this.rttMs / 1000;
      return Math.round(Math.min(RATE_LEASE_RANGE_S[1], Math.max(RATE_LEASE_RANGE_S[0], s)) * 100) / 100;
    }

    press(vector, target) {
      this.vector = vector;
      if (this.timer !== null) return;
      this.target = target;
      this.timer = this.setTimer(() => this.tick(), 1000 / this.hz);
      this.tick();
    }

    move(vector) {
      this.vector = vector;
    }

    tick() {
      // A slow link must not queue stale rates behind the newest one.
      if (this.inflight.size >= this.depth) return;
      const target = this.target;
      const body = { yaw_dps: this.vector.yaw_dps, pitch_dps: this.vector.pitch_dps, seq: ++this.seq,
        client: this.client, lease_s: this.lease };
      const sent = this.now();
      const p = Promise.resolve()
        .then(() => this.post('rate', body, target))
        .then((reply) => this.measure(reply, sent))
        .catch(() => undefined);
      this.inflight.add(p);
      p.then(() => this.inflight.delete(p));
    }

    // Status 0 is a request without a reply, no round trip.
    measure(reply, sent) {
      if (!reply || !(reply.status > 0)) return;
      const ms = this.now() - sent;
      this.rttMs = this.rttMs === null ? ms : this.rttMs + (ms - this.rttMs) / 4;
    }

    async release() {
      if (this.timer === null) return;
      this.clearTimer(this.timer);
      this.timer = null;
      const target = this.target;
      const pending = Array.from(this.inflight);
      const stopBody = () => ({ seq: ++this.seq, client: this.client });
      const body = stopBody();
      const first = Promise.resolve().then(() => this.post('stop', body, target));
      if (pending.length) {
        // A rate request still pending may arrive after the first stop; a second stop follows it.
        await Promise.all(pending);
        await first.catch(() => undefined);
        // A press begun meanwhile outranks the pending rate; a second stop would halt it.
        if (this.timer !== null) return first;
        return this.post('stop', stopBody(), target);
      }
      return first;
    }
  }

  function parseAllowed(allowed) {
    const s = String(allowed || '');
    if (s === 'true|false') return { type: 'bool' };
    const m = /^(-?\d+)\.\.(-?\d+)$/.exec(s);
    if (m) return { type: 'int', range: [Number(m[1]), Number(m[2])] };
    if (s) return { type: 'enum', values: s.split('|') };
    return { type: 'text' };
  }

  function normalizeSettings(reply) {
    let table = reply;
    if (table && !Array.isArray(table) && typeof table === 'object') {
      if (table.settings !== undefined) table = table.settings;
      else if (table.data !== undefined) table = table.data;
    }
    let rows = [];
    if (Array.isArray(table)) rows = table;
    else if (table && typeof table === 'object') {
      rows = Object.keys(table).map((k) => Object.assign({ key: k }, table[k]));
    }
    return rows.map((r) => {
      const name = r.key !== undefined ? r.key : r.name;
      let type = r.type;
      let values = r.values;
      let range = r.range;
      if (!type || (type === 'enum' && !values) || (type === 'int' && !range)) {
        const p = parseAllowed(r.allowed);
        type = type || p.type;
        values = values || p.values;
        range = range || p.range;
      }
      return {
        name: String(name),
        type: type,
        values: values ? values.map(String) : null,
        range: range ? [Number(range[0]), Number(range[1])] : null,
        value: known(r.value) ? r.value : null,
        default: known(r.default) ? r.default : null,
        unit: r.unit || '',
        group: r.group || null,
        labels: r.labels && typeof r.labels === 'object' && !Array.isArray(r.labels) ? r.labels : null,
      };
    }).filter((f) => f.name && f.name !== 'undefined');
  }

  function parseSettingInput(field, raw) {
    if (field.type === 'bool') return { ok: true, value: !!raw };
    if (field.type === 'int') {
      const s = String(raw).trim();
      const n = Number(s);
      if (s === '' || !Number.isInteger(n)) {
        return { ok: false, error: JSON.stringify(raw) + ' not a whole number' };
      }
      if (field.range && (n < field.range[0] || n > field.range[1])) {
        return { ok: false, error: n + ' outside ' + field.range[0] + ' to ' + field.range[1] };
      }
      return { ok: true, value: n };
    }
    if (field.type === 'enum') {
      if (field.values && field.values.indexOf(String(raw)) < 0) {
        return { ok: false, error: raw + ' not in ' + field.values.join(', ') };
      }
      return { ok: true, value: String(raw) };
    }
    return { ok: true, value: raw };
  }

  function sameValue(a, b) {
    if (typeof a === 'boolean' || typeof b === 'boolean') return !!a === !!b && a !== undefined && a !== null;
    return String(a) === String(b);
  }

  function unread(field, raw) {
    return raw === '' && (field.value === null || field.value === undefined);
  }

  function known(v) {
    return v !== null && v !== undefined;
  }

  // The camera treats a frame group as one frame: every read-back field of the group goes out with the changed one.
  function groupWrite(fields, field, value) {
    const values = {};
    if (field.group) {
      fields.forEach((f) => {
        if (f.group === field.group && f.name !== field.name && f.read && known(f.value)) values[f.name] = f.value;
      });
    }
    values[field.name] = value;
    return values;
  }

  // Applied only when every sent key reads back; a refused frame keeps the old values, an accepted one the readback.
  function settleWrite(sent, reply, name) {
    const names = Object.keys(sent);
    const applied = (reply && reply.applied) || {};
    const failed = (reply && reply.failed) || {};
    const ignored = (reply && reply.not_applied && typeof reply.not_applied === 'object') ? reply.not_applied : {};
    const values = {};
    const took = (k) => k in applied && !(k in failed) && !(k in ignored) && sameValue(applied[k], sent[k]);
    const ok = !!reply && reply.ok !== false && names.every(took);
    const refused = names.some((k) => k in failed);
    if (!refused) names.forEach((k) => { if (k in applied && known(applied[k])) values[k] = applied[k]; });
    let refusal = '';
    if (!ok) {
      const why = (k) => (k in failed ? String(failed[k]) : k in ignored ? String(ignored[k]) :
        k in applied && !sameValue(applied[k], sent[k]) ? 'not applied' : '');
      const first = why(name) ? name : names.find((k) => why(k));
      refusal = first !== undefined ? why(first) : (reply && reply.message) || 'no reply from the camera';
    }
    return { ok: ok, values: values, refusal: refusal };
  }

  function normalizeStatus(msg) {
    msg = msg || {};
    const node = msg.node || {};
    let cams = msg.cameras || {};
    let list;
    if (Array.isArray(cams)) list = cams.map((c) => Object.assign({}, c.state || {}, c));
    else list = Object.keys(cams).map((k) => Object.assign({ name: k }, cams[k].state || {}, cams[k]));
    list.forEach((c) => delete c.state);
    return { node: node, cameras: list };
  }

  function videoStreams(cam) {
    const v = cam.video;
    const out = [];
    if (!v || typeof v !== 'object') return out;
    const streams = v.streams && typeof v.streams === 'object' ? v.streams : v;
    Object.keys(streams).forEach((k) => {
      const s = streams[k];
      if (typeof s === 'boolean') out.push({ name: k, alive: s });
      else if (s && typeof s === 'object' && ('alive' in s)) out.push({ name: k, alive: !!s.alive });
    });
    return out;
  }

  const gb = (mb) => (mb / 1024).toFixed(1);

  // Free and total space of the camera card from SDC; '' while the camera has not reported it.
  function sdSpace(cam) {
    if (!cam || !finite(cam.sd_free_mb) || !finite(cam.sd_total_mb) || cam.sd_total_mb <= 0) return '';
    return gb(cam.sd_free_mb) + ' GB free of ' + gb(cam.sd_total_mb) + ' GB';
  }

  // sd_present is false before the first SDC answer too; sd_known false marks a card not read yet.
  function noCard(cam) {
    return !!cam && cam.sd_known !== false && cam.sd_present === false;
  }

  function fmtSd(cam) {
    if (noCard(cam)) return 'missing';
    return sdSpace(cam);
  }

  const RECORD_TARGETS = ['card', 'host'];
  // The status lines name each target; System storage is the bridge host.
  const TARGET_NAMES = { card: 'SD card', host: 'System storage' };

  // A target's state in state[key] as the bridge reports it, 'absent' for a target it leaves out, null without a report.
  function reportedTarget(cam, key, target) {
    const r = cam && cam[key] && typeof cam[key] === 'object' ? cam[key] : null;
    if (!r) return null;
    return typeof r[target] === 'string' ? r[target] : 'absent';
  }

  // Photo, record and state per target; unreported, the card follows CAP and REC, the host the profile streams.
  function captureTargets(cam, set) {
    const out = {};
    RECORD_TARGETS.forEach((t) => {
      const rec = reportedTarget(cam, 'recording_targets', t);
      const pho = reportedTarget(cam, 'photo_targets', t);
      const record = hasCap(set, t === 'card' ? 'tag:REC' : 'stream') && rec !== 'absent';
      const photo = hasCap(set, t === 'card' ? 'tag:CAP' : 'stream') && pho !== 'absent';
      const state = rec === null ? (t === 'card' && cam && cam.recording ? 'on' : 'off') : rec;
      out[t] = { shown: record || photo, photo: photo, record: record, state: record ? state : 'absent' };
    });
    return out;
  }

  // Each button acts on the ticked targets able to; while a target records, Record stops every recording target.
  function captureView(cam, set, ticked) {
    const tg = captureTargets(cam, set);
    const tick = ticked || {};
    const on = RECORD_TARGETS.filter((t) => tg[t].record && tg[t].state === 'on');
    const photoTargets = RECORD_TARGETS.filter((t) => tg[t].photo && !!tick[t]);
    const recordTargets = RECORD_TARGETS.filter((t) => tg[t].record && !!tick[t]);
    const recording = on.length > 0;
    return {
      card: { shown: tg.card.shown },
      host: { shown: tg.host.shown },
      photo: { shown: tg.card.photo || tg.host.photo, disabled: !photoTargets.length, body: { targets: photoTargets } },
      record: {
        shown: tg.card.record || tg.host.record, disabled: !recording && !recordTargets.length, on: recording,
        text: recording ? 'Stop recording' : 'Record',
        body: recording ? { on: false, targets: on } : { on: true, targets: recordTargets },
      },
    };
  }

  // Seconds as 00:42, or 1:02:05 past an hour.
  function fmtClock(s) {
    if (!finite(s) || s < 0) return '';
    const t = Math.floor(s);
    const pad = (x) => (x < 10 ? '0' : '') + x;
    const h = Math.floor(t / 3600);
    const mm = pad(Math.floor((t % 3600) / 60)) + ':' + pad(t % 60);
    return h ? h + ':' + mm : mm;
  }

  // The bridge's <target>_s, else seconds since the first status reporting the target recording; null unknown.
  function targetElapsed(cam, target, seenAt, now) {
    const rt = cam && cam.recording_targets && typeof cam.recording_targets === 'object' ? cam.recording_targets : {};
    if (finite(rt[target + '_s'])) return rt[target + '_s'];
    return finite(seenAt) && finite(now) ? Math.max(0, (now - seenAt) / 1000) : null;
  }

  // 'SD card 30.4 GB used / 29.1 GB free', 'SD card missing', '' unread; System storage stays within Folder size cap.
  function storageLine(target, cam, media) {
    const name = TARGET_NAMES[target];
    if (target === 'card') {
      if (noCard(cam)) return name + ' missing';
      if (!sdSpace(cam)) return '';
      return name + ' ' + gb(Math.max(0, cam.sd_total_mb - cam.sd_free_mb)) + ' GB used / ' + gb(cam.sd_free_mb) + ' GB free';
    }
    const m = media && typeof media === 'object' ? media : {};
    if (!finite(m.used_mb) || !finite(m.free_mb)) return '';
    const room = finite(m.max_mb) && m.max_mb > 0 ? Math.min(m.free_mb, Math.max(0, m.max_mb - m.used_mb)) : m.free_mb;
    return name + ' ' + gb(m.used_mb) + ' GB used / ' + gb(Math.max(0, room)) + ' GB free';
  }

  // The fleet table cell: the targets that record, '' while none does.
  function fmtRecording(cam, set) {
    const tg = captureTargets(cam, set);
    const on = RECORD_TARGETS.filter((t) => tg[t].record && tg[t].state === 'on');
    return on.map((t) => TARGET_NAMES[t]).join(' and ');
  }

  const IPV4_RE = /^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)(\.(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)){3}$/;

  // Body of POST network for the address form: {body} to send, or {error}.
  function networkRequest(ipText, gatewayText) {
    const ip = String(ipText || '').trim();
    const gateway = String(gatewayText || '').trim();
    if (!IPV4_RE.test(ip)) return { error: ip ? 'IP address ' + ip + ' is not an IPv4 address' : 'IP address empty' };
    if (gateway && !IPV4_RE.test(gateway)) return { error: gateway + ' is not an IPv4 address' };
    const body = { ip: ip, confirm: true };
    if (gateway) body.gateway = gateway;
    return { body: body };
  }

  // Follow or lock in force as the bridge reports it, '' while it reports neither.
  function followMode(cam) {
    return cam && (cam.follow_mode === 'follow' || cam.follow_mode === 'lock') ? cam.follow_mode : '';
  }

  // Log subject of a camera action in plain words: 'front take photo'.
  function actionSubject(camera, action, words) {
    const w = words || (has(ACTION_WORDS, action) ? ACTION_WORDS[action] : String(action).replace(/_/g, ' '));
    return camera + ' ' + w;
  }

  // A bridge message without the '<camera>.<action>' subject it opens with; the log line names the action in words.
  function withoutSubject(message, camera) {
    const m = String(message === undefined || message === null ? '' : message);
    const head = String(camera || '') + '.';
    if (camera && m.indexOf(head) === 0) {
      const cut = m.indexOf('  ');
      if (cut > head.length && /^[a-z_]+$/.test(m.slice(head.length, cut))) return m.slice(cut + 2);
    }
    return m;
  }

  function streamText(name) {
    const s = String(name || '');
    return s.charAt(0).toUpperCase() + s.slice(1);
  }

  // Width over height of a decoded frame; null until the frame has a size.
  function paneRatio(width, height) {
    return width > 0 && height > 0 ? width / height : null;
  }

  // Grid columns in proportion to each pane's aspect ratio, so panes side by side share one height.
  function previewColumns(ratios) {
    return ratios.map((r) => 'minmax(0, ' + r.toFixed(4) + 'fr)').join(' ');
  }

  function addressedStreams(cam, map) {
    const order = Array.isArray(cam && cam.streams) ? cam.streams.filter((s) => s in map) : [];
    Object.keys(map).forEach((s) => { if (order.indexOf(s) < 0) order.push(s); });
    return order.filter((s) => typeof map[s] === 'string' && map[s]);
  }

  // The camera's own URL of each stream, in the order the status lists the streams.
  function streamUrlRows(cam) {
    const urls = cam && cam.stream_urls && typeof cam.stream_urls === 'object' ? cam.stream_urls : {};
    return addressedStreams(cam, urls).map((s) => ({ name: s, url: urls[s] }));
  }

  // Per stream: the page's host, then the relay port and path the status serves; none without a host or a served port.
  function relayUrlRows(cam, host) {
    const h = String(host || '');
    const paths = cam && cam.relay_paths && typeof cam.relay_paths === 'object' ? cam.relay_paths : {};
    if (!cam || !h || !finite(cam.relay_port)) return [];
    return addressedStreams(cam, paths).map((s) => ({ name: String(s), url: relayBase(cam, h) + paths[s] }));
  }

  // 'rtsp://<host>:<port>', the part every host URL of the camera shares.
  function relayBase(cam, host) {
    return host && cam && finite(cam.relay_port) ? 'rtsp://' + host + ':' + cam.relay_port : '';
  }

  function names(v) {
    if (Array.isArray(v)) {
      return v.map((x) => (x && typeof x === 'object' ? (x.key !== undefined ? x.key : x.name) : x))
        .filter((x) => x !== undefined && x !== null).map(String);
    }
    if (v && typeof v === 'object') return Object.keys(v);
    return [];
  }

  function zoomKindOf(entry, caps) {
    const hz = caps.has_zoom;
    const kind = entry.zoom_kind || caps.zoom_kind || (entry.zoom && entry.zoom.kind) || (hz && typeof hz === 'object' ? hz.kind : '');
    return kind ? String(kind) : 'none';
  }

  // gimbal.mount values a model offers, as the schema serves them.
  function mountOptions(entry, caps) {
    const m = entry.mount;
    if (m && typeof m === 'object' && Array.isArray(m.options)) return m.options.map(String);
    return Array.isArray(caps.mount_modes) ? caps.mount_modes.map(String) : [];
  }

  function capSet(entry) {
    if (!entry || typeof entry !== 'object') return null;
    const caps = entry.capabilities && typeof entry.capabilities === 'object' ? entry.capabilities : entry;
    const cap = {};
    Object.keys(caps).forEach((k) => {
      const v = caps[k];
      if (typeof v === 'boolean') cap[k] = v;
      else if (k === 'has_zoom' && v && typeof v === 'object') cap[k] = !!v.kind && v.kind !== 'none';
    });
    const pick = (a, b) => (a !== undefined && a !== null ? a : b);
    const tag = names(pick(entry.supports, caps.supports));
    const ptz = names(pick(entry.ptz, caps.ptz));
    const ai = pick(pick(entry.ai_functions, caps.ai_functions), entry.ai && entry.ai.functions);
    const zoom = zoomKindOf(entry, caps);
    const mount = mountOptions(entry, caps);
    const features = caps.features && typeof caps.features === 'object' && !Array.isArray(caps.features) ?
      caps.features : {};
    const settings = names(pick(entry.settings, caps.settings));
    names(features.stream_format).forEach((k) => { if (settings.indexOf(k) < 0) settings.push(k); });
    return {
      cap: cap,
      axis: names(pick(entry.axes, caps.axes)),
      stream: names(pick(entry.streams, caps.streams)),
      tag: tag,
      setting: settings,
      feature: featureNames(features),
      ai: names(ai),
      ptz: ptz,
      mount: mount,
      angleHelp: entry.angle_help && typeof entry.angle_help === 'object' ? entry.angle_help : {},
      zoom: zoom,
      zoomStepMax: Number(pick(entry.zoom_step_max, caps.zoom_step_max)) || 0,
      zoomSwitchStep: finite(entry.zoom_switch_step) ? entry.zoom_switch_step : null,
      zoomFactor: zoomFormula(entry.zoom_factor),
      zoomFloorMs: finite(entry.zoom_command_floor_ms) ? entry.zoom_command_floor_ms : ZOOM_FLOOR_MS,
      limits: caps.limits && typeof caps.limits === 'object' ? caps.limits : {},
      settingSpecs: settingSpecs(pick(entry.settings, caps.settings)),
      rateMax: rateMaxSpec(entry, caps),
      model: entry.model ? String(entry.model) : '',
    };
  }

  // A feature the model has: a true flag or a list with entries.
  function featureNames(features) {
    return Object.keys(features || {}).filter((k) => features[k] === true ||
      (Array.isArray(features[k]) && features[k].length > 0));
  }

  // Camera view section a setting goes to, as the schema names it: 'Image' and 'image' read alike.
  function sectionId(name) {
    return String(name || '').toLowerCase().replace(/\band\b/g, ' ').replace(/[^a-z0-9]+/g, '-').replace(/^-+|-+$/g, '');
  }

  // Label, help, section, unit, range, value names, drop-down values and example the schema states per setting.
  function settingSpecs(list) {
    const out = {};
    const text = (v) => (typeof v === 'string' ? v : '');
    (Array.isArray(list) ? list : []).forEach((s) => {
      if (!s || typeof s !== 'object' || typeof s.key !== 'string') return;
      out[s.key] = {
        label: text(s.label), help: text(s.help), section: sectionId(s.section),
        unit: text(s.unit), range: Array.isArray(s.range) && s.range.length === 2 ? s.range : null,
        labels: s.labels && typeof s.labels === 'object' && !Array.isArray(s.labels) ? s.labels : null,
        choices: Array.isArray(s.choices) && s.choices.length ? s.choices : null,
        example: known(s.example) ? s.example : null,
      };
    });
    return out;
  }

  // Without a schema range the full deflection rate spans 1 to the model's speed ceiling times the rate unit.
  function rateMaxSpec(entry, caps) {
    const r = entry.rate_max && typeof entry.rate_max === 'object' ? entry.rate_max : {};
    const limits = caps.limits && typeof caps.limits === 'object' ? caps.limits : {};
    const unit = finite(r.step) && r.step > 0 ? r.step : (finite(entry.rate_unit_dps) && entry.rate_unit_dps > 0 ?
      entry.rate_unit_dps : null);
    let range = Array.isArray(r.range) && finite(r.range[0]) && finite(r.range[1]) ? r.range.slice() : null;
    if (!range && finite(limits.speed_max) && unit) range = [1, Math.round(limits.speed_max * unit * 1000) / 1000];
    return { range: range, step: unit, help: typeof r.help === 'string' ? r.help : '' };
  }

  // {num, per_step} of the zoom factor num / (num - per_step * step); null when either is missing.
  function zoomFormula(zf) {
    if (!zf || typeof zf !== 'object') return null;
    const num = Number(zf.num);
    const perStep = Number(zf.per_step);
    return isFinite(num) && isFinite(perStep) && num > 0 && perStep > 0 ? { num: num, per_step: perStep } : null;
  }

  // Camera keys of GET /api/schema by path: default, range and the per-profile defaults.
  function schemaKeys(body) {
    const out = {};
    const sections = body && body.camera && Array.isArray(body.camera.sections) ? body.camera.sections : [];
    sections.forEach((sec) => (sec && Array.isArray(sec.keys) ? sec.keys : []).forEach((k) => {
      if (k && typeof k.path === 'string') out[k.path] = k;
    }));
    return out;
  }

  // Value of a camera key when the block leaves it out: the profile's value, else the schema default.
  function keyDefault(keys, path, profile) {
    const k = keys && keys[path];
    if (!k) return null;
    const pd = k.profile_defaults;
    if (pd && typeof pd === 'object' && profile in pd) return known(pd[profile]) ? pd[profile] : null;
    return known(k.default) ? k.default : null;
  }

  function getPath(obj, path) {
    let v = obj;
    for (const part of path.split('.')) {
      if (!v || typeof v !== 'object' || !(part in v)) return null;
      v = v[part];
    }
    return known(v) ? v : null;
  }

  function setPath(obj, path, value) {
    const parts = path.split('.');
    let v = obj;
    parts.slice(0, -1).forEach((part) => {
      if (!v[part] || typeof v[part] !== 'object' || Array.isArray(v[part])) v[part] = {};
      v = v[part];
    });
    v[parts[parts.length - 1]] = value;
  }

  // Removes the key and every mapping it leaves empty.
  function deletePath(obj, path) {
    const parts = path.split('.');
    const chain = [obj];
    for (const part of parts.slice(0, -1)) {
      const next = chain[chain.length - 1][part];
      if (!next || typeof next !== 'object') return;
      chain.push(next);
    }
    delete chain[chain.length - 1][parts[parts.length - 1]];
    for (let i = chain.length - 1; i > 0; i--) {
      if (Object.keys(chain[i]).length) break;
      delete chain[i - 1][parts[i - 1]];
    }
  }

  // The ros__parameters block of the configuration view, where the camera blocks sit by name.
  function paramsOf(doc) {
    if (!doc || typeof doc !== 'object') return null;
    const node = Object.keys(doc).map((k) => doc[k]).find((v) => v && typeof v === 'object' && v.ros__parameters);
    return node ? node.ros__parameters : null;
  }

  function shownValue(v) {
    return v === undefined || v === null ? '-' : v === true ? 'on' : v === false ? 'off' : String(v);
  }

  // Hover text of a reset icon: the model and the default the reset restores.
  function defaultTitle(model, value) {
    return (model ? model + ' ' : '') + 'default: ' + shownValue(value);
  }

  // A reset icon shows only where a known value differs from a known default.
  function resetShown(value, def) {
    return known(value) && known(def) && !sameValue(value, def);
  }

  // Factor at a DZM step from the zoom formula; null without one and on the hybrid tele lens.
  function zoomFactorAt(zf, step, lens) {
    if (!zf || !finite(step) || lens === 'tele') return null;
    const d = zf.num - zf.per_step * step;
    return d > 0 ? zf.num / d : null;
  }

  function lensAt(switchStep, step) {
    if (!finite(switchStep) || !finite(step)) return '';
    return step >= switchStep ? 'tele' : 'wide';
  }

  // A tick per preset and at the lens switch; the zoom formula holds on the wide lens only, so none past the switch.
  function zoomTicks(stepMax, zf, switchStep) {
    const ticks = [];
    const add = (step, label) => {
      if (!finite(step) || step < 0 || step > stepMax) return;
      const hit = ticks.find((t) => t.step === step);
      if (hit) hit.label += ' ' + label;
      else ticks.push({ step: step, label: label });
    };
    ZOOM_PRESETS.forEach((p) => {
      if (p === 'original') add(0, p);
      else if (zf) {
        const step = Math.round(zf.num * (1 - 1 / parseFloat(p)) / zf.per_step);
        if (!finite(switchStep) || step < switchStep) add(step, p);
      }
    });
    if (finite(switchStep)) add(switchStep, 'tele');
    return ticks.sort((a, b) => a.step - b.step);
  }

  // Zoom slider label: the factor, and the lens on a hybrid zoom; '' while the step is not known.
  function fmtZoomLabel(step, factor, lens) {
    if (!finite(step)) return '';
    const parts = [];
    if (finite(factor)) parts.push(factor.toFixed(1) + 'x');
    if (lens) parts.push(lens + ' lens');
    return parts.join('  ');
  }

  // Dragging sends the absolute step under the thumb: one command pending, the newest step wins, the floor between two.
  class ZoomSender {
    constructor(send, settle, opts) {
      opts = opts || {};
      this.send = send;
      this.settle = settle;
      this.floorMs = finite(opts.floorMs) && opts.floorMs >= 0 ? opts.floorMs : ZOOM_FLOOR_MS;
      this.now = opts.now || (() => Date.now());
      this.setTimer = opts.setInterval || ((fn, ms) => setInterval(fn, ms));
      this.clearTimer = opts.clearInterval || ((id) => clearInterval(id));
      this.current = null;
      this.wanted = null;
      this.tried = null;
      this.taken = null;
      this.lastAt = -Infinity;
      this.inflight = null;
      this.timer = null;
      this.dragging = false;
      this.settling = false;
    }

    get busy() {
      return this.dragging || this.settling || this.inflight !== null;
    }

    known(step) {
      if (!this.busy && finite(step)) {
        this.current = step;
        this.taken = step;
      }
    }

    drag(step) {
      this.dragging = true;
      this.wanted = step;
      this.pump();
    }

    // A step the camera refused is not sent again during the drag; the release sends it once more.
    pump() {
      if (!this.dragging || this.inflight || this.timer !== null || !finite(this.wanted)) return;
      if (this.wanted === this.tried || this.wanted === this.taken) return;
      const wait = this.lastAt + this.floorMs - this.now();
      if (wait > 0) {
        this.timer = this.setTimer(() => {
          this.cancelTimer();
          this.pump();
        }, wait);
        return;
      }
      this.fire(this.send, this.wanted);
    }

    cancelTimer() {
      if (this.timer !== null) {
        this.clearTimer(this.timer);
        this.timer = null;
      }
    }

    fire(fn, step) {
      this.lastAt = this.now();
      this.tried = step;
      const p = Promise.resolve().then(() => fn({ step: step })).catch(() => null).then((reply) => {
        this.inflight = null;
        if (reply && reply.ok) {
          this.taken = step;
          if (finite(reply.result)) this.current = reply.result;
        }
        this.pump();
        return reply;
      });
      this.inflight = p;
      return p;
    }

    stop() {
      this.dragging = false;
      this.cancelTimer();
    }

    // Sends the final step once, after the pending command and the floor; nothing when the camera accepted it already.
    async release(step) {
      this.dragging = false;
      this.settling = true;
      this.wanted = step;
      this.cancelTimer();
      while (this.inflight) await this.inflight;
      let reply = null;
      if (finite(step) && step !== this.taken) {
        const wait = this.lastAt + this.floorMs - this.now();
        if (wait > 0) {
          await new Promise((resolve) => {
            const id = this.setTimer(() => {
              this.clearTimer(id);
              resolve();
            }, wait);
          });
        }
        reply = await this.fire(this.settle, step);
      }
      this.settling = false;
      return reply;
    }
  }

  function normalizeSchema(reply) {
    const body = reply && reply.body !== undefined ? reply.body : reply;
    const raw = (body && body.profiles) || {};
    const profiles = {};
    const entries = {};
    const take = (k, e) => {
      profiles[k] = capSet(e);
      entries[k] = e;
    };
    if (Array.isArray(raw)) raw.forEach((e) => { if (e && e.name) take(e.name, e); });
    else Object.keys(raw).forEach((k) => take(k, raw[k]));
    const help = body && body.help && typeof body.help === 'object' && !Array.isArray(body.help) ? body.help : {};
    return { profiles: profiles, entries: entries, keys: schemaKeys(body), help: help, view: viewSections(body) };
  }

  // A camera reporting a model variant, such as a C12 Pro on the C12 profile, has the capabilities the status reports.
  function cameraCapSet(entry, own) {
    if (!entry || typeof entry !== 'object') return null;
    if (!own || typeof own !== 'object' || Array.isArray(own)) return capSet(entry);
    const caps = entry.capabilities && typeof entry.capabilities === 'object' ? entry.capabilities : {};
    return capSet(Object.assign({}, entry, { capabilities: Object.assign({}, caps, own) }));
  }

  // Schema view sections in page order: id, title, open by default, fold targets below the floor and the joined title.
  function viewSections(body) {
    const list = body && body.view && Array.isArray(body.view.sections) ? body.view.sections : [];
    return list.filter((s) => s && typeof s.id === 'string').map((s) => ({
      id: s.id, name: typeof s.name === 'string' ? s.name : '', open: s.open === true,
      fold: Array.isArray(s.fold) ? s.fold.map(String) : [],
      foldedTitle: typeof s.folded_title === 'string' ? s.folded_title : '',
    }));
  }

  function capAlternative(set, alt) {
    if (alt === 'any') return true;
    if (!set) return false;
    const i = alt.indexOf(':');
    const kind = i < 0 ? alt : alt.slice(0, i);
    const name = i < 0 ? '' : alt.slice(i + 1);
    if (CAP_KINDS.indexOf(kind) < 0) return false;
    if (kind === 'zoom') return name ? set.zoom === name : set.zoom !== 'none';
    if (kind === 'cap') return !!name && set.cap[name] === true;
    const list = set[kind] || [];
    return name ? list.indexOf(name) >= 0 : list.length > 0;
  }

  function hasCap(set, expr) {
    const tokens = String(expr || '').trim().split(/\s+/).filter(Boolean);
    if (!tokens.length) return false;
    return tokens.every((t) => t.split('|').some((alt) => capAlternative(set, alt)));
  }

  // A camera view section with fewer controls than this on a model joins its first fold target that contains controls.
  const SECTION_FLOOR = 3;

  // rules: [section, targets] in page order; a section below the floor joins its first target with controls, cascading.
  function foldSections(counts, floor, rules) {
    const n = Object.assign({}, counts);
    const into = {};
    const min = finite(floor) ? floor : SECTION_FLOOR;
    (rules || []).forEach(([sec, targets]) => {
      if (!(n[sec] > 0) || n[sec] >= min || !targets.length) return;
      const to = targets.find((x) => n[x] > 0);
      if (!to) return;
      into[sec] = to;
      n[to] += n[sec];
      n[sec] = 0;
    });
    return { into: into, counts: n };
  }

  // Example entry of a field: the one the schema states, else the middle of its range on its step, never its default.
  function fieldExample(stated, range, def, step) {
    if (known(stated) && stated !== '') return String(stated);
    if (!Array.isArray(range) || !finite(range[0]) || !finite(range[1]) || range[1] < range[0]) return '';
    const unit = finite(step) && step > 0 ? step : 1;
    const round = (v) => Math.round(v / unit) * unit;
    let v = Math.min(range[1], Math.max(range[0], round((range[0] + range[1]) / 2)));
    if (known(def) && sameValue(v, def)) v = v + unit <= range[1] ? v + unit : v - unit;
    return String(Number(v.toFixed(6)));
  }

  function streamChoices(set) {
    const s = (set && set.stream) || [];
    return s.length > 1 ? s.concat(['both']) : s.slice();
  }

  function zoomTitle(set) {
    return (set && ZOOM_TITLES[set.zoom]) || '';
  }

  function fmtBytes(n) {
    if (!finite(n) || n < 0) return '-';
    if (n < 1024) return n + ' B';
    const units = ['KB', 'MB', 'GB', 'TB'];
    let v = n / 1024;
    let i = 0;
    while (v >= 1024 && i < units.length - 1) {
      v /= 1024;
      i += 1;
    }
    return (v >= 100 ? Math.round(v) : v.toFixed(1)) + ' ' + units[i];
  }

  function fmtDuration(s) {
    if (!finite(s) || s < 0) return '';
    const t = Math.round(s);
    const h = Math.floor(t / 3600);
    const m = Math.floor((t % 3600) / 60);
    const pad = (x) => (x < 10 ? '0' : '') + x;
    return (h ? h + ':' + pad(m) : String(m)) + ':' + pad(t % 60);
  }

  // The one word the last error names, by the frame tag or the bridge's word its message opens with.
  const ERROR_KINDS = {
    link: 'link', udp: 'link', tcp: 'link',
    VER: 'firmware', MOD: 'firmware', HWV: 'firmware', UID: 'firmware', hardware: 'firmware',
    'gimbal version': 'firmware',
    gimbal: 'gimbal', calibrate: 'gimbal',
    GAA: 'attitude', GAC: 'attitude', GAR: 'attitude', FAE: 'attitude', FAI: 'attitude', attitude: 'attitude',
    PTZ: 'control', GDM: 'control', GOT: 'control', GSM: 'control', GSP: 'control', GSY: 'control', GSR: 'control',
    GAM: 'control', GAP: 'control', GAY: 'control', DZM: 'control', SLR: 'control', ptz: 'control', angle: 'control',
    center: 'control', point: 'control', stop: 'control', rate: 'control', relative: 'control', move_relative: 'control',
    follow: 'control', yaw: 'control', pitch: 'control', zoom: 'control', lens: 'control', range: 'control',
    SUM: 'tracking', tracking: 'tracking', 'point tracking': 'tracking',
    REC: 'media', CAP: 'media', SDC: 'media', capture: 'media', record: 'media',
    IET: 'settings', VOM: 'settings', VID: 'settings', EXT: 'settings', IMG: 'settings', AWB: 'settings',
    IQE: 'settings', TAS: 'settings', TSM: 'settings', TTR: 'settings', TAR: 'settings', TGM: 'settings',
    TDI: 'settings', TIC: 'settings', TIB: 'settings', reload: 'settings', mount: 'settings', nose: 'settings',
    install: 'settings', thermal: 'settings',
    IPV: 'network', GTW: 'network', DNS: 'network', BNS: 'network', address: 'network', gateway: 'network',
    moved: 'network', network: 'network',
    RTF: 'maintenance', RST: 'maintenance', 'network reset': 'maintenance',
    TIM: 'clock', clock: 'clock',
    ai: 'AI',
  };

  // A subject the table lacks reads settings for a setting name, else camera for a fault and command otherwise.
  function errorKind(cam) {
    const c = cam || {};
    const words = String(typeof c.last_error === 'string' ? c.last_error : '').trim().split(/\s+/);
    const tag = words[0] || '';
    const bare = (w) => String(w || '').toLowerCase().replace(/[:,]+$/, '');
    const word = bare(tag);
    const hit = [word + ' ' + bare(words[1]), /^[A-Z]{3}$/.test(tag) ? tag : word].find((k) => has(ERROR_KINDS, k));
    if (hit) return ERROR_KINDS[hit];
    const settings = c.settings && typeof c.settings === 'object' ? c.settings : {};
    if (/^[a-z][a-z0-9_]*\.[a-z0-9_.]+$/.test(word) || has(settings, word)) {
      return 'settings';
    }
    return c.last_error_kind === 'fault' ? 'camera' : 'command';
  }

  // Another unit answering at the address a camera is configured on, as the bridge words it; '' while none does.
  function collisionText(name, cam) {
    const c = cam ? cam.collision : null;
    if (typeof c === 'string') return c;
    if (!c || typeof c !== 'object' || !c.ip) return '';
    return name + ' address ' + c.ip + ' in use by ' + (c.model || 'another camera');
  }

  // The camera's own unit found at another address; {ip, text}, null while it answers where it is configured.
  function followOffer(name, cam) {
    const raw = cam ? cam.follow_offer : null;
    const ip = typeof raw === 'string' ? raw : (raw && typeof raw === 'object' && typeof raw.ip === 'string' ? raw.ip : '');
    if (!ip) return null;
    const text = raw && typeof raw === 'object' && typeof raw.text === 'string' && raw.text ? raw.text
      : name + ' found at ' + ip;
    return { ip: ip, text: text };
  }

  // '12 s ago', '5 min ago' past 120 s, '3 h ago' past 120 min.
  function fmtAge(s) {
    if (!finite(s)) return '';
    const t = Math.max(0, s);
    if (t < 120) return Math.round(t) + ' s ago';
    if (t < 7200) return Math.round(t / 60) + ' min ago';
    return Math.round(t / 3600) + ' h ago';
  }

  // {text, cls} per item id, null for an item with nothing to show; page carries the media folder figures and link loss.
  function statusStrip(cam, set, nodeTime, elapsed, page) {
    const c = cam || {};
    const p = page || {};
    const out = {};
    out['strip-link'] = p.lost ? { text: 'Link lost', cls: 'bad' } :
      c.connected ? null : { text: 'Link down', cls: 'bad' };
    const tg = captureTargets(c, set);
    const on = RECORD_TARGETS.filter((t) => tg[t].record && tg[t].state === 'on');
    const clock = (t) => (elapsed && finite(elapsed[t]) ? ' ' + fmtClock(elapsed[t]) : '');
    out['strip-recording'] = on.length ? { text: 'Recording ' + on.map((t) => TARGET_NAMES[t] + clock(t)).join(', '),
      cls: 'ok' } : null;
    out['strip-range'] = c.ranging === true && finite(c.range_m) ? { text: 'Range ' + c.range_m.toFixed(1) + ' m',
      cls: '' } : null;
    const sd = storageLine('card', c);
    out['strip-sd'] = sd ? { text: sd, cls: noCard(c) ? 'bad' : '' } : null;
    const host = storageLine('host', c, p.media);
    out['strip-host'] = host ? { text: host, cls: '' } : null;
    const err = typeof c.last_error === 'string' && c.last_error.trim();
    const age = finite(nodeTime) && finite(c.last_error_unix) ? fmtAge(nodeTime - c.last_error_unix) : '';
    out['last-error'] = err ? { text: 'Last error' + (age ? ' ' + age : '') + ': ' + errorKind(c),
      cls: c.last_error_kind === 'fault' ? 'bad' : 'refused' } : null;
    return out;
  }

  // Speed scale: 0.1 at the last zoom step, 0.4 on the thermal view; a step not read yet is no zoom.
  function zoomRateScale(marked, step, stepMax, thermal) {
    if (!marked) return 1;
    if (thermal) return THERMAL_RATE_SCALE;
    if (!(stepMax > 0) || !finite(step) || step < 0) return 1;
    const z = Math.min(step, stepMax);
    return ((stepMax - z) / stepMax) * 0.9 + 0.1;
  }

  // A pushed camera list change as {names, kind}; null for a line that is no JSON object.
  function fleetEvent(text) {
    let data;
    try {
      data = typeof text === 'string' ? JSON.parse(text) : text;
    } catch (e) {
      return null;
    }
    if (!data || typeof data !== 'object' || Array.isArray(data)) return null;
    const names = Array.isArray(data.rebuild) ? data.rebuild.filter((n) => typeof n === 'string' && n) : [];
    return { names: names, kind: typeof data.kind === 'string' ? data.kind : '' };
  }

  // A rename keeps the view on the new name; a removed camera is replaced by the first linked one, else None.
  function nextCamera(shown, listed, named, linked) {
    if (!shown || listed.indexOf(shown) >= 0) return shown || null;
    const renamed = (named || []).find((n) => listed.indexOf(n) >= 0);
    return renamed || (linked || [])[0] || null;
  }

  function percent(v) {
    return String(Math.round(v * 10000) / 100) + '%';
  }

  // The boxes of one stream's pane as percents of the frame; a box without its stream belongs to the main one.
  function targetBoxes(targets, stream, mainStream) {
    if (!Array.isArray(targets)) return [];
    return targets.filter((b) => b && typeof b === 'object' && [b.x0, b.y0, b.x1, b.y1].every(finite) &&
      b.x1 > b.x0 && b.y1 > b.y0 && (b.stream || mainStream) === stream).map((b) => ({
      text: [b.class ? SkyUI.plainText(b.class) : 'Target',
        finite(b.confidence) ? Math.round(b.confidence * 100) + ' %' : ''].filter(Boolean).join(' '),
      left: percent(b.x0), top: percent(b.y0), width: percent(b.x1 - b.x0), height: percent(b.y1 - b.y0),
    }));
  }

  // The landing target the camera reports as percents of the frame; null with none.
  function landingPoint(landing) {
    if (!landing || typeof landing !== 'object' || !finite(landing.x) || !finite(landing.y)) return null;
    if (landing.x < 0 || landing.x > 1 || landing.y < 0 || landing.y > 1) return null;
    return { left: percent(landing.x), top: percent(landing.y) };
  }

  // Resends inside the camera's 0.5 s command silence stop; a reply pending at release gets a second stop.
  class HoldSender extends RateSender {
    constructor(post, opts) {
      super((kind, body, target) => post({ continuous: kind === 'rate' ? this.direction : 0 }, target),
        Object.assign({ depth: 1 }, opts));
      this.direction = 0;
    }

    press(direction, target) {
      if (this.held) return;
      this.direction = direction;
      super.press(this.vector, target);
    }
  }

  function calPattern(board) {
    const p = board && typeof board === 'object' ? board.pattern : '';
    return has(CAL_PATTERNS, p) ? p : 'chessboard';
  }

  // Circles on a circle grid, else count_unit, else the bridge's unit: squares on ChArUco, inner corners otherwise.
  function calCountUnit(board) {
    const pattern = calPattern(board);
    if (CAL_PATTERNS[pattern].circles) return 'circles';
    const u = board && typeof board === 'object' ? board.count_unit : '';
    if (has(CAL_COUNT_UNITS, u)) return u;
    return pattern === 'charuco' ? 'squares' : 'corners';
  }

  function calLensModel(board) {
    const m = board && typeof board === 'object' ? board.lens_model : '';
    return CAL_LENS_MODELS.indexOf(m) >= 0 ? m : CAL_LENS_MODELS[0];
  }

  // Per axis a chessboard has one more square than inner corners, ChArUco one corner fewer than its 4 or more squares.
  function calCountRange(board) {
    const pattern = calPattern(board);
    const unit = calCountUnit(board);
    const lo = CAL_COUNTS[0];
    const hi = CAL_COUNTS[1];
    if (pattern === 'chessboard' && unit === 'squares') return [lo + 1, hi + 1];
    if (pattern === 'charuco') return unit === 'squares' ? [lo + 1, hi] : [lo, hi - 1];
    return [lo, hi];
  }

  // A count field names its unit: 'Columns, inner corners', 'Rows, squares' or 'Columns, circles'.
  function calCountLabel(base, unit) {
    return base + ', ' + (CAL_COUNT_UNITS[unit] || unit);
  }

  // The board with its counts in the other unit: a board has one square more than inner corners on each axis.
  function calBoardInUnit(board, unit) {
    const b = Object.assign({}, board);
    const from = calCountUnit(b);
    if (from === 'circles' || !has(CAL_COUNT_UNITS, unit)) return b;
    if (from !== unit) {
      const d = unit === 'squares' ? 1 : -1;
      ['cols', 'rows'].forEach((k) => { if (finite(b[k])) b[k] += d; });
    }
    b.count_unit = unit;
    return b;
  }

  // Pattern, its fields with sizes in mm, the count unit except on a circle grid, and the lens model.
  function calBoardRequest(board) {
    const b = board && typeof board === 'object' && !Array.isArray(board) ? board : {};
    const pattern = calPattern(b);
    const out = { pattern: pattern };
    CAL_PATTERNS[pattern].fields.forEach(([, key]) => {
      out[key] = key === 'dictionary' ? String(b[key] || CAL_DICTIONARIES[0]) : Number(b[key]);
    });
    const unit = calCountUnit(b);
    if (unit !== 'circles') out.count_unit = unit;
    out.lens_model = calLensModel(b);
    return out;
  }

  // One stream's calibration, the first unless named: readout text, the capture hint, and Calibrate and Remove offered.
  function lensCalView(cam, stream) {
    const all = cam && cam.lens_calibration && typeof cam.lens_calibration === 'object' &&
      !Array.isArray(cam.lens_calibration) ? cam.lens_calibration : null;
    const name = stream || (all ? Object.keys(all)[0] : '') || '';
    const s = all && all[name] && typeof all[name] === 'object' ? all[name] : null;
    if (!s) return null;
    const mode = s.mode === true;
    const phase = typeof s.phase === 'string' && s.phase ? s.phase : (mode ? 'capturing' : 'off');
    const frames = finite(s.frames) ? s.frames : 0;
    const min = finite(s.frames_min) ? s.frames_min : 0;
    const obj = (x) => (x && typeof x === 'object' && !Array.isArray(x) ? x : null);
    const result = obj(s.result) || obj(s.solved);
    const message = typeof s.message === 'string' ? s.message : '';
    const stored = s.stored === true;
    let text = '';
    if (mode) text = phase === 'solving' ? 'Solving ' + frames + ' frames' : message;
    else if (phase === 'solving') text = '';
    else if (phase === 'saved') {
      const px = result ? result.rms_px : undefined;
      text = 'Saved ' + (result && typeof result.path === 'string' ? result.path : 'the calibration') + ', error ' +
        (finite(px) ? px.toFixed(2) : '-') + ' px';
    } else if (phase === 'solved') {
      const n = result && finite(result.frames) ? result.frames : frames;
      const px = result ? [result.rms_px, result.rms].find(finite) : undefined;
      // Names the model solved: after the solve the Lens model buttons unlock and can show another one.
      const model = [result, obj(s.solved), obj(s.board)].map((x) => (x ? x.lens_model : ''))
        .find((m) => CAL_LENS_MODELS.indexOf(m) >= 0);
      text = 'Solved ' + (model ? model + ', ' : '') + n + ' frames, error ' +
        (finite(px) ? px.toFixed(2) : '-') + ' px';
    } else if (phase === 'failed') text = message;
    else if (frames > 0) text = frames + (frames === 1 ? ' frame kept' : ' frames kept');
    // The counter beside Stop calibration: the kept frames, against the solve minimum until it is reached.
    const counter = !mode ? '' : (frames < min ? frames + ' of ' + min + ' frames' : frames + ' frames');
    return {
      stream: name, mode: mode, preview: !mode && s.preview === true, phase: phase, frames: frames, framesMin: min,
      found: s.found === true, stored: stored,
      file: typeof s.file === 'string' ? s.file : '', board: obj(s.board),
      result: result, message: message, text: text, counter: counter, coverage: obj(s.coverage) || {},
      hint: mode && phase !== 'starting', calibrate: mode && phase === 'capturing' && min > 0 && frames >= min,
      remove: !mode && stored,
    };
  }

  // Remove calibration asks this on the camera view and on the configuration page.
  function removeCalibrationConfirm(label, stream) {
    return 'Remove ' + label + ' ' + stream + ' calibration?';
  }

  // Points arrive as fractions of the frame; the line follows the detection order of a chessboard or circle grid.
  function cornerOverlay(points, frameSize, pattern, found) {
    const w = Array.isArray(frameSize) && finite(frameSize[0]) && frameSize[0] > 0 ? frameSize[0] : 0;
    const h = Array.isArray(frameSize) && finite(frameSize[1]) && frameSize[1] > 0 ? frameSize[1] : 0;
    if (!w || !h) return null;
    const fmt = (v) => String(Math.round(v * 10) / 10);
    const pts = (Array.isArray(points) ? points : [])
      .filter((p) => Array.isArray(p) && finite(p[0]) && finite(p[1]))
      .map((p) => [p[0] * w, p[1] * h]);
    const dots = pts.map((p) => 'M' + fmt(p[0]) + ' ' + fmt(p[1]) + 'h0').join('');
    const line = found && pattern !== 'charuco' && pts.length > 1 ?
      'M' + pts.map((p) => fmt(p[0]) + ' ' + fmt(p[1])).join('L') : '';
    return { viewBox: '0 0 ' + w + ' ' + h, line: line, dots: dots, found: !!found };
  }

  // Whether a key press lands in a field the operator types in.
  function typingTarget(t) {
    if (!t || typeof t !== 'object') return false;
    const tag = String(t.tagName || '').toUpperCase();
    if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
    if (tag === 'INPUT') return TYPING_INPUTS.indexOf(String(t.type || 'text').toLowerCase()) >= 0;
    return t.isContentEditable === true;
  }

  // 'capture' on a first keydown, 'block' on repeats and keyup so no focused control activates, 'pass' otherwise.
  function spaceAction(ev, modeOn) {
    if (!modeOn || !ev) return 'pass';
    if (!(ev.key === ' ' || ev.key === 'Spacebar' || ev.code === 'Space')) return 'pass';
    if (ev.ctrlKey || ev.altKey || ev.metaKey || ev.shiftKey) return 'pass';
    if (typingTarget(ev.target)) return 'pass';
    return ev.type === 'keydown' && !ev.repeat ? 'capture' : 'block';
  }

  const Sky = {
    RATE_HZ, ROUTES, ZOOM_PRESETS, RESET_TEXT, CAL_PATTERNS, CAL_DICTIONARIES, calBoardRequest, calCountRange,
    calBoardInUnit, lensCalView, cornerOverlay, typingTarget, spaceAction, removeCalibrationConfirm, zoomFactorAt,
    zoomTicks, keyDefault, getPath, setPath, deletePath, paramsOf, makeApi, REQUEST_WAIT_MS, joystickVector,
    normalizeSettings, settingShown, unread, settleWrite, normalizeStatus, videoStreams, fmtSd, capSet,
    normalizeSchema, hasCap, zoomTitle, TARGET_NAMES, captureTargets, captureView, targetElapsed, storageLine,
    fmtRecording, entryOf, streamText, networkRequest, followMode, withoutSubject, collisionText, followOffer, fmtAge,
    statusStrip, queryString, fmtBytes, fmtDuration, cameraCapSet, zoomRateScale, fleetEvent, HoldSender, finite,
    RateSender, relayUrlRows,
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = Sky;
  root.Sky = Sky;

  if (typeof document === 'undefined') return;

  Sky.api = makeApi((p, i) => root.fetch(p, i));

  function el(tag, attrs, children) {
    const n = document.createElement(tag);
    if (attrs) {
      Object.keys(attrs).forEach((k) => {
        const v = attrs[k];
        if (v === undefined || v === null || v === false) return;
        if (k === 'text') n.textContent = v;
        else if (k === 'class') n.className = v;
        else if (k.slice(0, 2) === 'on') n.addEventListener(k.slice(2), v);
        else if (k in n && typeof v !== 'string') n[k] = v;
        else n.setAttribute(k, v === true ? '' : v);
      });
    }
    (children || []).forEach((c) => {
      if (c === null || c === undefined) return;
      n.appendChild(typeof c === 'string' ? document.createTextNode(c) : c);
    });
    return n;
  }
  Sky.el = el;

  function makeLog(listEl) {
    return function log(subject, reply) {
      const ok = reply && reply.ok;
      const t = new Date().toTimeString().slice(0, 8);
      const msg = reply && reply.message ? reply.message : (ok ? 'ok' : 'failed');
      // A server message already opens with its subject, as 'c12.record' for 'c12 record'; the line names it once.
      const s = String(subject);
      const named = msg.indexOf(s.replace(/ /g, '.') + '  ') === 0 || msg.indexOf(s + '  ') === 0;
      const li = el('li', { class: ok ? 'ok' : 'bad', text: t + '  ' + (named ? msg : s + '  ' + msg) });
      listEl.insertBefore(li, listEl.firstChild);
      while (listEl.children.length > LOG_LIMIT) listEl.removeChild(listEl.lastChild);
    };
  }
  Sky.makeLog = makeLog;

  function linkPages() {
    document.querySelectorAll('a[data-route]').forEach((a) => {
      a.href = ROUTES[a.getAttribute('data-route')];
    });
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', linkPages);
  else linkPages();

  if (!document.getElementById('control-root')) return;

  Sky.api = makeApi((p, i) => root.fetch(p, i), REQUEST_WAIT_MS);

  const ui = {};
  let fleet = { node: {}, cameras: [] };
  // A photo reply can arrive within a frame; the button stays coloured this long so the press shows.
  const PHOTO_SHOWN_MS = 400;
  // Photos under way per camera name.
  const photosTaking = {};
  let schema = { profiles: {}, keys: {}, help: {}, view: [] };
  let selected = null;
  // Seconds a selected camera's link is awaited: the time after which the bridge reports a link lost.
  const LINK_WAIT_S = 10;
  // The selected camera awaiting its link, as {name}; null while none is pending.
  let connecting = null;
  // True until a camera is selected from the camera list.
  let autoPick = true;
  let gatedKey = null;
  let settingsFields = [];
  let settingsBound = {};
  let settingsQueue = {};
  let previewOn = false;
  let streamPick = '';
  // Camera whose stored stream choice the preview has taken; the choice comes from the status once per camera.
  let streamPickFor = '';
  // The selected camera's file; empty until read.
  let camConfig = {};
  // Cameras whose written start keys are pending a restart, as the bridge last reported them.
  let restartPending = [];
  let zoomSender = null;
  const resets = {};
  let slotStreams = [];
  let slotFailed = [];
  let slotLoaded = [];
  // Page clock since each pane has shown no new frames; null while its stream delivers.
  let slotStaleSince = [];
  let previewRetries = 0;
  // A pane without new frames this long gets a new connection.
  const PREVIEW_STALL_MS = 10000;
  // The event stream counts as lost after four status periods without a status, never less than this.
  const LINK_SILENCE_MS = 5000;
  const LINK_WATCH_MS = 1000;
  let events = null;
  let lastStatusAt = 0;
  // True from a lost event stream until its next status.
  let linkLost = false;
  // 'camera/stream' to the aspect ratio of its last decoded frame: a pane reopens at its stream's shape.
  const streamRatios = {};
  let streamUrlKey = '';
  let limitsKey = '';
  let log = () => undefined;
  // Capture box being written, by target; the box keeps the value sent until the reply.
  const boxPending = {};
  // 'camera|target' to the page clock at the first status that reported that target recording.
  const recordSeen = {};
  // Per switch: a change pending, and the refusal of the last change, shown until the next change.
  const switches = { follow: { pending: false, refusal: '' }, ranging: { pending: false, refusal: '' },
    ai: { pending: false, refusal: '' } };
  // Cap sets of a camera's model in force, by profile and capabilities.
  let capsCache = {};
  // The AI switch state this page last set, by camera, shown until the camera reports its own.
  const aiSet = {};
  // The held zoom button of a model without zoom steps.
  const zoomHold = new HoldSender((body, target) => postQuiet(target, 'zoom', body));

  // Element of each camera view section; its controls sit in the element '<section>-body'.
  const SECTIONS = {
    manual: 'manual-section', image: 'image-section', video: 'video-section', angle: 'angle-group',
    calibration: 'calibration-group', maintenance: 'maintenance-section',
  };
  const CAMERA_SECTIONS = Object.keys(SECTIONS);
  // A setting the schema places in no slotted section goes to Video; Manual operation holds no setting slot.
  const SETTING_SLOTS = { image: 'image-settings', video: 'video-settings' };
  const SETTING_FALLBACK = 'video';
  // The Advanced fold of the Video section and the Video settings it holds in a slot of its own.
  const VIDEO_ADVANCED_FOLD = 'video-advanced';
  const VIDEO_ADVANCED_SLOT = 'video-advanced-settings';
  const VIDEO_ADVANCED_SETTINGS = ['osd'];
  const CONTROL_TAGS = ['button', 'input', 'select', 'textarea'];
  // Fleet defaults for a file that sets neither the camera nor the node recording targets.
  const TARGET_DEFAULTS = { card: true, host: false };

  const SLOTS = [
    { slot: 'previewSlot', img: 'previewImg', hint: 'previewHint', stale: 'previewStale' },
    { slot: 'previewSlot2', img: 'previewImg2', hint: 'previewHint2', stale: 'previewStale2' },
  ];
  // The board corner overlay of each pane: the frame the corners were found in, under them.
  const CORNERS = [
    { svg: 'calCorners', frame: 'calCornersFrame', line: 'calCornersLine', dots: 'calCornersDots' },
    { svg: 'calCorners2', frame: 'calCornersFrame2', line: 'calCornersLine2', dots: 'calCornersDots2' },
  ];
  // Calibration: on or off, board draft and its edits, last status board, requests in flight, corners drawn.
  const CAL_DRAFT = { pattern: 'chessboard', count_unit: 'corners', lens_model: 'pinhole' };
  let calOpen = false;
  let calDraft = Object.assign({}, CAL_DRAFT);
  let calDraftEdited = false;
  let calBoardShown = '';
  let calRunShown = '';
  let calBusy = false;
  let calCapturing = false;
  // The board preview: last post, its time, retry allowed, post in flight, refusal shown, where it runs, edit timer.
  let calPreviewSent = '';
  let calPreviewAt = 0;
  let calPreviewRetry = true;
  let calPreviewBusy = false;
  let calPreviewSaid = false;
  let calPreviewOf = null;
  let calPreviewTimer = null;
  let cornersInflight = false;
  let cornersSeq = null;
  let cornersSlot = -1;
  let cornersEpoch = 0;
  // The reason the status gives for the zoom lock as the controls show it; null until rendered.
  let zoomLockShown = null;

  // One action log line: the subject in plain words, then the bridge's answer without its own subject.
  function logAs(subject, reply, camera) {
    const msg = reply && reply.message ? withoutSubject(reply.message, camera) : '';
    log(subject, Object.assign({}, reply, { message: msg }));
  }

  function post(action, body, target, words) {
    const name = target || selected;
    if (!name) return Promise.resolve({ ok: false, message: 'no camera selected' });
    if (action === 'rate') return postQuiet(name, action, body || {});
    return Sky.api('POST', ROUTES.action(name, action), body || {}).then((reply) => {
      if (!reply.ok || reply.message) logAs(actionSubject(labelOf(name), action, words), reply, name);
      return reply;
    });
  }

  // Held and dragged controls resend every tick: only the first failure of a run is logged.
  const failing = {};
  function postQuiet(name, action, body) {
    return Sky.api('POST', ROUTES.action(name, action), body).then((reply) => {
      if (!reply.ok && !failing[action]) logAs(actionSubject(labelOf(name), action), reply, name);
      failing[action] = !reply.ok;
      return reply;
    });
  }

  // The name a camera shows everywhere on the page: its model alone without a name of its own, else 'NAME (MODEL)'.
  function labelOf(name) {
    const c = fleet.cameras.find((x) => x.name === name);
    return c ? SkyUI.cameraLabel(name, c.model, c.profile) : String(name || '');
  }

  const sender = new RateSender(post);

  function currentCam() {
    return fleet.cameras.find((c) => c.name === selected) || null;
  }

  function ownCaps(cam) {
    const own = cam && cam.capabilities;
    return own && typeof own === 'object' && !Array.isArray(own) ? own : null;
  }

  // What gates the controls: the profile and the camera's own capabilities, but its limits, which follow the mount.
  function gateOf(cam) {
    const own = ownCaps(cam);
    if (!cam || !own) return cam ? String(cam.profile) : '';
    const rest = Object.assign({}, own);
    delete rest.limits;
    return cam.profile + '|' + JSON.stringify(rest);
  }

  // The cap set of the model in force: the status capabilities of the camera over its profile's.
  function capsOf(cam) {
    if (!cam) return null;
    const base = schema.profiles[cam.profile] || null;
    const own = ownCaps(cam);
    const entry = entryOf(cam, schema.entries);
    if (!base || !own || !entry) return base;
    const key = gateOf(cam) + '|' + (entry.model || '') + '|' + JSON.stringify(own.limits || null);
    if (!has(capsCache, key)) capsCache[key] = cameraCapSet(entry, own);
    return capsCache[key];
  }

  // The schema entry a camera's controls follow: the variant entry its status serves, else its profile file's.
  function entryOf(cam, entries) {
    if (cam && cam.entry && typeof cam.entry === 'object' && !Array.isArray(cam.entry)) return cam.entry;
    return cam && entries && has(entries, cam.profile) ? entries[cam.profile] : null;
  }

  function currentCaps() {
    return capsOf(currentCam());
  }

  function applyGates(set) {
    document.querySelectorAll('[data-cap]').forEach((n) => {
      absent(n, !hasCap(set, n.getAttribute('data-cap')));
    });
  }

  function absent(n, on) {
    n.classList.toggle('absent', on);
    n.hidden = on;
  }

  function setPressed(b, on) {
    b.setAttribute('aria-pressed', on ? 'true' : 'false');
    b.classList.toggle('active', on);
  }

  function choiceButton(value, cap, active, onclick) {
    return el('button', { type: 'button', class: active ? 'active' : '', 'data-cap': cap, 'aria-pressed': active ? 'true' : 'false', text: value, onclick: onclick });
  }

  function sectionOf(id) {
    return $id(SECTIONS[id]);
  }

  function bodyOf(id) {
    return $id(id + '-body');
  }

  // Whether n sits in a settings slot below stop: the schema fills a slot, so its fields are counted from the schema.
  function inSlot(n, stop) {
    for (let x = n; x && x !== stop; x = x.parentNode) {
      if (x.classList && x.classList.contains('settings-slot')) return true;
    }
    return false;
  }

  // Whether every data-cap from n up to stop matches the model.
  function capsHold(set, n, stop) {
    for (let x = n; x && x !== stop; x = x.parentNode) {
      const cap = x.getAttribute ? x.getAttribute('data-cap') : null;
      if (cap && !hasCap(set, cap)) return false;
    }
    return true;
  }

  // Controls the markup of a section body contains for the model in every state; reset icons are no control.
  function markupControls(body, set) {
    let n = 0;
    CONTROL_TAGS.forEach((tag) => body.querySelectorAll(tag).forEach((c) => {
      if (c.id && !c.classList.contains('reset') && !inSlot(c, body) && capsHold(set, c, body)) n += 1;
    }));
    body.querySelectorAll('[role]').forEach((c) => {
      if (c.getAttribute('role') === 'application' && capsHold(set, c, body)) n += 1;
    });
    return n;
  }

  // Slot of a setting: the section the schema names, else Video.
  function settingSection(set, key) {
    const spec = (set && set.settingSpecs && set.settingSpecs[key]) || {};
    return SETTING_SLOTS[spec.section] ? spec.section : SETTING_FALLBACK;
  }

  // Slot element of a setting: the Advanced fold of Video for a setting it holds, else the slot of its section.
  function settingSlot(set, key) {
    const section = settingSection(set, key);
    const advanced = section === 'video' && VIDEO_ADVANCED_SETTINGS.indexOf(key) >= 0;
    return $id(advanced ? VIDEO_ADVANCED_SLOT : SETTING_SLOTS[section]);
  }

  // The Advanced fold of Video is absent while it holds no setting and the model has no thermal vignetting correction.
  function placeVideoAdvanced(set) {
    const fold = $id(VIDEO_ADVANCED_FOLD);
    if (!fold) return;
    absent(fold, !$id(VIDEO_ADVANCED_SLOT).children.length && !hasCap(set, 'cap:can_correct_vignetting'));
  }

  // Controls each section contains for the model: its markup's and the settings the schema places in it.
  function sectionCounts(set) {
    const counts = {};
    CAMERA_SECTIONS.forEach((id) => {
      const sec = sectionOf(id);
      const body = bodyOf(id);
      const cap = sec ? sec.getAttribute('data-cap') : null;
      counts[id] = sec && body && (!cap || hasCap(set, cap)) ? markupControls(body, set) : 0;
    });
    ((set && set.setting) || []).forEach((key) => { counts[settingSection(set, key)] += 1; });
    return counts;
  }

  function sectionTitle(id) {
    const sec = sectionOf(id);
    return (sec && sec.querySelectorAll('span.section-title')[0]) || null;
  }

  // A section with no control is absent; a section another joins takes its joined title.
  function applyFolds(set) {
    CAMERA_SECTIONS.forEach((id) => {
      const body = bodyOf(id);
      const sec = sectionOf(id);
      if (!body || !sec) return;
      if (body.parentNode !== sec) sec.appendChild(body);
      body.classList.remove('folded');
    });
    const view = (schema.view || []).filter((v) => SECTIONS[v.id]);
    const f = foldSections(sectionCounts(set), SECTION_FLOOR, view.map((v) => [v.id, v.fold.filter((t) => SECTIONS[t])]));
    Object.keys(f.into).forEach((id) => {
      const body = bodyOf(id);
      body.classList.add('folded');
      bodyOf(f.into[id]).appendChild(body);
    });
    const joined = new Set(Object.keys(f.into).map((id) => f.into[id]));
    CAMERA_SECTIONS.forEach((id) => {
      const sec = sectionOf(id);
      const cap = sec.getAttribute('data-cap');
      absent(sec, (!!cap && !hasCap(set, cap)) || !(f.counts[id] > 0) || id in f.into);
      const t = sectionTitle(id);
      const v = view.find((x) => x.id === id);
      if (!t) return;
      if (t.dataset.title === undefined) t.dataset.title = t.textContent;
      t.textContent = joined.has(id) && v && v.foldedTitle ? v.foldedTitle : (v && v.name) || t.dataset.title;
    });
  }

  // Hover help the schema serves for a page control by its element id; '' where it serves none.
  function pageHelp(id) {
    const h = schema.help && schema.help[id];
    return typeof h === 'string' ? h : '';
  }

  // A row, field or label takes the help of the control it carries, so the hover works on its text too.
  function applyPageHelp() {
    document.querySelectorAll('[id]').forEach((n) => {
      const h = pageHelp(n.id) || pageHelp(n.id.replace(/-(row|field|label)$/, ''));
      if (h) n.setAttribute('title', h);
    });
  }

  function renderFleet() {
    const waited = connecting ? fleet.cameras.find((c) => c.name === connecting.name) : null;
    if (connecting && (!waited || waited.connected)) {
      connecting = null;
      if (waited) {
        select(waited.name);
        return;
      }
    }
    renderPicker();
    // Until the first selection the view follows the links: the remembered camera, else the first linked, else None.
    const linked = fleet.cameras.filter((c) => c.connected).map((c) => c.name);
    if (!selected && autoPick && linked.length) {
      const remembered = SkyUI.load('camera.control', '');
      select(linked.indexOf(remembered) >= 0 ? remembered : linked[0]);
      return;
    }
    renderDetailState();
  }

  function renderPicker() {
    absent(ui.cameraPick, !fleet.cameras.length);
    const wait = connecting ? connecting.name : '';
    SkyUI.fillSelect(ui.cameraSelect, [{ value: '', text: 'None' }].concat(fleet.cameras.map((c) => ({
      value: c.name, text: labelOf(c.name) + (c.connected ? '' : '  link down'),
    }))), wait || selected || '');
  }

  // A camera without a link is asked to connect; the list returns to None when no link comes up within LINK_WAIT_S.
  function pickCamera(name) {
    autoPick = false;
    const cam = fleet.cameras.find((c) => c.name === name) || null;
    connecting = cam && !cam.connected ? { name: name } : null;
    select(cam && cam.connected ? name : null);
    if (!connecting) return;
    const wait = connecting;
    post('restart', {}, name, 'connect').then((reply) => {
      if (reply.ok) takeRestartPending(reply);
      setTimeout(() => {
        if (connecting !== wait) return;
        connecting = null;
        renderFleet();
      }, LINK_WAIT_S * 1000);
    });
  }

  function configureDetail(set) {
    applyGates(set);
    applyFolds(set);
    applyPageHelp();
    streamUrlKey = '';
    const axes = (set && set.axis) || [];
    const yaw = axes.indexOf('yaw') >= 0;
    const pitch = axes.indexOf('pitch') >= 0;
    ui.joystick.classList.toggle('pitch-only', pitch && !yaw);
    ui.joystick.classList.toggle('yaw-only', yaw && !pitch);
    // An answer shown for one camera never stays under the controls of the next.
    [ui.angleResult, ui.maintenanceResult, ui.vignettingResult, ui.camcalResult].forEach((n) => answer(n, true, ''));
    resetLensCalibration();
    zoomLockShown = null;
    ui.targetsState.textContent = '';
    Object.keys(switches).forEach((k) => Object.assign(switches[k], { pending: false, refusal: '' }));

    ui.zoomTitle.textContent = zoomTitle(set);
    if (zoomSender) zoomSender.stop();
    zoomSender = selected ? newZoomSender(selected) : null;
    camConfig = {};
    renderZoomScale();

    const choices = streamChoices(set);
    if (choices.indexOf(streamPick) < 0) streamPick = choices[0] || '';
    renderStreamChoice();

    renderRateLimits(set);
    renderAngleLimits(set, currentCam());
    markField(ui.maxRateField, resets.maxRateState, '', '');
    markField(ui.angleSpeedField, resets.angleSpeedState, '', '');
    renderConfigFields();
    loadCamConfig();

    loadSettings();
    startPreview();
  }

  // The hover of a field whose help the schema serves; no hover where it serves none.
  function setHelp(node, text) {
    if (typeof text === 'string' && text) node.setAttribute('title', text);
    else node.removeAttribute('title');
  }

  function keyHelp(path) {
    const k = schema.keys[path];
    return k && typeof k.help === 'string' ? k.help : '';
  }

  function keyExample(path) {
    const k = schema.keys[path];
    return k && known(k.example) ? String(k.example) : '';
  }

  // The full deflection rate spans 1 to the model's rate ceiling on its rate unit; the hover is the schema's help.
  function renderRateLimits(set) {
    const spec = (set && set.rateMax) || {};
    if (Array.isArray(spec.range)) {
      ui.maxRate.min = String(spec.range[0]);
      ui.maxRate.max = String(spec.range[1]);
    } else {
      ui.maxRate.min = '1';
      ui.maxRate.removeAttribute('max');
    }
    ui.maxRate.step = spec.step ? String(spec.step) : '1';
    setHelp(ui.maxRateLabel, spec.help || keyHelp('gimbal.rate_max_dps'));
  }

  // The camera's mount-aware bounds where the status serves them, else the profile's; the hover is the schema help.
  function renderAngleLimits(set, cam) {
    const own = cam && cam.limits && typeof cam.limits === 'object' ? cam.limits : null;
    const limits = own || (set && set.limits) || {};
    limitsKey = JSON.stringify(own);
    const help = (set && set.angleHelp) || {};
    ['yaw', 'pitch'].forEach((axis) => {
      const input = axis === 'yaw' ? ui.angleYaw : ui.anglePitch;
      const label = axis === 'yaw' ? ui.angleYawLabel : ui.anglePitchLabel;
      const r = Array.isArray(limits[axis + '_deg']) ? limits[axis + '_deg'] : [];
      const bounded = finite(r[0]) && finite(r[1]);
      if (bounded) {
        input.min = String(r[0]);
        input.max = String(r[1]);
      } else {
        input.removeAttribute('min');
        input.removeAttribute('max');
      }
      // Limits the camera serves follow its mount: the hover states that range, not the profile's.
      const base = String(help[axis] || '').replace(/ ?Range .*$/, '');
      const served = (base + ' Range ' + Number(r[0]) + ' to ' + Number(r[1]) + ' deg.').trim();
      setHelp(label, bounded && own ? served : help[axis]);
      SkyUI.example(input, bounded ? fieldExample(null, r, null, 1) : '');
    });
    setHelp(ui.angleSpeedLabel, keyHelp('gimbal.slew_dps'));
    const [lo, hi] = speedBounds();
    ui.angleSpeed.min = String(lo);
    if (hi !== null) ui.angleSpeed.max = String(hi);
    else ui.angleSpeed.removeAttribute('max');
    SkyUI.example(ui.angleSpeed, fieldExample(keyExample('gimbal.slew_dps'), hi !== null ? [lo, hi] : null,
      defaultOf('gimbal.slew_dps'), 0.5));
  }

  function renderStreamChoice() {
    const choices = streamChoices(currentCaps());
    ui.streamChoice.textContent = '';
    choices.forEach((s) => ui.streamChoice.appendChild(choiceButton(streamText(s), s === 'both' ? 'stream' : 'stream:' + s, s === streamPick, () => {
      if (s === streamPick) return;
      streamPick = s;
      renderStreamChoice();
      startPreview();
      // The choice is the camera's stored stream choice: a capture from ROS or MAVLink saves these streams too.
      post('targets', { streams: previewChoice() });
    })));
    absent(ui.previewToolbar, choices.length < 2);
  }

  // The stream choice the camera stored, once per camera: both streams, or the one it names.
  function takeStoredChoice(c) {
    if (!c || streamPickFor === c.name) return;
    const sel = c.recording_select && typeof c.recording_select === 'object' ? c.recording_select : null;
    if (!sel || !Array.isArray(sel.streams) || !sel.streams.length) return;
    streamPickFor = c.name;
    const choices = streamChoices(capsOf(c));
    const want = sel.streams.length > 1 && choices.indexOf('both') >= 0 ? 'both' : String(sel.streams[0]);
    if (choices.indexOf(want) < 0 || want === streamPick) return;
    streamPick = want;
    renderStreamChoice();
    startPreview();
  }

  function modelOf(set) {
    const c = currentCam();
    return (set && set.model) || (c && c.model) || '';
  }

  function profileOf() {
    const c = currentCam();
    return c ? c.profile : '';
  }

  // Value a camera key has in effect: the camera file's value, else the default.
  function inEffect(path) {
    const v = getPath(camConfig, path);
    return known(v) ? v : defaultOf(path);
  }

  function defaultOf(path) {
    return keyDefault(schema.keys, path, profileOf());
  }

  function resetButton(cap, label, onclick) {
    const b = el('button', { type: 'button', class: 'reset', 'data-cap': cap, 'aria-label': label, text: RESET_TEXT, onclick: onclick });
    absent(b, true);
    return b;
  }

  // shown: display text of the default where the bare value does not state its meaning.
  function showReset(b, value, def, shown) {
    const on = resetShown(value, def);
    absent(b, !on);
    b.setAttribute('title', on ? defaultTitle(modelOf(currentCaps()), shown ? shown(def) : def) : '');
  }

  function markField(wrap, state, cls, text) {
    ['pending', 'applied', 'refused'].forEach((c) => wrap.classList.toggle(c, c === cls));
    state.textContent = text;
  }

  async function loadCamConfig() {
    const name = selected;
    if (!name) return;
    const reply = await Sky.api('GET', ROUTES.config);
    if (name !== selected) return;
    const params = reply.ok ? paramsOf(reply.doc || reply.config) : null;
    camConfig = params && params[name] && typeof params[name] === 'object' ? params[name] : {};
    if (reply.ok) takeRestartPending(reply);
    const c = currentCam();
    if (c) renderCapture(c, currentCaps());
    renderZoomScale();
    renderConfigFields();
  }

  // The cameras the bridge names as pending a restart; a reply without the list leaves the last one shown.
  function takeRestartPending(reply) {
    if (reply && Array.isArray(reply.restart_pending)) restartPending = reply.restart_pending.map(String);
    renderRestart();
  }

  // One "Restart <camera> to apply" control while a written value is pending until the camera's next start.
  function renderRestart() {
    const on = !!selected && restartPending.indexOf(selected) >= 0;
    ui.restartCamera.textContent = 'Restart ' + labelOf(selected) + ' to apply';
    absent(ui.restartCamera, !on);
  }

  async function restartCamera() {
    const name = selected;
    if (!name) return;
    ui.restartCamera.disabled = true;
    const reply = await post('restart', {});
    ui.restartCamera.disabled = false;
    if (name !== selected) return;
    if (reply.ok) takeRestartPending(reply);
  }

  const NOT_WRITTEN = 'camera file not written. Check the bridge log.';

  // Keeps every other line of the camera file; null writes the model default; the reply names any needed restart.
  async function writeCameraKey(path, value) {
    const name = selected;
    const reply = await Sky.api('PUT', ROUTES.node, { camera: name, path: path, value: value });
    if (name !== selected) return null;
    takeRestartPending(reply);
    if (reply.ok) {
      if (reply.value === null || reply.value === undefined) deletePath(camConfig, path);
      else setPath(camConfig, path, reply.value);
    }
    return reply;
  }

  // Fields whose value is stored in the camera file: full deflection rate, angle speed.
  function renderConfigFields() {
    renderRateMax();
    renderSpeed();
  }

  function renderRateMax() {
    if (resets.ratePending) return;
    const v = inEffect('gimbal.rate_max_dps');
    if (known(v)) ui.maxRate.value = String(v);
    ui.maxRateValue.textContent = known(v) ? ui.maxRate.value + ' deg/s' : '';
    showReset(resets.maxRate, v, defaultOf('gimbal.rate_max_dps'));
  }

  async function writeRateMax(value) {
    const def = defaultOf('gimbal.rate_max_dps');
    const previous = inEffect('gimbal.rate_max_dps');
    resets.ratePending = true;
    markField(ui.maxRateField, resets.maxRateState, 'pending', '');
    const reply = await writeCameraKey('gimbal.rate_max_dps', sameValue(value, def) ? null : value);
    resets.ratePending = false;
    if (!reply) return;
    if (reply.ok) markField(ui.maxRateField, resets.maxRateState, '', '');
    else {
      if (known(previous)) ui.maxRate.value = String(previous);
      markField(ui.maxRateField, resets.maxRateState, 'refused', reply.message || NOT_WRITTEN);
    }
    renderRateMax();
  }

  function renderSpeed() {
    if (resets.speedPending) return;
    const v = inEffect('gimbal.slew_dps');
    if (document.activeElement !== ui.angleSpeed) ui.angleSpeed.value = known(v) ? String(v) : '';
    showReset(resets.angleSpeed, v, defaultOf('gimbal.slew_dps'));
  }

  // Bounds of the angle speed from the schema: [low, high], high null where the schema states none.
  function speedBounds() {
    const r = (schema.keys['gimbal.slew_dps'] || {}).range;
    return [Array.isArray(r) && finite(r[0]) ? r[0] : 0, Array.isArray(r) && finite(r[1]) ? r[1] : null];
  }

  // The angle speed is the camera's one speed setting: written on change, the default leaves the key out.
  async function writeSpeed(value) {
    const [lo, hi] = speedBounds();
    const previous = inEffect('gimbal.slew_dps');
    if (value === null || Number.isNaN(value) || value < lo || (hi !== null && value > hi)) {
      ui.angleSpeed.value = known(previous) ? String(previous) : '';
      markField(ui.angleSpeedField, resets.angleSpeedState, 'refused', value === null || Number.isNaN(value) ?
        'not a number' : value + (hi === null ? ' below ' + lo : ' outside ' + lo + ' to ' + hi));
      renderSpeed();
      return;
    }
    const def = defaultOf('gimbal.slew_dps');
    resets.speedPending = true;
    markField(ui.angleSpeedField, resets.angleSpeedState, 'pending', '');
    const reply = await writeCameraKey('gimbal.slew_dps', sameValue(value, def) ? null : value);
    resets.speedPending = false;
    if (!reply) return;
    if (reply.ok) markField(ui.angleSpeedField, resets.angleSpeedState, '', '');
    else {
      if (known(previous)) ui.angleSpeed.value = String(previous);
      markField(ui.angleSpeedField, resets.angleSpeedState, 'refused', reply.message || NOT_WRITTEN);
    }
    renderSpeed();
  }

  function newZoomSender(name) {
    return new ZoomSender((body) => postQuiet(name, 'zoom', body), (body) => post('zoom', body, name),
      { floorMs: (currentCaps() || {}).zoomFloorMs });
  }

  function zoomScale() {
    const set = currentCaps();
    const c = currentCam();
    // The camera's reported range, else the profile's; the camera file does not set it.
    const stepMax = c && finite(c.zoom_step_max) && c.zoom_step_max > 0 ? c.zoom_step_max : (set && set.zoomStepMax) || 0;
    const zf = zoomFormula(getPath(camConfig, 'zoom_factor')) || (set && set.zoomFactor) ||
      zoomFormula({ num: defaultOf('zoom_factor.num'), per_step: defaultOf('zoom_factor.per_step') });
    const sw = set && set.zoom === 'hybrid' && finite(set.zoomSwitchStep) ? set.zoomSwitchStep : null;
    return { stepMax: stepMax, zf: zf, switchStep: sw };
  }

  function renderZoomScale() {
    const z = zoomScale();
    absent(ui.zoomPanel, !(z.stepMax > 0));
    absent(ui.zoomHold, z.stepMax > 0);
    ui.zoomStep.max = String(z.stepMax);
    ui.zoomTicks.textContent = '';
    ui.zoomTickList.textContent = '';
    zoomTicks(z.stepMax, z.zf, z.switchStep).forEach((t) => {
      const at = z.stepMax > 0 ? (100 * t.step / z.stepMax) : 0;
      ui.zoomTicks.appendChild(el('span', { class: 'zoom-tick', 'data-step': String(t.step), style: 'left: ' + at + '%', text: t.label }));
      ui.zoomTickList.appendChild(el('option', { value: String(t.step), label: t.label, 'data-cap': 'zoom' }));
    });
  }

  // Label of the slider thumb while it is dragged: the factor under the thumb.
  function zoomTarget() {
    const z = zoomScale();
    const step = Number(ui.zoomStep.value);
    const lens = lensAt(z.switchStep, step);
    ui.zoomLabel.textContent = fmtZoomLabel(step, zoomFactorAt(z.zf, step, lens), lens);
    return step;
  }

  // The reason every zoom command is refused, '' while the zoom is the operator's.
  function zoomLockReason(c) {
    if (c && typeof c.zoom_locked === 'string') return c.zoom_locked;
    return c && c.zoom_locked === true ? 'zoom locked' : '';
  }

  // While the bridge holds the zoom its controls are disabled with the reason as hover; once free the slider follows.
  function renderZoomLock(c) {
    const reason = zoomLockReason(c);
    if (reason === zoomLockShown) return;
    zoomLockShown = reason;
    if (reason) releaseZoom();
    [ui.zoomStep, ui.btnZoomIn, ui.btnZoomOut, ui.btnLensWide, ui.btnLensTele].forEach((n) => {
      n.disabled = !!reason;
      setHelp(n, reason || pageHelp(n.id));
    });
  }

  function renderZoom(c, set) {
    renderZoomLock(c);
    if (!zoomSender) return;
    zoomSender.known(c.zoom_step);
    if (zoomSender.busy || document.activeElement === ui.zoomStep) return;
    const z = zoomScale();
    const lens = set && set.zoom === 'hybrid' ? (c.lens || lensAt(z.switchStep, c.zoom_step)) : '';
    const factor = finite(c.zoom_factor) ? c.zoom_factor : zoomFactorAt(z.zf, c.zoom_step, lens);
    if (finite(c.zoom_step)) ui.zoomStep.value = String(c.zoom_step);
    ui.zoomLabel.textContent = fmtZoomLabel(c.zoom_step, factor, lens);
  }

  function renderDetailState() {
    const c = currentCam();
    ui.detail.classList.toggle('hidden', !selected);
    if (!selected) {
      renderStreamUrls();
      return;
    }
    ui.detailName.textContent = labelOf(selected);
    const set = capsOf(c);
    const key = selected + '|' + gateOf(c) + '|' + (set ? 'schema' : '');
    if (key !== gatedKey) {
      gatedKey = key;
      configureDetail(set);
    }
    renderRestart();
    if (!c) {
      renderStrip(null, set, {});
      renderStreamUrls();
      return;
    }
    takeStoredChoice(c);
    renderZoom(c, set);
    if (JSON.stringify(c.limits && typeof c.limits === 'object' ? c.limits : null) !== limitsKey) renderAngleLimits(set, c);
    renderFollow(c);
    renderNotice(c);
    renderLens(c);
    renderRanging(c);
    renderAi(c);
    renderOverlays(c);
    renderCapture(c, set);
    renderLensCalibration(c);
    renderStrip(c, set, { card: elapsedOf(c, set, 'card'), host: elapsedOf(c, set, 'host') });
    syncSettingsFromStatus(c);
    renderStale();
    renderStreamUrls();
  }

  // The status line, the storage line and the last error, rendered again on each status message.
  function renderStrip(c, set, elapsed) {
    const node = fleet.node || {};
    const items = statusStrip(c, set, node.time_unix, elapsed, { media: node.media, lost: linkLost });
    ui.detail.querySelectorAll('span.strip-item').forEach((n) => {
      const item = items[n.id];
      const gate = n.getAttribute('data-cap');
      n.textContent = item ? item.text : '';
      n.className = 'strip-item' + (item && item.cls ? ' ' + item.cls : '');
      absent(n, !c || !item || (!!gate && !hasCap(set, gate)));
    });
  }

  function $id(id) {
    return document.getElementById(id);
  }

  // The switch sits at the mode in force, mixed while the bridge reports none; a refused change shows beside it.
  function renderFollow(c) {
    const mode = followMode(c);
    SkyUI.setToggle(ui.followLock, mode === 'lock' ? true : mode === 'follow' ? false : null);
    markSwitch(ui.followLock, ui.followLockField, ui.followLockState, switches.follow);
  }

  function markSwitch(input, field, state, sw) {
    input.disabled = sw.pending;
    markField(field, state, sw.pending ? 'pending' : sw.refusal ? 'refused' : '', sw.refusal);
  }

  // One change at a time: took(name) runs on an accepted change, the refusal shows beside the switch.
  async function changeSwitch(key, render, action, body, words, refused, took) {
    const name = selected;
    const sw = switches[key];
    if (!name || sw.pending) return;
    sw.pending = true;
    sw.refusal = '';
    render(currentCam());
    const reply = await post(action, body, name, words);
    if (name !== selected) return;
    sw.pending = false;
    if (reply.ok) took(name);
    else sw.refusal = withoutSubject(reply.message, name) || refused;
    render(currentCam());
  }

  // A change sends Follow or Lock once; the switch then follows the mode the bridge reports.
  function setFollow(mode) {
    return changeSwitch('follow', renderFollow, 'ptz', { name: mode }, mode, 'gimbal mode refused', () => {
      const c = currentCam();
      if (c) c.follow_mode = mode;
    });
  }

  // Another unit at the camera's address, or the camera's unit at a new address with the offer to follow it.
  function renderNotice(c) {
    const name = labelOf(selected);
    const clash = c ? collisionText(name, c) : '';
    const offer = c ? followOffer(name, c) : null;
    ui.cameraNotice.classList.toggle('hidden', !clash && !offer);
    ui.cameraNoticeText.textContent = [clash, offer ? offer.text : ''].filter(Boolean).join('; ');
    // The Follow button exists only while an offer stands.
    if (!offer) {
      if (ui.followButton) ui.followButton.remove();
      ui.followButton = null;
      return;
    }
    if (!ui.followButton) {
      ui.followButton = el('button', { type: 'button', class: 'primary', text: 'Follow', onclick: followCamera });
      ui.cameraNotice.appendChild(ui.followButton);
    }
    ui.followButton.dataset.ip = offer.ip;
  }

  async function followCamera() {
    const name = selected;
    const b = ui.followButton;
    const ip = b ? b.dataset.ip : '';
    if (!name || !ip) return;
    b.disabled = true;
    const reply = await Sky.api('POST', ROUTES.cameraFollow(name), { ip: ip, confirm: true });
    b.disabled = false;
    if (!reply.ok || reply.message) logAs(labelOf(name) + ' follow', reply, name);
  }

  function rereadCamera() {
    loadCamConfig();
    loadSettings();
  }

  // The lens button pressed is the lens the camera reports.
  function renderLens(c) {
    const lens = c && typeof c.lens === 'string' ? c.lens : '';
    [[ui.btnLensWide, 'wide'], [ui.btnLensTele, 'tele']].forEach(([b, name]) => setPressed(b, lens === name));
  }

  // The switch shows whether the camera reads the range, off while the status does not report it.
  function renderRanging(c) {
    SkyUI.setToggle(ui.ranging, !!(c && c.ranging === true));
    markSwitch(ui.ranging, ui.rangingField, ui.rangingState, switches.ranging);
  }

  function setRanging(on) {
    return changeSwitch('ranging', renderRanging, 'ranging', { on: on }, undefined, 'rangefinder refused', () => {
      const c = currentCam();
      if (c) c.ranging = on;
    });
  }

  // The switch shows what the camera reports, else what this page last set, mixed while neither is known.
  function renderAi(c) {
    const reported = c && typeof c.ai_enabled === 'boolean' ? c.ai_enabled : null;
    const mine = selected && typeof aiSet[selected] === 'boolean' ? aiSet[selected] : null;
    SkyUI.setToggle(ui.aiEnable, reported !== null ? reported : mine);
    markSwitch(ui.aiEnable, ui.aiEnableField, ui.aiEnableState, switches.ai);
  }

  function setAi(on) {
    return changeSwitch('ai', renderAi, 'ai_enable', { on: on }, undefined, 'on-camera AI refused', (name) => {
      aiSet[name] = on;
    });
  }

  // A landing result names no stream: the camera detects the target on its main stream.
  function renderOverlays(c) {
    const targets = c && Array.isArray(c.ai_targets) ? c.ai_targets : [];
    const main = ((currentCaps() || {}).stream || [])[0] || '';
    [ui.aiTargets, ui.aiTargets2].forEach((box, i) => {
      const key = JSON.stringify([slotStreams[i] || '', targets]);
      if (box.dataset.shown === key) return;
      box.dataset.shown = key;
      box.textContent = '';
      targetBoxes(targets, slotStreams[i] || '', main).forEach((b) => {
        const n = el('span', { class: 'ai-box', text: b.text });
        n.style.left = b.left;
        n.style.top = b.top;
        n.style.width = b.width;
        n.style.height = b.height;
        box.appendChild(n);
      });
    });
    const point = slotStreams[0] && slotStreams[0] === main ? landingPoint(c && c.landing) : null;
    ui.aiLanding.classList.toggle('hidden', !point);
    if (point) {
      ui.aiLanding.style.left = point.left;
      ui.aiLanding.style.top = point.top;
    }
  }

  // The selection the bridge reports, else the camera file's recording key, else the default.
  function targetTicked(target) {
    if (target in boxPending) return boxPending[target];
    const c = currentCam();
    const sel = c && c.recording_select && typeof c.recording_select === 'object' ? c.recording_select : null;
    if (sel && typeof sel[target] === 'boolean') return sel[target];
    const own = getPath(camConfig, 'recording.' + target);
    return typeof own === 'boolean' ? own : TARGET_DEFAULTS[target];
  }

  function tickedTargets() {
    return { card: targetTicked('card'), host: targetTicked('host') };
  }

  // Elapsed recording per target, from the bridge or from the first status that reported the target recording.
  function elapsedOf(c, set, target) {
    const k = c.name + '|' + target;
    const info = captureTargets(c, set)[target];
    if (info.state !== 'on') {
      delete recordSeen[k];
      return null;
    }
    if (!(k in recordSeen)) recordSeen[k] = Date.now();
    return targetElapsed(c, target, recordSeen[k], Date.now());
  }

  // A storage line shows wherever the model has the store, its box only where the camera can capture to it.
  function renderCapture(c, set) {
    const v = captureView(c, set, tickedTargets());
    const media = (fleet.node || {}).media;
    [['card', ui.targetCard, ui.targetCardField, ui.cardStatus], ['host', ui.targetHost, ui.targetHostField, ui.hostStatus]]
      .forEach(([t, box, field, status]) => {
        absent(field, !v[t].shown);
        if (document.activeElement !== box) box.checked = targetTicked(t);
        box.disabled = t in boxPending;
        status.textContent = storageLine(t, c, media);
      });
    const taking = photosTaking[selected] > 0 || c.interval_active === true;
    absent(ui.btnPhoto, !v.photo.shown);
    ui.btnPhoto.disabled = v.photo.disabled;
    setPressed(ui.btnPhoto, taking);
    absent(ui.btnRecord, !v.record.shown);
    ui.btnRecord.disabled = v.record.disabled;
    ui.btnRecord.textContent = v.record.text;
    setPressed(ui.btnRecord, v.record.on);
    const rt = c.recording_targets && typeof c.recording_targets === 'object' ? c.recording_targets : {};
    const pt = c.photo_targets && typeof c.photo_targets === 'object' ? c.photo_targets : {};
    const refusals = [rt.refusal, pt.refusal].filter((x) => typeof x === 'string' && x);
    ui.captureRefusal.textContent = refusals.join(' ');
    absent(ui.captureRefusal, !refusals.length);
    absent(ui.captureGroup, !(v.card.shown || v.host.shown));
  }

  // The box writes recording.<target> to the camera file; every capture and record command without a target uses it.
  async function writeTarget(target, on) {
    const name = selected;
    if (!name || target in boxPending) return;
    boxPending[target] = on;
    ui.targetsState.className = 'setting-state';
    ui.targetsState.textContent = '';
    renderCapture(currentCam() || { name: name }, currentCaps());
    const body = {};
    body[target] = on;
    const reply = await post('targets', body);
    delete boxPending[target];
    if (name !== selected) return;
    const c = currentCam();
    if (reply && reply.ok && c && reply.recording_select && typeof reply.recording_select === 'object') {
      c.recording_select = reply.recording_select;
    }
    if (reply && reply.ok) {
      ui.targetsState.textContent = '';
    } else {
      ui.targetsState.className = 'setting-state refusal';
      ui.targetsState.textContent = withoutSubject(reply && reply.message, name) || NOT_WRITTEN;
    }
    if (c) renderCapture(c, currentCaps());
  }

  function takePhoto() {
    const c = currentCam();
    if (!c) return;
    const v = captureView(c, currentCaps(), tickedTargets());
    if (!v.photo.shown || v.photo.disabled) return;
    const name = selected;
    const pressed = Date.now();
    photosTaking[name] = (photosTaking[name] || 0) + 1;
    renderCapture(c, currentCaps());
    post('capture', Object.assign({ streams: previewChoice() }, v.photo.body)).then(() => new Promise((r) => {
      setTimeout(r, Math.max(0, PHOTO_SHOWN_MS - (Date.now() - pressed)));
    })).finally(() => {
      photosTaking[name] -= 1;
      const cam = currentCam();
      if (cam) renderCapture(cam, currentCaps());
    });
  }

  function toggleRecord() {
    const c = currentCam();
    if (!c) return;
    const v = captureView(c, currentCaps(), tickedTargets());
    if (!v.record.shown || v.record.disabled) return;
    post('record', v.record.on ? v.record.body : Object.assign({ streams: previewChoice() }, v.record.body));
  }

  // ---- Camera calibration ------------------------------------------------------------------------------------------

  // A calibration reply without its '<camera> <stream> calibration' subject.
  function calText(reply, name, stream) {
    const m = reply && typeof reply.message === 'string' ? reply.message : '';
    const head = name + ' ' + stream + ' calibration  ';
    return m.indexOf(head) === 0 ? m.slice(head.length) : withoutSubject(m, name);
  }

  // A reply's fields shown on the camera until the next status replaces them.
  function patchLensStatus(name, stream, fields) {
    const c = fleet.cameras.find((x) => x.name === name);
    const all = c && c.lens_calibration && typeof c.lens_calibration === 'object' ? c.lens_calibration : null;
    if (!all || !all[stream] || typeof all[stream] !== 'object') return;
    Object.assign(all[stream], fields);
  }

  function boardInputs() {
    return Array.from(ui.camcalBoardFields.querySelectorAll('input')).concat(
      Array.from(ui.camcalBoardFields.querySelectorAll('select')));
  }

  // Every control of the board settings, locked from Start until the run and its solve end.
  function settingControls() {
    return [ui.camcalPattern, ui.camcalLensPinhole, ui.camcalLensFisheye, ui.camcalUnit].concat(boardInputs());
  }

  function calLocked() {
    const v = lensCalView(currentCam());
    return calBusy || (!!v && (v.mode || v.phase === 'solving'));
  }

  function boardFieldFocused() {
    const a = document.activeElement;
    return !!a && (a === ui.camcalPattern || boardInputs().indexOf(a) >= 0);
  }

  function boardField(key, label) {
    const id = 'camcal-' + key.replace(/_/g, '-');
    const count = key === 'cols' || key === 'rows';
    let input;
    if (key === 'dictionary') {
      input = el('select', { id: id }, CAL_DICTIONARIES.map((d) => el('option', { value: d, text: d })));
      input.value = CAL_DICTIONARIES.indexOf(calDraft[key]) >= 0 ? calDraft[key] : CAL_DICTIONARIES[0];
    } else {
      const range = count ? calCountRange(calDraft) : key === 'square_mm' ? CAL_SQUARE_MM : null;
      input = el('input', { type: 'number', id: id, min: range ? String(range[0]) : '0',
        max: range ? String(range[1]) : null, step: count ? '1' : '0.1',
        value: known(calDraft[key]) ? String(calDraft[key]) : '' });
      SkyUI.acceptOnly(input, count ? 'whole' : 'decimal');
    }
    const take = () => {
      calDraft[key] = key === 'dictionary' ? input.value : numberOrNull(input);
      calDraftEdited = true;
      previewSoon();
    };
    input.addEventListener('input', take);
    input.addEventListener('change', take);
    setHelp(input, pageHelp(id));
    const wrap = el('label', { class: 'inline', id: id + '-label', text: label + ' ' }, [input]);
    setHelp(wrap, pageHelp(id));
    return wrap;
  }

  // Lens model and Count show the draft; Count is absent on a circle grid, whose fields count circles.
  function renderBoardChoices() {
    const unit = calCountUnit(calDraft);
    absent(ui.camcalUnitField, unit === 'circles');
    if (unit !== 'circles') SkyUI.setToggle(ui.camcalUnit, unit === 'squares');
    const lens = calLensModel(calDraft);
    [[ui.camcalLensPinhole, 'pinhole'], [ui.camcalLensFisheye, 'fisheye']]
      .forEach(([b, m]) => setPressed(b, m === lens));
  }

  // Rebuilt when the pattern or the count unit changes; Columns and Rows name the unit they count in.
  function renderBoardFields() {
    const pattern = calPattern(calDraft);
    calDraft.pattern = pattern;
    ui.camcalPattern.value = pattern;
    const unit = calCountUnit(calDraft);
    ui.camcalBoardFields.textContent = '';
    CAL_PATTERNS[pattern].fields.forEach(([label, key]) => ui.camcalBoardFields.appendChild(
      boardField(key, key === 'cols' || key === 'rows' ? calCountLabel(label, unit) : label)));
    renderBoardChoices();
  }

  // The draft follows the status board until the operator edits a field; a run's locked board stays after the run.
  function fillBoardFromStatus(board, run) {
    const key = JSON.stringify(board);
    if (run) {
      if (key === calRunShown) return;
      calRunShown = key;
      calDraftEdited = true;
    } else {
      calRunShown = '';
      if (key === calBoardShown || calDraftEdited || boardFieldFocused()) return;
    }
    calBoardShown = key;
    const unit = calCountUnit(board);
    calDraft = Object.assign({}, CAL_DRAFT, board, { count_unit: unit === 'circles' ? calDraft.count_unit : unit,
      lens_model: calLensModel(board) });
    renderBoardFields();
  }

  function boardDraft() {
    return Object.assign({}, calDraft, { pattern: ui.camcalPattern.value });
  }

  // The calibration stream as the only stream on view: the board preview and Start calibration need it.
  function calStreamAlone(v) {
    return !!v && slotStreams.length === 1 && slotStreams[0] === v.stream;
  }

  // Ends the preview this page started; a calibration the bridge runs in its place stays on.
  function endCalPreview() {
    const mine = calPreviewOf;
    calPreviewOf = null;
    calPreviewSent = '';
    if (calPreviewTimer !== null) clearTimeout(calPreviewTimer);
    calPreviewTimer = null;
    if (calPreviewSaid) answer(ui.camcalResult, true, '');
    calPreviewSaid = false;
    if (!mine) return;
    if (mine.name === selected) patchLensStatus(mine.name, mine.stream, { preview: false });
    Sky.api('POST', ROUTES.calibrationMode(mine.name, mine.stream), { on: false, preview: true });
  }

  // Calibration on runs the board detection of the settings entered; a refused board is posted again once edited.
  function syncCalPreview() {
    const name = selected;
    const v = lensCalView(currentCam());
    if (!(calOpen && name && v && !v.mode && v.phase !== 'solving' && !calBusy && !linkLost && calStreamAlone(v))) {
      endCalPreview();
      return;
    }
    if (calPreviewBusy) return;
    const stream = v.stream;
    const body = Object.assign({ on: true, preview: true }, calBoardRequest(boardDraft()));
    const sent = JSON.stringify([name, stream, body]);
    const waiting = !calPreviewRetry || Date.now() - calPreviewAt < CAL_PREVIEW_RETRY_MS;
    if (sent === calPreviewSent && (v.preview || waiting)) return;
    calPreviewSent = sent;
    calPreviewAt = Date.now();
    calPreviewRetry = true;
    calPreviewBusy = true;
    Sky.api('POST', ROUTES.calibrationMode(name, stream), body).then((reply) => {
      calPreviewBusy = false;
      if (name !== selected) return;
      if (reply.ok) {
        if (reply.preview === true) {
          calPreviewOf = { name: name, stream: stream };
          patchLensStatus(name, stream, { preview: true });
        }
        if (calPreviewSaid) answer(ui.camcalResult, true, '');
        calPreviewSaid = false;
      } else {
        calPreviewRetry = reply.status !== 400;
        calPreviewSaid = true;
        answer(ui.camcalResult, false, calText(reply, name, stream) || 'board detection refused');
      }
      renderLensCalibration(currentCam());
    });
  }

  function previewSoon() {
    if (calPreviewTimer !== null) clearTimeout(calPreviewTimer);
    calPreviewTimer = setTimeout(() => {
      calPreviewTimer = null;
      syncCalPreview();
    }, CAL_PREVIEW_EDIT_MS);
  }

  // Calibration: off hides the settings and ends the board detection; it stays on while a calibration runs.
  function setCalOpen(want) {
    const v = lensCalView(currentCam());
    if (!want && (calBusy || (!!v && v.mode))) {
      SkyUI.setToggle(ui.camcalEnable, true);
      return;
    }
    calOpen = want;
    renderLensCalibration(currentCam());
  }

  function pickLensModel(model) {
    if (calLocked()) return;
    calDraft.lens_model = model;
    calDraftEdited = true;
    renderBoardChoices();
  }

  // The Count switch carries the board over to the other unit, so the fields keep describing the same board.
  function pickCountUnit(squares) {
    if (calLocked()) {
      renderBoardChoices();
      return;
    }
    calDraft = calBoardInUnit(calDraft, squares ? 'squares' : 'corners');
    calDraftEdited = true;
    renderBoardFields();
    renderLensCalibration(currentCam());
  }

  function resetLensCalibration() {
    endCalPreview();
    calOpen = false;
    calDraft = Object.assign({}, CAL_DRAFT);
    calDraftEdited = false;
    calBoardShown = '';
    calRunShown = '';
    calBusy = false;
    calCapturing = false;
    renderBoardFields();
    hideCorners();
  }

  // From Start to the end of the run the switch is on and disabled and the settings locked.
  function renderLensCalibration(c) {
    const v = lensCalView(c);
    const on = !!v && v.mode;
    const solving = !!v && v.phase === 'solving';
    if (on) calOpen = true;
    if (v && v.board) fillBoardFromStatus(v.board, on);
    const open = calOpen && !!v;
    SkyUI.setToggle(ui.camcalEnable, open);
    ui.camcalEnable.disabled = on || calBusy;
    absent(ui.camcalBoard, !open);
    const shown = calStreamAlone(v);
    const b = ui.btnCamcalToggle;
    b.textContent = on ? 'Stop calibration' : 'Start calibration';
    setPressed(b, on);
    b.disabled = !v || calBusy || solving || linkLost || (!on && !shown);
    absent(b, !open);
    settingControls().forEach((n) => { n.disabled = on || solving || calBusy; });
    ui.camcalCount.textContent = open ? v.counter : '';
    absent(ui.camcalCount, !(open && on));
    absent(ui.btnCamcalSolve, !(open && v.calibrate));
    ui.btnCamcalSolve.disabled = calBusy || linkLost;
    absent(ui.btnCamcalRemove, !(open && v.remove));
    absent(ui.camcalHint, !(open && v.hint));
    absent(ui.camcalCoverage, !(open && on));
    if (open) CAL_COVERAGE.forEach((k) => { ui[k[0]].value = finite(v.coverage[k[1]]) ? v.coverage[k[1]] : 0; });
    const hint = open && !on && !shown ? 'Show the ' + streamText(v.stream) + ' stream alone.' : '';
    // The hint follows as a sentence of its own; a bridge message already ends with a period.
    ui.camcalState.textContent = open ? [v.text, hint].filter(Boolean).join(/\.$/.test(v.text) ? ' ' : '. ') : '';
    absent(ui.camcalState, !ui.camcalState.textContent);
    syncCalPreview();
  }

  // Start posts the draft board with the mode on, replacing the preview; Stop posts it off, which drops the frames.
  async function toggleLensCalibration() {
    const name = selected;
    const v = lensCalView(currentCam());
    if (typeof ui.btnCamcalToggle.blur === 'function') ui.btnCamcalToggle.blur();
    if (!name || !v || calBusy || ui.btnCamcalToggle.disabled) return;
    const on = !v.mode;
    if (on) {
      calPreviewOf = null;
      calPreviewSent = '';
    }
    calBusy = true;
    answer(ui.camcalResult, true, '');
    renderLensCalibration(currentCam());
    const body = on ? Object.assign({ on: true }, calBoardRequest(boardDraft())) : { on: false };
    const reply = await Sky.api('POST', ROUTES.calibrationMode(name, v.stream), body);
    if (name !== selected) return;
    calBusy = false;
    if (reply.ok) {
      const fields = { mode: reply.mode === true };
      if (typeof reply.phase === 'string') fields.phase = reply.phase;
      if (finite(reply.frames)) fields.frames = reply.frames;
      if (finite(reply.frames_min)) fields.frames_min = reply.frames_min;
      if (reply.board && typeof reply.board === 'object') fields.board = reply.board;
      if (reply.mode === true) fields.message = '';
      patchLensStatus(name, v.stream, fields);
    } else {
      answer(ui.camcalResult, false, calText(reply, name, v.stream) || 'calibration refused');
    }
    if (!reply.ok || reply.mode !== true) hideCorners();
    renderLensCalibration(currentCam());
  }

  // One capture at a time; a refusal stays on the line under the toggle until the next capture.
  async function captureLensFrame() {
    const name = selected;
    const v = lensCalView(currentCam());
    if (!name || !v || !v.mode || calCapturing || calBusy) return;
    calCapturing = true;
    answer(ui.camcalResult, true, '');
    const shown = cornersSlot >= 0 && cornersSeq !== null ? { seq: cornersSeq } : {};
    const reply = await Sky.api('POST', ROUTES.calibrationCapture(name, v.stream), shown);
    calCapturing = false;
    if (name !== selected) return;
    if (finite(reply.frames)) patchLensStatus(name, v.stream, { frames: reply.frames });
    if (reply.coverage && typeof reply.coverage === 'object') {
      patchLensStatus(name, v.stream, { coverage: reply.coverage });
    }
    if (!reply.ok) answer(ui.camcalResult, false, calText(reply, name, v.stream) || 'capture refused');
    renderLensCalibration(currentCam());
  }

  // Calibrate solves the kept frames: a solved lens is stored and ends the run, a failed solve leaves the run on.
  async function calibrateLens() {
    const name = selected;
    const v = lensCalView(currentCam());
    if (!name || !v || !v.calibrate || calBusy) return;
    const stream = v.stream;
    calBusy = true;
    answer(ui.camcalResult, true, '');
    patchLensStatus(name, stream, { phase: 'solving' });
    renderLensCalibration(currentCam());
    const reply = await Sky.api('POST', ROUTES.calibrationCalibrate(name, stream), {});
    if (name !== selected) return;
    calBusy = false;
    if (reply.ok) {
      takeRestartPending(reply);
      patchLensStatus(name, stream, { mode: false, phase: 'saved', frames: 0, result: reply.result, message: '',
        stored: true, file: reply.file });
      hideCorners();
    } else {
      patchLensStatus(name, stream, { phase: 'capturing' });
      answer(ui.camcalResult, false, calText(reply, name, stream) || 'calibration refused');
    }
    renderLensCalibration(currentCam());
  }

  const CAL_ACTIONS = {
    remove: { button: 'btnCamcalRemove', method: 'DELETE', route: ROUTES.calibration, body: { confirm: true },
      restart: true, fields: { stored: false, file: null } },
  };

  async function lensCalAction(kind) {
    const a = CAL_ACTIONS[kind];
    const name = selected;
    const v = lensCalView(currentCam());
    if (!name || !v || !v[kind]) return;
    if (kind === 'remove' && !root.confirm(removeCalibrationConfirm(labelOf(name), v.stream))) return;
    const b = ui[a.button];
    b.disabled = true;
    const reply = await Sky.api(a.method, a.route(name, v.stream), a.body);
    b.disabled = false;
    if (name !== selected) return;
    if (reply.ok) {
      answer(ui.camcalResult, true, '');
      if (a.restart) takeRestartPending(reply);
      patchLensStatus(name, v.stream, a.fields);
    } else {
      answer(ui.camcalResult, false, calText(reply, name, v.stream) || kind + ' refused');
    }
    renderLensCalibration(currentCam());
  }

  function hideCorners() {
    cornersSlot = -1;
    cornersSeq = null;
    cornersEpoch += 1;
    CORNERS.forEach((s) => ui[s.svg].classList.add('hidden'));
  }

  // The overlay is an svg element: its class changes through classList, never className.
  function drawCorners(i, reply) {
    const o = cornerOverlay(reply.points, reply.frame_size, reply.pattern, reply.found === true);
    if (!o) {
      hideCorners();
      return;
    }
    if (cornersSlot !== i) hideCorners();
    cornersSlot = i;
    cornersSeq = reply.seq;
    const s = CORNERS[i];
    const image = typeof reply.image === 'string' ? reply.image : '';
    if (image) {
      ui[s.frame].setAttribute('href', image);
      ui[s.frame].setAttribute('width', String(reply.frame_size[0]));
      ui[s.frame].setAttribute('height', String(reply.frame_size[1]));
    }
    ui[s.frame].classList.toggle('hidden', !image);
    ui[s.svg].setAttribute('viewBox', o.viewBox);
    ui[s.line].setAttribute('d', o.line);
    ui[s.dots].setAttribute('d', o.dots);
    ui[s.svg].classList.toggle('found', o.found);
    ui[s.svg].classList.remove('hidden');
  }

  // Resolves once the browser holds the image decoded, so it replaces the frame shown in the paint of its points.
  function frameDecoded(src) {
    if (typeof src !== 'string' || !src || typeof root.Image !== 'function') return Promise.resolve();
    const img = new root.Image();
    img.src = src;
    return typeof img.decode === 'function' ? img.decode().catch(() => {}) : Promise.resolve();
  }

  // One read in flight at most; the bridge holds a read naming the drawn detection until a newer one.
  function pollCorners() {
    if (cornersInflight || !selected) return;
    const v = lensCalView(currentCam());
    // A preview draws on the page that has Calibration on alone, so no other page keeps it running.
    const i = v && (v.mode || (v.preview && calOpen)) ? slotStreams.indexOf(v.stream) : -1;
    if (i < 0) {
      if (cornersSlot >= 0) hideCorners();
      return;
    }
    const name = selected;
    const stream = v.stream;
    const after = cornersSlot === i && cornersSeq !== null ? String(cornersSeq) : '';
    const epoch = cornersEpoch;
    cornersInflight = true;
    Sky.api('GET', ROUTES.calibrationCorners(name, stream) + '?after=' + after).then((reply) => {
      if (name !== selected) {
        cornersInflight = false;
        return;
      }
      const at = slotStreams.indexOf(stream);
      if (at < 0 || !reply.ok) {
        cornersInflight = false;
        hideCorners();
        return;
      }
      if (reply.seq === cornersSeq && cornersSlot === at) {
        cornersInflight = false;
        return;
      }
      return frameDecoded(reply.image).then(() => {
        cornersInflight = false;
        if (name !== selected || epoch !== cornersEpoch || slotStreams.indexOf(stream) !== at) return;
        drawCorners(at, reply);
        if (cornersSeq === reply.seq) pollCorners();
      });
    });
  }

  // Space captures a frame while a calibration runs and never activates a focused control meanwhile.
  function onSpaceKey(ev) {
    const v = lensCalView(currentCam());
    const act = spaceAction(ev, !!(v && v.mode));
    if (act === 'pass') return;
    if (ev.preventDefault) ev.preventDefault();
    if (act === 'capture') captureLensFrame();
  }

  // A null name shows None; the next camera shown then sets up its controls again.
  function select(name) {
    releaseJoystick();
    releaseZoom();
    // The same camera keeps its preview connections; another one gets new ones from configureDetail.
    if (name !== selected) stopPreview();
    selected = name || null;
    if (selected) SkyUI.save('camera.control', selected);
    else gatedKey = null;
    renderFleet();
  }

  // The badge shows a lost link; the reads after the next status set the hint again.
  function settingsHint(text) {
    const shown = linkLost ? '' : text;
    ui.settingsHint.textContent = shown;
    absent(ui.settingsHint, !shown);
  }

  // The camera's readback, else the camera status value, else the model default.
  function settingShown(f, cam) {
    if (known(f.value)) return f.value;
    const status = cam && cam.settings && typeof cam.settings === 'object' ? cam.settings[f.name] : null;
    return known(status) ? status : f.default;
  }

  // A rendered field follows the value the camera reports, unless a write of it is pending or it is being edited.
  function syncSettingsFromStatus(cam) {
    const status = cam && cam.settings && typeof cam.settings === 'object' ? cam.settings : null;
    if (!status) return;
    const active = root.document && root.document.activeElement;
    settingsFields.forEach((f) => {
      const b = settingsBound[f.name];
      const v = status[f.name];
      if (!b || !known(v) || sameValue(v, f.value) || b.wrap.classList.contains('pending')) return;
      if (b.input.type !== 'checkbox' && active === b.input) return;
      Object.assign(f, { value: v, read: true });
      showSetting(f, v);
      markSetting(f, '', '');
    });
  }

  // Loads of the camera settings; a reply to an older load is dropped.
  let settingsLoads = 0;

  // Each setting the camera offers is a field in the section the schema places it in.
  async function loadSettings() {
    const name = selected;
    const set = currentCaps();
    const load = ++settingsLoads;
    Object.keys(SETTING_SLOTS).forEach((s) => { $id(SETTING_SLOTS[s]).textContent = ''; });
    $id(VIDEO_ADVANCED_SLOT).textContent = '';
    placeVideoAdvanced(set);
    settingsFields = [];
    settingsBound = {};
    settingsQueue = {};
    settingsHint('');
    if (!name || !hasCap(set, 'setting')) return;
    const reply = await Sky.api('GET', ROUTES.settings(name));
    if (name !== selected || load !== settingsLoads) return;
    if (!reply.ok) {
      const why = withoutSubject(reply.message, name);
      settingsHint(why ? 'Camera settings not read: ' + why : 'Camera settings not read. Press Reload from camera.');
      return;
    }
    const cam = currentCam();
    settingsFields = normalizeSettings(reply.body)
      .map((f) => Object.assign(f, { read: known(f.value), value: settingShown(f, cam) }))
      .filter((f) => hasCap(set, 'setting:' + f.name) && known(f.value));
    settingsFields.forEach((f) => settingSlot(set, f.name).appendChild(settingField(f)));
    placeVideoAdvanced(set);
  }

  async function reloadSettings() {
    if (!selected) return;
    await post('refresh', {});
    loadSettings();
  }

  // A setting value as the page shows it: its name, on or off, else the number.
  function shownSetting(f, v) {
    if (!known(v)) return '-';
    if (typeof v === 'boolean' || f.type === 'bool') return v ? 'on' : 'off';
    const names = valueNames(f);
    return names || f.type === 'enum' ? SkyUI.valueText(v, names) : String(v);
  }

  // Value names of a field: the names the bridge sends with the row, else the schema's; null for plain values.
  function valueNames(f) {
    if (f.labels && Object.keys(f.labels).length) return f.labels;
    return settingSpec(f.name).labels || null;
  }

  // A number field whose values all have names is a drop-down of the names.
  function namedInt(f) {
    const names = valueNames(f);
    if (f.type !== 'int' || !names || !f.range) return null;
    const values = [];
    for (let v = f.range[0]; v <= f.range[1]; v++) {
      if (!has(names, String(v))) return null;
      values.push(String(v));
    }
    return values;
  }

  // An enum's values, the schema's values for the model, or a fully named number; null for a free field.
  function settingChoices(f) {
    if (f.type === 'enum' && f.values) return f.values;
    const offered = settingSpec(f.name).choices;
    if (offered) return offered.map((c) => String(c && typeof c === 'object' ? c.value : c));
    return namedInt(f);
  }

  // Label, hover help, section, unit, range, value names and example come from the schema.
  function settingSpec(key) {
    const set = currentCaps();
    return (set && set.settingSpecs && set.settingSpecs[key]) || {};
  }

  function settingName(key) {
    return settingSpec(key).label || SkyUI.plainText(key);
  }

  // A select keeps a value outside its choices as an option that cannot be picked: a camera read-back never shows blank.
  function holdOption(f, input, v) {
    if (input.tagName !== 'SELECT' || !known(v)) return;
    const value = String(v);
    if (Array.from(input.options).some((o) => o.value === value)) return;
    input.insertBefore(el('option', { value: value, text: shownSetting(f, v), disabled: true,
      'data-cap': 'setting:' + f.name }), input.firstChild);
  }

  function settingField(f) {
    const spec = settingSpec(f.name);
    const id = 'setting-' + f.name.replace(/[^a-zA-Z0-9_-]/g, '_');
    const cap = 'setting:' + f.name;
    if (spec.choices) {
      const named = {};
      spec.choices.forEach((c) => { if (c && typeof c === 'object' && typeof c.label === 'string') named[String(c.value)] = c.label; });
      if (Object.keys(named).length) f.labels = Object.assign({}, valueNames(f) || {}, named);
    }
    const range = f.range || spec.range;
    const choices = f.type === 'bool' ? null : settingChoices(f);
    let input;
    if (f.type === 'bool') {
      input = SkyUI.toggle(el('input', { type: 'checkbox', id: id, checked: !!f.value, title: spec.help || null }));
    } else if (choices) {
      input = el('select', { id: id }, choices.map((v) => el('option', { value: v, text: shownSetting(f, v), 'data-cap': cap })));
      holdOption(f, input, f.value);
      input.value = String(f.value);
    } else if (f.type === 'int') {
      input = el('input', {
        type: 'number', id: id, step: '1',
        min: range ? String(range[0]) : null, max: range ? String(range[1]) : null,
        value: known(f.value) ? String(f.value) : '',
      });
      SkyUI.acceptOnly(input, 'whole', { signed: !!range && range[0] < 0 });
      SkyUI.example(input, fieldExample(spec.example, range, f.default, 1));
    } else {
      input = el('input', { type: 'text', id: id, value: known(f.value) ? String(f.value) : '' });
      SkyUI.acceptOnly(input, 'text');
      SkyUI.example(input, known(spec.example) ? String(spec.example) : '');
    }
    input.dataset.setting = f.name;
    input.setAttribute('data-cap', cap);
    const state = el('span', { class: 'setting-state', 'aria-live': 'polite' });
    const label = settingName(f.name);
    const unit = f.unit || spec.unit;
    const reset = resetButton(cap, 'Reset ' + label, () => resetSetting(f));
    const wrap = el('div', { class: 'field' }, [
      el('label', { for: id, title: spec.help || null, text: label + (unit ? ', ' + unit : '') }),
      input,
      reset,
      state,
    ]);
    bindSetting(f, input, wrap, state, reset);
    return wrap;
  }

  // The reset writes the default like any change: through the frame group, pending until the camera answers.
  function resetSetting(f) {
    const b = settingsBound[f.name];
    if (!b || !known(f.default)) return Promise.resolve();
    if (b.input.type === 'checkbox') b.input.checked = !!f.default;
    else b.input.value = String(f.default);
    return commitSetting(f);
  }

  function showSetting(f, value) {
    const b = settingsBound[f.name];
    if (!b) return;
    if (b.input.type === 'checkbox') {
      SkyUI.setToggle(b.input, !!value);
    } else {
      holdOption(f, b.input, value);
      b.input.value = known(value) ? String(value) : '';
    }
    if (b.reset) showReset(b.reset, f.value, f.default, (v) => shownSetting(f, v));
  }

  function markSetting(f, state, text) {
    const b = settingsBound[f.name];
    if (!b) return;
    markField(b.wrap, b.state, state, text);
  }

  function bindSetting(f, input, wrap, state, reset) {
    settingsBound[f.name] = { input: input, wrap: wrap, state: state, reset: reset };
    if (reset) showReset(reset, f.value, f.default, (v) => shownSetting(f, v));
    const raw = () => (input.type === 'checkbox' ? input.checked : input.value);
    input.addEventListener('input', () => {
      const v = raw();
      input.classList.toggle('invalid', !unread(f, v) && !parseSettingInput(f, v).ok);
    });
    // A number or text field fires change on Enter or blur, a checkbox on toggle, a select on choice.
    input.addEventListener('change', () => commitSetting(f));
  }

  function commitSetting(f) {
    const b = settingsBound[f.name];
    if (!b) return Promise.resolve();
    const raw = b.input.type === 'checkbox' ? b.input.checked : b.input.value;
    const parsed = parseSettingInput(f, raw);
    b.input.classList.remove('invalid');
    if (!parsed.ok) {
      showSetting(f, f.value);
      markSetting(f, 'refused', parsed.error);
      return Promise.resolve();
    }
    const name = selected;
    const lane = f.group || f.name;
    const run = () => writeSetting(name, f, parsed.value);
    const next = (settingsQueue[lane] || Promise.resolve()).then(run, run);
    settingsQueue[lane] = next;
    return next;
  }

  async function writeSetting(name, f, value) {
    if (name !== selected || settingsFields.indexOf(f) < 0) return;
    // Compared when the write runs: a change queued behind a pending one compares with that one's readback.
    if (sameValue(value, f.value)) {
      showSetting(f, f.value);
      return;
    }
    const sent = groupWrite(settingsFields, f, value);
    const members = settingsFields.filter((x) => x.name in sent);
    members.forEach((x) => markSetting(x, 'pending', ''));
    const reply = await post('settings', { values: sent });
    if (name !== selected || settingsFields.indexOf(f) < 0) return;
    const r = settleWrite(sent, reply, f.name);
    members.forEach((x) => {
      if (x.name in r.values) Object.assign(x, { value: r.values[x.name], read: true });
      showSetting(x, x.value);
      markSetting(x, x === f && !r.ok ? 'refused' : '', x === f && !r.ok ? r.refusal : '');
    });
  }

  function pointerVector(ev) {
    const set = currentCaps();
    const axes = (set && set.axis) || [];
    const yaw = axes.indexOf('yaw') >= 0;
    const pitch = axes.indexOf('pitch') >= 0;
    const r = ui.joystick.getBoundingClientRect();
    const radius = (yaw ? r.width : r.height) / 2;
    const dx = yaw ? ev.clientX - (r.left + r.width / 2) : 0;
    const dy = pitch ? ev.clientY - (r.top + r.height / 2) : 0;
    const mag = Math.hypot(dx, dy);
    const k = mag > radius ? radius / mag : 1;
    ui.knob.style.left = (50 + (dx * k / r.width) * 100) + '%';
    ui.knob.style.top = (50 + (dy * k / r.height) * 100) + '%';
    const max = (Number(ui.maxRate.value) || 0) * joystickScale();
    return joystickVector(dx, dy, radius, max, axes);
  }

  // The joystick slows with the zoom the camera reports, on a model the profile marks.
  function joystickScale() {
    const set = currentCaps();
    const c = currentCam();
    const marked = hasCap(set, 'feature:joystick_zoom_scale');
    return zoomRateScale(marked, c ? c.zoom_step : null, zoomScale().stepMax, streamPick === 'thermal');
  }

  function releaseJoystick() {
    if (!sender.held) return;
    ui.joystick.classList.remove('held');
    ui.knob.style.left = '50%';
    ui.knob.style.top = '50%';
    sender.release();
  }

  function releaseZoom() {
    if (zoomHold.held) zoomHold.release();
  }

  function bindHold(n, press, release) {
    n.addEventListener('pointerdown', (ev) => {
      if (!selected) return;
      if (ev && ev.preventDefault) ev.preventDefault();
      try {
        if (n.setPointerCapture) n.setPointerCapture(ev.pointerId);
      } catch (e) {
        /* setPointerCapture throws for a pointer already released */
      }
      press(ev);
    });
    ['pointerup', 'pointercancel', 'lostpointercapture'].forEach((t) => n.addEventListener(t, release));
  }

  function bindHolds() {
    bindHold(ui.joystick, (ev) => {
      ui.joystick.classList.add('held');
      sender.press(pointerVector(ev), selected);
    }, releaseJoystick);
    ui.joystick.addEventListener('pointermove', (ev) => {
      if (sender.held) sender.move(pointerVector(ev));
    });
    [[ui.btnZoomIn, 1], [ui.btnZoomOut, -1]].forEach(([b, direction]) => bindHold(b, () => {
      if (!zoomLockShown) zoomHold.press(direction, selected);
    }, releaseZoom));
    [releaseJoystick, releaseZoom].forEach((release) => {
      root.addEventListener('blur', release);
      document.addEventListener('visibilitychange', () => {
        if (document.hidden) release();
      });
    });
  }

  function previewChoice() {
    if (streamPick === 'both') return streamChoices(currentCaps()).filter((s) => s !== 'both').slice(0, SLOTS.length);
    return streamPick ? [streamPick] : [];
  }

  function renderStale() {
    const c = currentCam();
    const alive = {};
    if (c) videoStreams(c).forEach((s) => { alive[s.name] = s.alive; });
    SLOTS.forEach((s, i) => {
      const stream = slotStreams[i];
      const stale = previewOn && !!stream && (slotFailed[i] || alive[stream] === false);
      if (i < slotStaleSince.length && !stale) slotStaleSince[i] = null;
      else if (i < slotStaleSince.length && slotStaleSince[i] === null) slotStaleSince[i] = Date.now();
      ui[s.stale].className = 'badge stale bad' + (stale ? '' : ' hidden');
      ui[s.stale].textContent = stale ? streamText(stream) + ': no new frames' : '';
    });
  }

  function slotUrl(stream) {
    const url = ROUTES.stream(selected, stream);
    return previewRetries ? url + '?retry=' + previewRetries : url;
  }

  // The browser never reloads a failed img, and a pane without frames for PREVIEW_STALL_MS can hold a dead connection.
  function retryPreview() {
    if (!previewOn || !selected || document.hidden) return;
    const now = Date.now();
    const due = slotStreams.map((s, i) => slotFailed[i] ||
      (slotStaleSince[i] !== null && now - slotStaleSince[i] >= PREVIEW_STALL_MS));
    if (!due.some(Boolean)) return;
    previewRetries += 1;
    slotStreams.forEach((stream, i) => {
      if (!due[i]) return;
      if (!slotFailed[i]) slotStaleSince[i] = now;
      ui[SLOTS[i].img].src = slotUrl(stream);
    });
  }

  function stopPreview() {
    previewOn = false;
    slotStreams = [];
    slotFailed = [];
    slotLoaded = [];
    slotStaleSince = [];
    SLOTS.forEach((s, i) => {
      ui[s.img].removeAttribute('src');
      ui[s.img].classList.add('hidden');
      ui[s.hint].classList.remove('hidden');
      ui[s.hint].textContent = '';
      if (i > 0) ui[s.slot].classList.add('hidden');
    });
    ui.previewGrid.classList.remove('both');
    hideCorners();
    renderPanes();
  }

  function renderPanes() {
    fitPreview();
    renderStale();
    renderOverlays(currentCam());
    renderLensCalibration(currentCam());
  }

  // fresh opens new connections where the browser may still hold the old ones, as after a lost link.
  function startPreview(fresh) {
    if (!selected) return;
    const streams = previewChoice();
    if (!streams.length) return;
    stopPreview();
    previewOn = true;
    slotStreams = streams;
    slotFailed = streams.map(() => false);
    slotLoaded = streams.map(() => false);
    slotStaleSince = streams.map(() => null);
    previewRetries = fresh === true ? previewRetries + 1 : 0;
    ui.previewGrid.classList.toggle('both', streams.length > 1);
    streams.forEach((stream, i) => {
      ui[SLOTS[i].slot].classList.remove('hidden');
      ui[SLOTS[i].img].src = slotUrl(stream);
    });
    renderPanes();
  }

  // Each pane takes its stream's aspect ratio from the decoded frame size; sensors differ in size and shape.
  function fitPreview() {
    const ratios = [];
    slotStreams.forEach((stream, i) => {
      const img = ui[SLOTS[i].img];
      const key = selected + '/' + stream;
      const decoded = slotLoaded[i] ? paneRatio(img.naturalWidth, img.naturalHeight) : null;
      if (decoded) streamRatios[key] = decoded;
      const ar = streamRatios[key] || PANE_RATIO_UNKNOWN;
      ui[SLOTS[i].slot].style.setProperty('--ar', ar.toFixed(4));
      ratios.push(ar);
    });
    ui.previewGrid.style.setProperty('--cols', ratios.length > 1 ? previewColumns(ratios) : '');
  }

  // Every client of a camera URL pulls its own copy from the camera; the host URL serves any number of clients.
  function renderStreamUrls() {
    const c = currentCam();
    const host = root.location && root.location.hostname ? String(root.location.hostname) : '';
    const rows = relayUrlRows(c, host).map((r) => Object.assign({ kind: 'stream' }, r))
      .concat(streamUrlRows(c).map((r) => Object.assign({ kind: 'camera' }, r)));
    const key = selected + '|' + rows.map((r) => r.kind + ' ' + r.name + ' ' + r.url).join('|');
    if (key === streamUrlKey) return;
    streamUrlKey = key;
    ui.streamUrls.textContent = '';
    rows.forEach((r) => {
      const label = streamText(r.name) + ' ' + r.kind + ' URL';
      const slug = String(r.name).replace(/[^a-zA-Z0-9_-]/g, '_');
      const field = el('input', { type: 'text', class: 'stream-url', id: r.kind + '-url-' + slug, value: r.url, readonly: true,
        size: String(r.url.length), 'aria-label': label });
      const copy = el('button', { type: 'button', id: r.kind + '-copy-' + slug, text: 'Copy', 'aria-label': 'Copy the ' + label });
      copy.addEventListener('click', () => copyStreamUrl(r, field));
      ui.streamUrls.appendChild(el('div', { class: 'stream-url-row', title: pageHelp(r.kind + '-url') || null },
        [el('span', { class: 'muted', text: label }), field, copy]));
    });
    if (!rows.length) ui.streamsSection.open = false;
    absent(ui.streamsSection, !rows.length);
  }

  // The stream addresses panel closes on a click anywhere outside it.
  function closeStreamsOutside(ev) {
    const t = ev && ev.target;
    if (!ui.streamsSection.open || !t || ui.streamsSection.contains(t)) return;
    ui.streamsSection.open = false;
  }

  // The clipboard API exists only on https or localhost; the bridge page is http, so copy falls back to a selection.
  async function copyStreamUrl(row, field) {
    const subject = labelOf(selected) + ' ' + row.name + ' ' + row.kind + ' URL';
    let ok = false;
    const clip = root.navigator && root.navigator.clipboard;
    if (clip && root.isSecureContext) {
      try {
        await clip.writeText(row.url);
        ok = true;
      } catch (e) {
        ok = false;
      }
    }
    if (!ok) {
      try {
        field.focus();
        field.select();
        ok = typeof document.execCommand === 'function' && document.execCommand('copy') === true;
      } catch (e) {
        ok = false;
      }
    }
    log(subject, ok ? { ok: true, message: 'copied' }
      : { ok: false, message: 'copy refused. Press Ctrl+C.' });
  }

  // The reason in the bridge's refusal of a stream; a stream that answers by now is closed at once.
  async function streamRefusal(url) {
    const ctl = typeof root.AbortController === 'function' ? new root.AbortController() : null;
    const timer = ctl ? setTimeout(() => ctl.abort(), REQUEST_WAIT_MS) : null;
    try {
      const res = await root.fetch(url, { signal: ctl ? ctl.signal : undefined });
      if (res.ok) {
        if (ctl) ctl.abort();
        return '';
      }
      const text = await res.text();
      try {
        return JSON.parse(text).message || '';
      } catch (e) {
        return text || 'HTTP ' + res.status;
      }
    } catch (e) {
      return 'no reply from the bridge';
    } finally {
      if (timer !== null) clearTimeout(timer);
    }
  }

  async function previewFailed(i) {
    const stream = slotStreams[i];
    if (!previewOn || !selected || !stream) return;
    const s = SLOTS[i];
    const name = selected;
    const url = ROUTES.stream(name, stream);
    slotLoaded[i] = false;
    slotFailed[i] = true;
    ui[s.img].classList.add('hidden');
    ui[s.hint].classList.remove('hidden');
    renderStale();
    // HEAD takes no stream slot of the bridge; only a refused stream is read with GET, for its reason.
    const head = await Sky.api('HEAD', url);
    const reason = head.ok ? '' : head.status === 0 ? 'no reply from the bridge' : await streamRefusal(url);
    if (name !== selected || slotStreams[i] !== stream || slotLoaded[i]) return;
    ui[s.hint].textContent = String(reason).replace(/^\S+ {2}/, '');
  }

  function onStatus(text) {
    let msg;
    try {
      msg = JSON.parse(text);
    } catch (e) {
      return;
    }
    fleet = normalizeStatus(msg);
    renderFleet();
  }

  function connectEvents() {
    if (typeof root.EventSource === 'undefined') {
      setInterval(pollStatus, 1000);
      return;
    }
    if (events && typeof events.close === 'function') events.close();
    const es = new root.EventSource(ROUTES.events);
    events = es;
    lastStatusAt = Date.now();
    es.addEventListener('status', (ev) => {
      if (es !== events) return;
      lastStatusAt = Date.now();
      const back = linkLost;
      linkLost = false;
      ui.live.className = 'badge hidden';
      ui.live.textContent = '';
      onStatus(ev.data);
      if (back) relink();
    });
    es.addEventListener('cfg', (ev) => {
      if (es === events) onFleetChange(ev.data);
    });
    es.addEventListener('error', () => {
      if (es !== events) return;
      loseLink();
      // readyState 2 is CLOSED: a non-200 answer, such as 503 with every stream slot taken, is not retried by the browser.
      if (es.readyState === 2) {
        setTimeout(() => {
          if (es === events) connectEvents();
        }, PREVIEW_RETRY_MS);
      }
    });
  }

  // The link counts as lost after four status periods without a status, at least LINK_SILENCE_MS.
  function silenceMs() {
    const hz = Number(((fleet.node || {}).web || {}).sse_hz);
    return Math.max(LINK_SILENCE_MS, hz > 0 ? 4000 / hz : 0);
  }

  // Pending requests end as no reply, so no control waits on a dead connection.
  function watchLink() {
    if (!events || Date.now() - lastStatusAt < silenceMs()) return;
    loseLink();
    Sky.api.abortAll();
    connectEvents();
  }

  // One 'Link lost' item in the status line until the next status.
  function loseLink() {
    if (linkLost) return;
    linkLost = true;
    ui.live.className = 'badge bad';
    ui.live.textContent = 'link lost';
    renderDetailState();
  }

  // After a lost link: models, camera file and settings read again, new preview connections.
  function relink() {
    if (!Object.keys(schema.profiles).length) loadSchema();
    if (!selected) return;
    loadCamConfig();
    loadSettings();
    startPreview(true);
  }

  // A camera created, removed, renamed or rebuilt elsewhere: its file and settings are read again once named.
  async function onFleetChange(text) {
    const ev = fleetEvent(text);
    if (!ev) return;
    const shown = selected;
    const gate = gatedKey;
    await pollStatus();
    const next = nextCamera(shown, fleet.cameras.map((c) => c.name), ev.names,
      fleet.cameras.filter((c) => c.connected).map((c) => c.name));
    if (next !== shown) {
      select(next);
      return;
    }
    // A new model rereads the camera with its controls; a setting written elsewhere names no camera: reread the file.
    if (!shown || gatedKey !== gate) return;
    if (ev.names.indexOf(shown) >= 0) rereadCamera();
    else if (ev.kind === 'written') loadCamConfig();
  }

  async function pollStatus() {
    const reply = await Sky.api('GET', ROUTES.status);
    if (reply.ok && reply.cameras !== undefined) {
      fleet = normalizeStatus(reply);
      renderFleet();
    }
  }

  async function loadSchema() {
    const reply = await Sky.api('GET', ROUTES.schema);
    if (!reply.ok) {
      log('camera models', reply);
      return;
    }
    schema = normalizeSchema(reply);
    capsCache = {};
    gatedKey = null;
    renderFleet();
  }

  function numberOrNull(input) {
    const s = input.value.trim();
    if (s === '') return null;
    const n = Number(s);
    return isFinite(n) ? n : NaN;
  }

  // A line under a group showing the camera's answer: the reply message, in red on a refusal.
  function answer(node, ok, text) {
    node.className = 'readout ' + (ok ? 'ok' : 'refusal');
    node.textContent = text || '';
  }

  // Each axis field is optional: an empty one leaves that axis out.
  async function sendAngle() {
    const name = selected;
    const set = currentCaps();
    const body = {};
    const bad = [];
    [['yaw', ui.angleYaw], ['pitch', ui.anglePitch]].forEach(([axis, input]) => {
      if (!hasCap(set, 'cap:can_angle axis:' + axis)) return;
      const v = numberOrNull(input);
      if (Number.isNaN(v)) bad.push(axis);
      else if (v !== null) body[axis + '_deg'] = v;
    });
    if (bad.length || !Object.keys(body).length) {
      const text = bad.length ? bad.map(streamText).join(' and ') + (bad.length > 1 ? ' not numbers' : ' not a number') :
        'no angle entered';
      answer(ui.angleResult, false, text);
      return;
    }
    // The running camera keeps its start speed until the next start; the angle carries the speed shown.
    const speed = numberOrNull(ui.angleSpeed);
    if (speed !== null && !Number.isNaN(speed)) body.speed_dps = speed;
    const reply = await post('angle', body);
    if (name !== selected) return;
    answer(ui.angleResult, reply.ok, reply.ok ? '' : withoutSubject(reply.message, name) || 'angle refused');
  }

  // The thermal vignetting correction is a one-shot: a refusal under the button, the conditions in the hover text.
  async function vignettingPress() {
    const name = selected;
    if (!name) return;
    const reply = await post('vignetting', {});
    if (name === selected) {
      answer(ui.vignettingResult, reply.ok, reply.ok ? '' : withoutSubject(reply.message, name) ||
        ACTION_WORDS.vignetting + ' refused');
    }
  }

  const MAINTENANCE = {
    reboot: ['reboot', 'Reboot camera {name}? Factory settings may be restored.'],
    network_reset: ['network reset', 'Reset network settings of camera {name}? Its address returns to the ' +
      'factory default.'],
  };

  // Reboot and network reset: refused while the vehicle is armed or the camera records, else confirmed by name.
  async function maintenance(action) {
    const name = selected;
    const c = currentCam();
    if (!name || !c) return;
    const [what, text] = MAINTENANCE[action];
    const tg = captureTargets(c, currentCaps());
    let refusal = '';
    if (c.armed === true) refusal = 'vehicle armed. Disarm, then try again.';
    else if (c.recording === true || RECORD_TARGETS.some((t) => tg[t].state === 'on')) {
      refusal = 'camera recording. Stop recording, then try again.';
    }
    if (refusal) {
      answer(ui.maintenanceResult, false, refusal);
      return;
    }
    if (!root.confirm(text.replace('{name}', labelOf(name)))) return;
    const reply = await post(action, { confirm: true });
    if (name === selected) {
      answer(ui.maintenanceResult, reply.ok, reply.ok ? '' : withoutSubject(reply.message, name) || what + ' refused');
    }
  }

  function boot() {
    const $ = $id;
    ['live', 'detail', 'detail-name', 'joystick', 'knob', 'max-rate',
      'angle-yaw', 'angle-pitch', 'angle-speed', 'angle-send', 'angle-result', 'capture-group',
      'target-card', 'target-host', 'target-card-field', 'target-host-field', 'targets-state', 'card-status',
      'host-status', 'btn-photo', 'btn-record', 'capture-refusal', 'maintenance-result',
      'settings-hint', 'settings-reload', 'restart-camera', 'camera-notice', 'camera-notice-text',
      'follow-lock', 'follow-lock-field', 'follow-lock-state', 'stream-urls', 'streams-section',
      'angle-yaw-label', 'angle-pitch-label', 'angle-speed-label', 'max-rate-label',
      'stream-choice', 'preview-toolbar', 'preview-grid', 'preview-slot', 'preview-img',
      'preview-hint', 'preview-stale', 'preview-slot-2', 'preview-img-2', 'preview-hint-2', 'preview-stale-2',
      'log', 'zoom-title', 'zoom-step', 'zoom-label', 'zoom-ticks', 'zoom-tick-list', 'log-clear', 'max-rate-field',
      'angle-speed-field', 'camera-select', 'max-rate-value', 'camera-pick',
      'zoom-panel', 'zoom-hold', 'btn-zoom-in', 'btn-zoom-out',
      'btn-lens-wide', 'btn-lens-tele', 'ai-enable',
      'ai-enable-field', 'ai-enable-state', 'ai-targets', 'ai-targets-2', 'ai-landing', 'ranging', 'ranging-field',
      'ranging-state', 'vignetting-result',
      'camcal-enable', 'camcal-board', 'camcal-lens-pinhole', 'camcal-lens-fisheye', 'camcal-unit', 'camcal-unit-field',
      'camcal-count',
      'camcal-pattern', 'camcal-board-fields', 'btn-camcal-toggle', 'btn-camcal-solve', 'btn-camcal-remove',
      'camcal-hint', 'camcal-coverage', 'camcal-cover-x', 'camcal-cover-y', 'camcal-cover-size', 'camcal-cover-skew',
      'camcal-state', 'camcal-result', 'cal-corners', 'cal-corners-line', 'cal-corners-dots',
      'cal-corners-2', 'cal-corners-line-2', 'cal-corners-dots-2', 'cal-corners-frame', 'cal-corners-frame-2',
    ].forEach((id) => {
      ui[id.replace(/-([a-z0-9])/g, (m, ch) => ch.toUpperCase())] = $(id);
    });
    log = makeLog(ui.log);
    SkyUI.bindSections(document, 'control');
    document.addEventListener('click', closeStreamsOutside);
    ui.cameraSelect.addEventListener('change', () => pickCamera(ui.cameraSelect.value));
    ui.restartCamera.addEventListener('click', restartCamera);
    ui.maxRate.addEventListener('input', () => {
      ui.maxRateValue.textContent = ui.maxRate.value + ' deg/s';
    });
    // The slider writes on release: the joystick scales by it at once, the bridge applies it at the next camera start.
    ui.maxRate.addEventListener('change', () => writeRateMax(Number(ui.maxRate.value)));
    const keyReset = (field, input, cap, label, path, write) => {
      const b = resetButton(cap, label, () => {
        const def = defaultOf(path);
        if (!known(def)) return;
        input.value = String(def);
        write(def);
      });
      const state = el('span', { class: 'setting-state', 'aria-live': 'polite' });
      field.appendChild(b);
      field.appendChild(state);
      return [b, state];
    };
    [resets.maxRate, resets.maxRateState] = keyReset(ui.maxRateField, ui.maxRate, 'axis:yaw|axis:pitch',
      'Reset full deflection rate', 'gimbal.rate_max_dps', writeRateMax);
    [resets.angleSpeed, resets.angleSpeedState] = keyReset(ui.angleSpeedField, ui.angleSpeed, 'cap:can_angle',
      'Reset angle speed', 'gimbal.slew_dps', writeSpeed);
    ui.angleSpeed.addEventListener('change', () => writeSpeed(numberOrNull(ui.angleSpeed)));
    [ui.angleYaw, ui.anglePitch].forEach((n) => SkyUI.acceptOnly(n, 'decimal', { signed: true }));
    SkyUI.acceptOnly(ui.angleSpeed, 'decimal');

    ui.angleSend.addEventListener('click', sendAngle);
    ui.targetCard.addEventListener('change', () => writeTarget('card', ui.targetCard.checked));
    ui.targetHost.addEventListener('change', () => writeTarget('host', ui.targetHost.checked));
    ui.btnPhoto.addEventListener('click', takePhoto);
    ui.btnRecord.addEventListener('click', toggleRecord);
    SkyUI.fillSelect(ui.camcalPattern, Object.keys(CAL_PATTERNS).map((p) => ({ value: p, text: CAL_PATTERNS[p].title })),
      calDraft.pattern);
    ui.camcalPattern.addEventListener('change', () => {
      calDraft.pattern = ui.camcalPattern.value;
      calDraftEdited = true;
      renderBoardFields();
      renderLensCalibration(currentCam());
    });
    SkyUI.toggle(ui.camcalEnable);
    ui.camcalEnable.addEventListener('change', () => setCalOpen(!!ui.camcalEnable.checked));
    SkyUI.toggle(ui.camcalUnit);
    ui.camcalUnit.addEventListener('change', () => pickCountUnit(!!ui.camcalUnit.checked));
    ui.camcalLensPinhole.addEventListener('click', () => pickLensModel('pinhole'));
    ui.camcalLensFisheye.addEventListener('click', () => pickLensModel('fisheye'));
    renderBoardFields();
    renderLensCalibration(null);
    ui.btnCamcalToggle.addEventListener('click', toggleLensCalibration);
    ui.btnCamcalSolve.addEventListener('click', calibrateLens);
    ui.btnCamcalRemove.addEventListener('click', () => lensCalAction('remove'));
    document.addEventListener('keydown', onSpaceKey);
    document.addEventListener('keyup', onSpaceKey);
    ui.btnLensWide.addEventListener('click', () => post('lens', { lens: 'wide' }));
    ui.btnLensTele.addEventListener('click', () => post('lens', { lens: 'tele' }));
    SkyUI.toggle(ui.aiEnable);
    ui.aiEnable.addEventListener('change', () => setAi(!!ui.aiEnable.checked));
    SkyUI.toggle(ui.ranging);
    ui.ranging.addEventListener('change', () => setRanging(!!ui.ranging.checked));
    ui.settingsReload.addEventListener('click', reloadSettings);
    SkyUI.toggle(ui.followLock);
    ui.followLock.addEventListener('change', () => setFollow(ui.followLock.checked ? 'lock' : 'follow'));
    ui.logClear.addEventListener('click', () => {
      ui.log.textContent = '';
    });
    ui.zoomStep.addEventListener('input', () => {
      if (zoomSender && !zoomLockShown) zoomSender.drag(zoomTarget());
    });
    ui.zoomStep.addEventListener('change', async () => {
      if (!zoomSender || zoomLockShown) return;
      const z = zoomSender;
      await z.release(zoomTarget());
      if (z === zoomSender && finite(z.current)) ui.zoomStep.value = String(z.current);
    });
    SLOTS.forEach((s, i) => {
      const img = ui[s.img];
      img.addEventListener('load', () => {
        if (!slotStreams[i]) return;
        slotLoaded[i] = true;
        slotFailed[i] = false;
        img.classList.remove('hidden');
        ui[s.hint].classList.add('hidden');
        fitPreview();
        renderStale();
      });
      img.addEventListener('error', () => previewFailed(i));
    });

    const simple = { 'btn-center': 'center', 'btn-point-down': 'point_down', 'btn-range': 'range' };
    Object.keys(simple).forEach((id) => {
      $(id).addEventListener('click', () => post(simple[id], {}));
    });
    $('btn-network-reset').addEventListener('click', () => maintenance('network_reset'));
    $('btn-reboot').addEventListener('click', () => maintenance('reboot'));
    $('btn-vignetting').addEventListener('click', vignettingPress);

    bindHolds();
    stopPreview();
    setInterval(retryPreview, PREVIEW_RETRY_MS);
    setInterval(pollCorners, CAL_POLL_MS);
    setInterval(watchLink, LINK_WATCH_MS);
    // A stream can change its frame size mid-stream without a new load event.
    setInterval(fitPreview, PANE_FIT_MS);
    applyGates(null);
    applyFolds(null);
    loadSchema();
    pollStatus();
    connectEvents();
  }

  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', boot);
  else boot();
})(typeof window !== 'undefined' ? window : globalThis);
