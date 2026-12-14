(function (root) {
  'use strict';

  const Sky = root.Sky || (typeof require !== 'undefined' ? require('./app.js') : null);
  const SkyUI = root.SkyUI || (typeof require !== 'undefined' ? require('./ui.js') : null);
  const ROUTES = Sky.ROUTES;

  const NODE_NAME = 'skydroid_cam_bridge';
  const NAME_RE = /^[A-Za-z][A-Za-z0-9_]*$/;
  const IPV4_RE = /^(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)(\.(25[0-5]|2[0-4]\d|1\d\d|[1-9]?\d)){3}$/;
  const HOST_RE = /^[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?(\.[A-Za-z0-9]([A-Za-z0-9-]{0,61}[A-Za-z0-9])?)*$/;
  // The camera file stores a forwarding target as udp://<host>:<port>; the page shows and accepts <host>:<port>.
  const SINK_SCHEME = 'udp://';
  const STREAM_KEY_RE = /^video\.streams\.<[^>]*>\.(.+)$/;
  const STREAM_PATH_RE = /^video\.streams\.([^.<>]+)\.([^.]+)(?:\.([0-9]+))?$/;
  const STREAM_SPEC = 'video.streams.<stream>.';
  const GROUP_TEMPLATE = '<Stream> stream';
  // A section containing fewer controls than this on a model joins its fold target.
  const FOLD_BELOW = 3;
  // The node section whose keys sit in the Cameras area of the configuration page instead of the Node tab.
  const CAMERAS_AREA = 'Cameras';
  const STATUS_PERIOD_MS = 2000;
  const IMPORT_TYPES = { json: 'application/json', yaml: 'application/yaml', yml: 'application/yaml', zip: 'application/zip' };
  const DISTORTION_LENGTHS = { plumb_bob: [5], rational_polynomial: [8], equidistant: [4] };
  // The lens model a calibration file's distortion_model names.
  const LENS_MODELS = { plumb_bob: 'Pinhole', rational_polynomial: 'Pinhole', equidistant: 'Fisheye' };
  // The bridge refuses a rectification_matrix R whose R R^T departs from I by more than this.
  const ROTATION_TOLERANCE = 1e-3;
  // Camera block paths the bridge writes after a camera write: the address, the unit record and the mount.
  const CAMERA_WRITTEN = ['ip', 'identity', 'gimbal.mount', 'ai.install_angle_deg'];
  const SWITCH_WORDS = new Map([['true', true], ['yes', true], ['on', true], ['1', true],
    ['false', false], ['no', false], ['off', false], ['0', false]]);

  function isObj(v) {
    return v !== null && typeof v === 'object' && !Array.isArray(v);
  }

  function known(v) {
    return v !== undefined && v !== null;
  }

  function finite(v) {
    return typeof v === 'number' && isFinite(v);
  }

  function has(obj, k) {
    return isObj(obj) && Object.prototype.hasOwnProperty.call(obj, k);
  }

  function clone(v) {
    return v === undefined ? undefined : JSON.parse(JSON.stringify(v));
  }

  function cap1(s) {
    return s ? s.charAt(0).toUpperCase() + s.slice(1) : s;
  }

  // 'A', 'A and B', 'A, B and C'.
  function listText(items) {
    return items.length > 1 ? items.slice(0, -1).join(', ') + ' and ' + items[items.length - 1] : (items[0] || '');
  }

  // A list of plain values reads as the values: '192.168.144.0/24, 198.51.100.0/24'.
  function fmtValue(v) {
    if (v === undefined || v === null) return '-';
    if (typeof v === 'string') return v === '' ? 'empty' : v;
    if (Array.isArray(v) && v.every((x) => x === null || typeof x !== 'object')) {
      return v.length ? v.map((x) => (typeof x === 'string' ? x : JSON.stringify(x))).join(', ') : 'none';
    }
    return JSON.stringify(v);
  }

  // Settings keys contain dots ("video.fps"), so settings.<key> splits once.
  function pathArr(path) {
    if (Array.isArray(path)) return path;
    const s = String(path);
    if (s.indexOf('settings.') === 0) return ['settings', s.slice(9)];
    return s.split('.');
  }

  function getPath(obj, path) {
    let cur = obj;
    path = pathArr(path);
    for (let i = 0; i < path.length; i++) {
      if (!isObj(cur) && !Array.isArray(cur)) return undefined;
      cur = cur[path[i]];
    }
    return cur;
  }

  function setPath(obj, path, value) {
    let cur = obj;
    path = pathArr(path);
    for (let i = 0; i < path.length - 1; i++) {
      if (!isObj(cur[path[i]])) cur[path[i]] = {};
      cur = cur[path[i]];
    }
    cur[path[path.length - 1]] = value;
  }

  function emptyObj(v) {
    return isObj(v) && Object.keys(v).length === 0;
  }

  // Removes a key and every mapping the removal leaves empty; an empty mapping never reaches a file.
  function deletePruned(obj, path) {
    const parts = pathArr(path);
    for (let i = parts.length; i > 0; i--) {
      const parent = getPath(obj, parts.slice(0, i - 1));
      if (!isObj(parent) || (i < parts.length && !emptyObj(parent[parts[i - 1]]))) return;
      delete parent[parts[i - 1]];
    }
  }

  function dropEmpty(obj) {
    Object.keys(obj).forEach((k) => {
      if (!isObj(obj[k])) return;
      dropEmpty(obj[k]);
      if (emptyObj(obj[k])) delete obj[k];
    });
  }

  // Leaf paths of a mapping; a camera block's settings keep their dotted keys.
  function leaves(obj, prefix, out) {
    out = out || [];
    Object.keys(obj || {}).forEach((k) => {
      const p = prefix ? prefix + '.' + k : k;
      const v = obj[k];
      if (!prefix && k === 'settings' && isObj(v) && Object.keys(v).length) {
        Object.keys(v).forEach((s) => out.push({ path: 'settings.' + s, value: v[s] }));
      } else if (isObj(v) && Object.keys(v).length) leaves(v, p, out);
      else out.push({ path: p, value: v });
    });
    return out;
  }

  function paramsOf(doc) {
    if (!isObj(doc)) return null;
    if (isObj(doc[NODE_NAME]) && isObj(doc[NODE_NAME].ros__parameters)) return doc[NODE_NAME].ros__parameters;
    const keys = Object.keys(doc);
    if (keys.length === 1 && isObj(doc[keys[0]]) && isObj(doc[keys[0]].ros__parameters)) return doc[keys[0]].ros__parameters;
    return doc;
  }

  // The configuration view of GET /api/config: every camera file under the camera list, beside the node values.
  function configOf(body) {
    if (isObj(body) && isObj(body.doc)) return body.doc;
    if (isObj(body) && isObj(body.config)) return body.config;
    return body;
  }

  function cameraNames(params) {
    return isObj(params) && Array.isArray(params.cameras) ? params.cameras.map(String) : [];
  }

  // Camera names are unique ignoring case, as the camera's media folder is; except is the camera being renamed.
  function nameError(params, name, except) {
    if (!NAME_RE.test(name || '')) {
      return 'name ' + JSON.stringify(name || '') + ' must be letters, digits and _, letter first';
    }
    const same = cameraNames(params).filter((n) => n !== except).find((n) => n.toLowerCase() === name.toLowerCase());
    if (same === name) return 'name ' + name + ' is already a camera';
    if (same) return 'name ' + name + ' is already a camera as ' + same;
    if (has(params, name) && name !== except) return 'name ' + name + ' is a reserved name';
    return '';
  }

  // The name a camera added without one takes: its model name, then <model>_2, <model>_3.
  function modelName(params, model) {
    const stem = String(model || 'camera').replace(/[^A-Za-z0-9_]+/g, '_').replace(/^[^A-Za-z]+/, '') || 'camera';
    for (let i = 1; ; i++) {
      const name = i === 1 ? stem : stem + '_' + i;
      if (!nameError(params, name)) return name;
    }
  }

  // ---- Schema ----------------------------------------------------------------------------------------------------

  function parseRange(r) {
    const bound = (v) => (v === null || v === undefined || v === '' ? null : Number(v));
    if (Array.isArray(r) && r.length === 2) return [bound(r[0]), bound(r[1])];
    return null;
  }

  function parseAllowedList(a) {
    if (Array.isArray(a)) return a.map(String);
    if (typeof a === 'string' && a.indexOf('|') >= 0 && a !== 'true|false') return a.split('|');
    return null;
  }

  function normType(t, spec) {
    const s = String(t || '').toLowerCase();
    if (s === 'bool' || s === 'boolean') return 'bool';
    if (s === 'int' || s === 'integer') return spec.allowed ? 'enum' : 'int';
    if (s === 'float' || s === 'number' || s === 'double') return 'float';
    if (s === 'enum' || s === 'choice' || s === 'select') return 'enum';
    if (s === 'list' || s === 'array' || s === 'seq') return 'list';
    if (s === 'map' || s === 'dict' || s === 'mapping' || s === 'object') return 'map';
    if (s === 'calibration') return 'calibration';
    if (s === 'names') return 'names';
    if (s === 'names_off') return 'names_off';
    if (s === 'ipv4' || s === 'ip') return spec.allowed ? 'enum' : 'ip';
    if (s === 'str' || s === 'string' || s === 'text' || s === 'host') return spec.allowed ? 'enum' : 'str';
    const d = spec.default;
    if (typeof d === 'boolean') return 'bool';
    if (typeof d === 'number') return Number.isInteger(d) ? 'int' : 'float';
    if (Array.isArray(d)) return 'list';
    return spec.allowed ? 'enum' : 'str';
  }

  function normKey(k) {
    const raw = Object.assign({}, k);
    raw.path = String(raw.path);
    raw.allowed = parseAllowedList(raw.allowed !== undefined ? raw.allowed : raw.values);
    raw.type = normType(raw.type, raw);
    raw.range = parseRange(raw.range);
    return raw;
  }

  // The schema of GET /api/schema, or null when the reply carries no camera sections.
  function normalizeSchema(body) {
    const s = isObj(body) && isObj(body.schema) ? body.schema : body;
    if (!isObj(s) || !isObj(s.camera) || !Array.isArray(s.camera.sections)) return null;
    const sections = s.camera.sections.filter(isObj).map((sec) => ({
      name: String(sec.name),
      fold: typeof sec.fold === 'string' && sec.fold ? sec.fold : null,
      switch: typeof sec.switch === 'string' && sec.switch ? sec.switch : null,
      keys: (Array.isArray(sec.keys) ? sec.keys : [])
        .filter((k) => isObj(k) && typeof k.path === 'string' && k.path !== 'video.streams').map(normKey),
    }));
    const profiles = {};
    const praw = isObj(s.profiles) ? s.profiles : {};
    Object.keys(praw).forEach((name) => {
      const p = isObj(praw[name]) ? praw[name] : {};
      profiles[name] = Object.assign({}, p, {
        name: name,
        streams: Array.isArray(p.streams) ? p.streams.map(String) : (isObj(p.streams) ? Object.keys(p.streams) : []),
        settings: Array.isArray(p.settings) ? p.settings.filter(isObj) : [],
      });
    });
    const nodeKeys = Array.isArray(s.node) ? s.node : (isObj(s.node) && Array.isArray(s.node.keys) ? s.node.keys : []);
    // Example entries of the page inputs that are no file key, by control id.
    const examples = {};
    // The last number of the address the bridge writes by default, by control id.
    const hosts = {};
    Object.keys(isObj(s.controls) ? s.controls : {}).forEach((id) => {
      const c = s.controls[id];
      if (isObj(c) && known(c.example) && c.example !== '') examples[id] = String(c.example);
      const host = isObj(c) && (typeof c.host === 'number' || (typeof c.host === 'string' && c.host.trim() !== ''))
        ? Number(c.host) : NaN;
      if (Number.isInteger(host) && host >= 0 && host <= 255) hosts[id] = host;
    });
    return {
      sections: sections, profiles: profiles, examples: examples, hosts: hosts,
      help: isObj(s.help) ? Object.assign({}, s.help) : {}, labels: isObj(s.labels) ? Object.assign({}, s.labels) : {},
      node: nodeKeys.filter((k) => isObj(k) && typeof k.path === 'string').map(normKey),
      rosNamespace: typeof s.ros_namespace === 'string' ? s.ros_namespace : '',
    };
  }

  function camSpecs(sch) {
    return sch ? [].concat.apply([], sch.sections.map((sec) => sec.keys)) : [];
  }

  function specOf(sch, path) {
    if (!sch) return null;
    return camSpecs(sch).find((k) => k.path === path) || sch.node.find((k) => k.path === path) || null;
  }

  // The switch an on: token names: on:ros is the camera's ros.enabled.
  function switchKey(name) {
    return name.indexOf('.') >= 0 ? name : name + '.enabled';
  }

  // Every key path an on: token or a section switch names: a change to one redraws the camera.
  function switchPaths(sch) {
    const out = [];
    if (!sch) return out;
    sch.sections.forEach((sec) => { if (sec.switch && out.indexOf(sec.switch) < 0) out.push(sec.switch); });
    camSpecs(sch).forEach((k) => String(k.requires || '').split(/[\s|]+/).forEach((alt) => {
      if (alt.indexOf('on:') === 0 && out.indexOf(switchKey(alt.slice(3))) < 0) out.push(switchKey(alt.slice(3)));
    }));
    return out;
  }

  function capsOf(sch, profile) {
    const entry = sch && sch.profiles[profile];
    return entry ? Sky.capSet(entry) : null;
  }

  // Each token holds by one | alternative; on:<branch> needs its switch on, or switchOn null; unknown models keep all.
  function reqHolds(expr, set, switchOn) {
    const tokens = String(expr || '').trim().split(/\s+/).filter(Boolean);
    return tokens.every((tok) => tok.split('|').some((alt) => {
      if (alt.indexOf('on:') === 0) return switchOn ? !!switchOn(switchKey(alt.slice(3))) : true;
      return !set || Sky.hasCap(set, alt);
    }));
  }

  // A key as one model has it: the schema key with the model's own label, help, range or choices over it.
  function specFor(spec, entry) {
    const own = entry && isObj(entry.keys) && isObj(entry.keys[spec.path]) ? entry.keys[spec.path] : null;
    if (!own) return spec;
    const out = Object.assign({}, spec, own);
    if (own.range !== undefined) out.range = parseRange(own.range);
    return out;
  }

  // A key the configuration page offers on the model; a hidden key has its one control on the camera view.
  function keyOffered(spec, set) {
    return !!spec && !spec.hidden && reqHolds(spec.requires, set, null);
  }

  function streamSub(spec) {
    const m = STREAM_KEY_RE.exec(spec.path);
    return m ? m[1] : '';
  }

  // Every stream of the camera model runs; a model the schema lacks takes the streams its block names.
  function streamsOf(entry, block) {
    if (entry) return (entry.streams || []).slice();
    const raw = getPath(block, ['video', 'streams']);
    return isObj(raw) ? Object.keys(raw) : (Array.isArray(raw) ? raw.map(String) : []);
  }

  // Streams of the model that take a calibration file, as the schema lists them.
  function calibrationStreams(entry) {
    const raw = entry && entry.calibration_streams;
    return Array.isArray(raw) ? raw.map(String) : [];
  }

  function streamsFor(spec, entry, block) {
    const sub = streamSub(spec);
    const all = streamsOf(entry, block);
    if (sub === 'calibration' || spec.type === 'calibration') {
      const cal = calibrationStreams(entry);
      return all.filter((s) => cal.indexOf(s) >= 0);
    }
    return all;
  }

  // Counted over both tabs and every switch state; below FOLD_BELOW controls a section joins its fold target, if any.
  function sectionPlan(sch, block) {
    const entry = sch.profiles[block.profile] || null;
    const set = capsOf(sch, block.profile);
    const plan = sch.sections.map((sec) => {
      const keys = sec.keys.map((k) => specFor(k, entry))
        .filter((k) => keyOffered(k, set) && (!streamSub(k) || streamsFor(k, entry, block).length));
      const size = keys.reduce((n, k) => n + (streamSub(k) ? streamsFor(k, entry, block).length : 1), 0);
      return { name: sec.name, fold: sec.fold, switch: sec.switch, keys: keys, size: size };
    });
    const byName = {};
    plan.forEach((p) => { byName[p.name] = p; });
    const home = (p) => {
      let t = p;
      for (let i = 0; i < plan.length && t.fold && t.size < FOLD_BELOW && byName[t.fold] && byName[t.fold] !== t; i++) {
        t = byName[t.fold];
      }
      return t;
    };
    const out = plan.map((p) => ({ name: p.name, switch: p.switch, size: p.size, keys: [], folded: [] }));
    plan.forEach((p, i) => {
      const h = home(p);
      const target = out[plan.indexOf(h)];
      if (h === p) out[i].keys = out[i].keys.concat(p.keys);
      else target.folded = target.folded.concat(p.keys.map((k) => ({ spec: k, from: p.name })));
    });
    return out.filter((p, i) => home(plan[i]) === plan[i]);
  }

  // ---- Labels and texts ---------------------------------------------------------------------------------------------

  // A key no label covers reads as its last part in words, never as the key path.
  function bareWords(path) {
    const last = String(path).split('.').pop();
    return cap1(last.replace(/_/g, ' ').trim());
  }

  // The heading of a field: the schema label, then its unit after a comma unless bare.
  function specLabel(spec, bare) {
    if (!spec) return '';
    const label = typeof spec.label === 'string' && spec.label ? spec.label : bareWords(spec.path);
    const unit = !bare && typeof spec.unit === 'string' ? spec.unit : '';
    return unit && label.slice(-(unit.length + 2)) !== ', ' + unit ? label + ', ' + unit : label;
  }

  function helpText(spec) {
    return spec && typeof spec.help === 'string' ? spec.help : '';
  }

  // The heading of a stream: the model's name for it, else the key's group heading, else '<Stream> stream'.
  function groupHeading(spec, stream, entry) {
    const named = entry && isObj(entry.stream_headings) ? entry.stream_headings[stream] : null;
    if (typeof named === 'string' && named) return named;
    const t = spec && typeof spec.group === 'string' && spec.group ? spec.group : GROUP_TEMPLATE;
    return t.replace('<Stream>', cap1(stream)).replace('<stream>', stream);
  }

  // The display text of a value: the name the schema gives it, else the value.
  function optionName(spec, v) {
    const names = spec && isObj(spec.labels) ? spec.labels : null;
    if (names && has(names, String(v))) return String(names[String(v)]);
    return fmtValue(v);
  }

  function settingName(sch, key) {
    const hit = sch ? [].concat.apply([], Object.keys(sch.profiles).map((n) => sch.profiles[n].settings))
      .find((s) => (s.key || s.name) === key && typeof s.label === 'string') : null;
    return hit ? hit.label : bareWords(key);
  }

  // The field heading of a key path inside a camera block or the node block; never the path itself.
  function fieldName(rest, sch, profile) {
    const entry = sch && sch.profiles[profile] ? sch.profiles[profile] : null;
    const specAt = (p) => {
      const spec = specOf(sch, p);
      return spec ? specFor(spec, entry) : null;
    };
    const st = STREAM_PATH_RE.exec(rest);
    if (st) {
      const spec = specAt(STREAM_SPEC + st[2]);
      const label = spec ? specLabel(spec, true) : bareWords(st[2]);
      if (st[2] === 'optical_frame') return cap1(st[1]) + ' ' + label.toLowerCase();
      return groupHeading(spec, st[1], entry) + ' ' + label + (st[3] !== undefined ? ', target ' + (Number(st[3]) + 1) : '');
    }
    const whole = /^video\.streams\.([^.]+)$/.exec(rest);
    if (whole) return groupHeading(null, whole[1], entry);
    const named = /^ros\.names\.(.+)$/.exec(rest);
    if (named) return named[1] + ' name';
    const offed = /^ros\.off\.(.+)$/.exec(rest);
    if (offed) return offed[1];
    if (rest.indexOf('settings.') === 0) return settingName(sch, rest.slice(9));
    const spec = specAt(rest);
    if (spec) return specLabel(spec, true);
    if (sch && typeof sch.labels[rest] === 'string') return sch.labels[rest];
    const idx = /^(.+)\.([0-9]+)$/.exec(rest);
    if (idx) {
      const up = specAt(idx[1]);
      if (up) return specLabel(up, true) + ' ' + (Number(idx[2]) + 1);
    }
    return bareWords(rest);
  }

  // Camera title, then field heading; a saved profile's block is 'camera'; an imported file may name a new camera.
  function displayPath(path, cameras, sch, params) {
    const s = String(path || '');
    const parts = s.split('.');
    const rest = parts.slice(1).join('.');
    if (cameras && cameras.indexOf(parts[0]) >= 0) {
      const block = isObj(params) && isObj(params[parts[0]]) ? params[parts[0]] : {};
      const entry = sch && isObj(sch.profiles) && isObj(sch.profiles[block.profile]) ? sch.profiles[block.profile] : null;
      const who = cameraTitle(parts[0], entry ? entry.model : '', block.profile);
      return rest ? who + ' ' + fieldName(rest, sch, block.profile) : who;
    }
    if (parts[0] === 'camera' && rest) return fieldName(rest, sch);
    if (rest && !specOf(sch, s) && (specOf(sch, rest) || rest.indexOf('settings.') === 0 || STREAM_PATH_RE.test(rest))) {
      return parts[0] + ' ' + fieldName(rest, sch);
    }
    return fieldName(s, sch);
  }

  // A camera as every page names it: 'C12' while it has no name of its own, else 'Nose (C12)'.
  function cameraTitle(name, model, profile) {
    return SkyUI.cameraLabel(name, model, profile);
  }

  // ---- Values -----------------------------------------------------------------------------------------------------

  // {value, text} of a key the block leaves out: the model's value, else the schema default, or null.
  function keyDefault(spec, profile, model) {
    if (spec.from_profile) {
      const table = isObj(spec.profile_defaults) ? spec.profile_defaults : {};
      const v = table[profile];
      return known(v) ? { value: v, text: (model || profile) + ' default: ' + optionName(spec, v) } : null;
    }
    return known(spec.default) ? { value: spec.default, text: 'default: ' + optionName(spec, spec.default) } : null;
  }

  // The drop-down values of a numeric field on the model; null where the field takes any number.
  function choicesOf(spec, profile) {
    let c = spec && spec.choices;
    if (isObj(c)) c = c[profile];
    return Array.isArray(c) && c.length && c.every(finite) ? c.slice() : null;
  }

  // The kind of entry a field accepts, for the keystroke filter: whole number, decimal, IP address or text.
  function entryKind(spec) {
    const t = spec && spec.type;
    if (t === 'int') return 'int';
    if (t === 'float') return 'float';
    if (t === 'ip') return 'ip';
    if (t === 'list' && (spec.item === 'float' || spec.item === 'int')) return spec.item;
    return 'text';
  }

  function exampleOf(spec) {
    return spec && known(spec.example) && spec.example !== '' ? String(spec.example) : '';
  }

  const INPUT_SIZE = { min: 6, max: 40, pad: 2, ip: '255.255.255.255' };

  // Characters a typed field shows: its longest expected entry plus 2, from range ends, example, default and value.
  function inputSize(spec, value) {
    const kind = entryKind(spec);
    const entries = [exampleOf(spec)];
    const range = spec && Array.isArray(spec.range) ? spec.range : [];
    if (kind === 'int' || kind === 'float') range.filter(finite).forEach((b) => entries.push(String(b)));
    if (kind === 'ip') entries.push(INPUT_SIZE.ip);
    [spec && spec.default, value].forEach((v) => {
      if (known(v) && !isObj(v) && !Array.isArray(v)) entries.push(String(v));
    });
    const longest = Math.max.apply(null, entries.map((s) => s.length));
    return Math.min(INPUT_SIZE.max, Math.max(INPUT_SIZE.min, longest + INPUT_SIZE.pad));
  }

  function parseValue(spec, raw) {
    const t = spec.type;
    if (t === 'bool') return { ok: true, value: !!raw };
    const s = String(raw).trim();
    if (s === '') return { ok: true, value: undefined };
    if (t === 'int' || t === 'float') {
      const n = Number(s);
      if (!isFinite(n) || !/^[-+]?[0-9.]+([eE][-+]?[0-9]+)?$/.test(s)) return { ok: false, error: s + ' not a number' };
      if (t === 'int' && !Number.isInteger(n)) return { ok: false, error: s + ' not a whole number' };
      const r = spec.range;
      if (r && spec.min_exclusive && r[0] !== null && n <= r[0]) return { ok: false, error: n + ' not above ' + r[0] };
      if (r && ((r[0] !== null && n < r[0]) || (r[1] !== null && n > r[1]))) {
        const why = r[1] === null ? ' below ' + r[0] : (r[0] === null ? ' above ' + r[1] : ' outside ' + r[0] + ' to ' + r[1]);
        return { ok: false, error: n + why };
      }
      return { ok: true, value: n };
    }
    if (t === 'ip' && !IPV4_RE.test(s)) return { ok: false, error: s + ' is not an IPv4 address' };
    if (t === 'enum' && spec.allowed && spec.allowed.indexOf(s) < 0) {
      return { ok: false, error: s + ' is not one of ' + spec.allowed.map((v) => optionName(spec, v)).join(', ') };
    }
    return { ok: true, value: s };
  }

  // A forwarding target as the field shows it: <host>:<port>.
  function sinkText(stored) {
    const s = String(stored || '');
    return s.indexOf(SINK_SCHEME) === 0 ? s.slice(SINK_SCHEME.length) : s;
  }

  // {ok, value} of a typed <host>:<port>, value in the camera file form; {ok: false, error} names what is wrong.
  function sinkValue(text) {
    const s = sinkText(String(text || '').trim());
    const at = s.lastIndexOf(':');
    const host = at > 0 ? s.slice(0, at) : '';
    const port = at > 0 ? s.slice(at + 1) : '';
    if (!host || !/^[0-9]{1,5}$/.test(port) || !(IPV4_RE.test(host) || HOST_RE.test(host))) {
      return { ok: false, error: JSON.stringify(s) + ' is not a host and port' };
    }
    if (Number(port) < 1 || Number(port) > 65535) return { ok: false, error: 'port ' + port + ' outside 1 to 65535' };
    return { ok: true, value: SINK_SCHEME + host + ':' + Number(port) };
  }

  // ---- Camera block edits -------------------------------------------------------------------------------------------

  // The streams of a block by name, each with its own entries or null.
  function streamEntries(block) {
    const raw = getPath(block, ['video', 'streams']);
    const out = {};
    if (typeof raw === 'string') out[raw] = null;
    else if (Array.isArray(raw)) raw.forEach((s) => { out[String(s)] = null; });
    else if (isObj(raw)) Object.keys(raw).forEach((k) => { out[k] = isObj(raw[k]) ? raw[k] : null; });
    return out;
  }

  function writableStream(block, sname) {
    if (!isObj(block.video)) block.video = {};
    if (!isObj(block.video.streams)) {
      const names = Object.keys(streamEntries(block));
      block.video.streams = {};
      names.forEach((n) => { block.video.streams[n] = {}; });
    }
    if (!isObj(block.video.streams[sname])) block.video.streams[sname] = {};
    return block.video.streams[sname];
  }

  function errorPath(path) {
    let p = Array.isArray(path) ? path.map(String).join('.') : String(path || '');
    const prefix = NODE_NAME + '.ros__parameters.';
    if (p.indexOf(prefix) === 0) p = p.slice(prefix.length);
    return p;
  }

  // The body of an api reply, or the argument itself where it is a body.
  function bodyOf(reply) {
    return reply && reply.body !== undefined ? reply.body : reply;
  }

  function errorList(reply) {
    const body = bodyOf(reply);
    const raw = (body && (body.errors || (body.data && body.data.errors))) || [];
    const list = Array.isArray(raw) ? raw : Object.keys(raw).map((k) => ({ path: k, message: raw[k] }));
    return list.map((e) => {
      if (typeof e === 'string') return { path: '', message: e };
      return { path: errorPath(e.path !== undefined ? e.path : e.key), message: String(e.message || e.error || '') };
    });
  }

  function errorCamera(params, path) {
    const top = String(path || '').split('.')[0];
    return cameraNames(params).indexOf(top) >= 0 ? top : '';
  }

  // {path, value} per changed leaf; null for a removed one, which the bridge fills with the model default.
  function blockWrites(before, after) {
    const data = (obj) => leaves(isObj(obj) ? obj : {}, '').filter((l) => !emptyObj(l.value));
    const was = {};
    data(before).forEach((l) => { was[l.path] = JSON.stringify(l.value); });
    const now = data(after);
    const out = now.filter((l) => was[l.path] !== JSON.stringify(l.value) && !(l.value === null && !has(was, l.path)))
      .map((l) => ({ path: l.path, value: clone(l.value) }));
    const kept = new Set(now.map((l) => l.path));
    Object.keys(was).forEach((p) => { if (!kept.has(p)) out.push({ path: p, value: null }); });
    return out;
  }

  // ---- Changes held until Apply -------------------------------------------------------------------------------------

  // Changes until Apply by scope, camera and path; base is the value in force each was made over, shown what showed.
  function draftStore() {
    const entries = new Map();
    const keyOf = (scope, camera, path) => JSON.stringify([scope, camera || '', path]);
    const drop = (pick) => Array.from(entries.keys()).forEach((k) => { if (pick(entries.get(k))) entries.delete(k); });
    return {
      get: (scope, camera, path) => entries.get(keyOf(scope, camera, path)) || null,
      has: (scope, camera, path) => entries.has(keyOf(scope, camera, path)),
      set: (scope, camera, path, value, base, shown) => {
        const was = entries.get(keyOf(scope, camera, path));
        entries.set(keyOf(scope, camera, path), { scope: scope, camera: camera || '', path: path, value: clone(value),
          base: was ? was.base : clone(base), shown: was ? was.shown : clone(shown) });
      },
      drop: (scope, camera, path) => entries.delete(keyOf(scope, camera, path)),
      dropCamera: (camera) => drop((e) => e.scope === 'camera' && e.camera === camera),
      // A camera renamed elsewhere keeps its changes under the new name.
      rename: (from, to) => {
        const moved = Array.from(entries.values()).filter((e) => e.scope === 'camera' && e.camera === from);
        drop((e) => moved.indexOf(e) >= 0);
        moved.forEach((e) => entries.set(keyOf('camera', to, e.path), Object.assign({}, e, { camera: to })));
      },
      entries: () => Array.from(entries.values()),
      empty: () => entries.size === 0,
      clear: () => entries.clear(),
    };
  }

  // POST /api/apply body: node, services, link and cameras, with the base of each change; a gateway takes no base.
  function applyBody(entries) {
    const body = {};
    const base = {};
    const part = (o, k) => {
      if (!isObj(o[k])) o[k] = {};
      return o[k];
    };
    (entries || []).forEach((e) => {
      const v = e.value === undefined ? null : clone(e.value);
      const b = e.base === undefined ? null : clone(e.base);
      if (e.scope === 'node' || e.scope === 'service') {
        const k = e.scope === 'node' ? 'node' : 'services';
        part(body, k)[e.path] = v;
        part(base, k)[e.path] = b;
      } else if (e.scope === 'link') {
        body.link = v;
        base.link = b;
      } else if (e.scope === 'camera') {
        part(part(body, 'cameras'), e.camera)[e.path] = v;
        if (e.path !== 'gateway') part(part(base, 'cameras'), e.camera)[e.path] = b;
      }
    });
    body.base = base;
    return body;
  }

  // ---- Readback after Apply -----------------------------------------------------------------------------------------

  // A card stays greyed after its Apply until every applied setting reads back, for at most this long.
  const READBACK_S = 15;

  // JSON with the keys of every mapping in order: a reply may list a mapping's keys in another order.
  function stableText(v) {
    if (Array.isArray(v)) return '[' + v.map(stableText).join(',') + ']';
    if (isObj(v)) return '{' + Object.keys(v).sort().map((k) => JSON.stringify(k) + ':' + stableText(v[k])).join(',') + '}';
    return JSON.stringify(v === undefined ? null : v);
  }

  // Names switched off sorted without repeats, a name mapping without self-entries, an empty value as null.
  function storedForm(path, v) {
    if (v === undefined || v === null || v === '') return null;
    if (path === 'ros.off' && Array.isArray(v)) {
      const list = Array.from(new Set(v.map(String))).sort();
      return list.length ? list : null;
    }
    if (path === 'ros.names' && isObj(v)) {
      const out = {};
      Object.keys(v).forEach((k) => { if (typeof v[k] === 'string' && v[k] && v[k] !== k) out[k] = v[k]; });
      return Object.keys(out).length ? out : null;
    }
    if (Array.isArray(v) && !v.length) return null;
    if (isObj(v) && !Object.keys(v).length) return null;
    return v;
  }

  // True when the value read is the value sent; null sent writes the default, which the bridge may store or leave out.
  function readsBack(path, sent, read, dflt) {
    const s = stableText(storedForm(path, sent));
    const r = stableText(storedForm(path, read));
    if (s === r) return true;
    const d = stableText(storedForm(path, dflt));
    return dflt !== undefined && (s === 'null' ? r === d : (r === 'null' && s === d));
  }

  // A check runs on reads of its need past request after; test: true, false, 'camera' or 'away', outlasting the bound.
  function readbackStore() {
    const cards = {};
    const waiting = (card) => !!cards[card] && cards[card].checks.length > 0;
    return {
      start: (card, checks, now) => {
        cards[card] = { checks: checks.slice(), until: now + READBACK_S * 1000, lines: [] };
      },
      busy: waiting,
      pending: () => Object.keys(cards).some(waiting),
      needs: () => {
        const out = {};
        Object.keys(cards).forEach((c) => cards[c].checks.forEach((k) => { out[k.need] = true; }));
        return out;
      },
      lines: (card) => (cards[card] ? cards[card].lines.slice() : []),
      clear: (card) => { delete cards[card]; },
      // The lines of every card whose readback ended.
      clearIdle: () => Object.keys(cards).forEach((c) => { if (!waiting(c)) delete cards[c]; }),
      rename: (from, to) => {
        if (!cards[from] || from === to) return;
        cards[to] = cards[from];
        delete cards[from];
      },
      // Runs the waiting checks on the reads in hand; the cards that freed.
      step: (reads, now) => {
        const freed = [];
        Object.keys(cards).forEach((card) => {
          const c = cards[card];
          if (!c.checks.length) return;
          const keep = [];
          c.checks.forEach((k) => {
            const seq = reads && reads.seq ? reads.seq[k.need] || 0 : 0;
            const v = seq > k.after ? k.test(reads) : false;
            if (v === true) return;
            if (v === 'camera') return;
            if (seq > k.after) k.away = v === 'away';
            keep.push(k);
          });
          if (keep.length && now >= c.until) {
            keep.filter((k) => !k.away).forEach((k) => c.lines.push({ key: k.key, bad: true,
              text: k.field + '  not read back within ' + READBACK_S + ' s' +
                (k.camera ? '. Check ' + k.camera + ', then apply again.' : '') }));
            keep.length = 0;
          }
          c.checks = keep;
          if (!keep.length) freed.push(card);
        });
        return freed;
      },
    };
  }

  // A prefill template with the camera name for <camera> and the stream for <stream>; 'camera_name' reads <camera>.
  function prefillText(template, camera, stream) {
    const t = template === 'camera_name' ? '<camera>' : String(template || '');
    return t.split('<camera>').join(camera || '').split('<stream>').join(stream || '');
  }

  const ROS_TOKEN = '[A-Za-z_][A-Za-z0-9_]*';
  const ROS_NAME_RE = new RegExp('^/?' + ROS_TOKEN + '(/' + ROS_TOKEN + ')*$');
  const ROS_NAMESPACE_RE = new RegExp('^(/' + ROS_TOKEN + ')+$');

  // '' when the name passes: relative or absolute, parts of letters, digits and underscores, none opening with a digit.
  function rosNameError(name) {
    return ROS_NAME_RE.test(String(name)) ? '' : JSON.stringify(String(name)) + ' is not a ROS name';
  }

  const ROUTER_ABSENT = 'MAVLink router not installed';

  // The router part of the node part of GET /api/status; null where the bridge reports none.
  function routerOf(node) {
    return isObj(node) && isObj(node.mavlink_router) ? node.mavlink_router : null;
  }

  // Whether a stopped router greys the MAVLink switches; false where none is installed or without a report.
  function routerHold(node) {
    const r = routerOf(node);
    return !!r && r.running === false && r.installed !== false;
  }

  // The plain state line of a host without mavlink-router, from the node part of GET /api/status; '' otherwise.
  function routerAbsent(node) {
    const r = routerOf(node);
    return r && r.running === false && r.installed === false ? ROUTER_ABSENT : '';
  }

  // No mavlink-router installed, from the node part of GET /api/status: every MAVLink part of the web UI is left out.
  function routerMissing(node) {
    const r = routerOf(node);
    return !!r && r.installed === false;
  }

  // A camera key or Node tab key of MAVLink.
  function mavlinkPath(path) {
    return /^mavlink\./.test(String(path));
  }

  // Warning lines of the MAVLink router; '' while none holds or the router file is managed by hand.
  function routerWarning(node) {
    const r = routerOf(node);
    return r && r.manage !== false && typeof r.warning === 'string' ? r.warning : '';
  }

  // GET /api/router as the Node tab shows it; text is the GET /api/router/file read, null when not read.
  function routerView(body, text) {
    const top = isObj(body) ? body : {};
    const b = isObj(top.router) ? top.router : top;
    return {
      running: b.running === true, installed: b.running === true || b.installed !== false, manage: b.manage !== false,
      path: String(b.path || ''), detected: String(b.detected_path || ''),
      operator: b.source === 'operator',
      text: typeof text === 'string' ? text : '', readable: typeof text === 'string',
    };
  }

  // GET /api/mavlink: linked camera, choices, each camera's port and ids with their values; routes default to the link.
  function linkView(body) {
    const b = isObj(body) ? body : {};
    const l = isObj(b.link) ? b.link : null;
    const numbers = (v) => (Array.isArray(v) ? v.filter(finite) : []);
    // A value set at the top of the reply, else in its link.
    const top = (k) => (b[k] !== undefined ? b[k] : (l ? l[k] : undefined));
    const route = (r) => ({ port: finite(r.port) ? r.port : null,
      cameraId: finite(r.camera_component_id) ? r.camera_component_id : null,
      gimbalId: finite(r.gimbal_component_id) ? r.gimbal_component_id : null });
    const camera = typeof b.camera === 'string' ? b.camera : '';
    const routes = {};
    if (isObj(b.routes)) Object.keys(b.routes).forEach((n) => { if (isObj(b.routes[n])) routes[n] = route(b.routes[n]); });
    if (camera && l && !routes[camera]) routes[camera] = route(l);
    const own = routes[camera] || { port: null, cameraId: null, gimbalId: null };
    return {
      camera: camera,
      cameras: (Array.isArray(b.cameras) ? b.cameras : []).filter((c) => isObj(c) && typeof c.name === 'string')
        .map((c) => ({ name: c.name, model: typeof c.model === 'string' ? c.model : '',
          profile: typeof c.profile === 'string' ? c.profile : '' })),
      routes: routes,
      address: typeof top('address') === 'string' ? top('address') : '',
      port: own.port,
      cameraId: own.cameraId,
      gimbalId: own.gimbalId,
      portRange: numbers(top('port_range')).length === 2 ? numbers(top('port_range')) : null,
      portExample: known(top('port_example')) ? String(top('port_example')) : '',
      cameraIds: numbers(top('camera_component_ids')),
      gimbalIds: numbers(top('gimbal_component_ids')),
      manage: top('manage') !== false,
      held: typeof b.held === 'string' ? b.held : '',
      absent: typeof b.absent === 'string' ? b.absent : '',
    };
  }

  // ---- Profiles, import -----------------------------------------------------------------------------------------

  function importType(fileName) {
    const m = /\.([A-Za-z0-9]+)$/.exec(String(fileName || ''));
    return (m && IMPORT_TYPES[m[1].toLowerCase()]) || '';
  }

  // A saved profile contains the camera's block; the bridge strips the address, ports, ids and frames unless asked.
  function presetBlock(block) {
    const out = clone(isObj(block) ? block : {});
    delete out.name;
    // The unit record names one camera.
    delete out.identity;
    dropEmpty(out);
    return out;
  }

  function presetRows(body) {
    let list = body;
    if (isObj(list)) list = list.presets !== undefined ? list.presets : list.data;
    if (!Array.isArray(list)) return [];
    return list.map((p) => (typeof p === 'string' ? { name: p } : p)).filter((p) => isObj(p) && p.name).map((p) => ({
      name: String(p.name),
      model: String(p.model || p.camera_model || ''),
      date: String(p.date || p.saved || ''),
      camera: String(p.camera || p.source || ''),
    }));
  }

  function presetText(p) {
    return [p.name, p.model, p.date, p.camera ? 'from ' + p.camera : ''].filter((x) => x).join('  ');
  }

  function droppedKeys(body) {
    const d = isObj(body) ? body.dropped : null;
    if (Array.isArray(d)) return d.map(String);
    return isObj(d) ? Object.keys(d) : [];
  }

  function importOutcome(reply, name) {
    const body = bodyOf(reply);
    const out = { cameras: [], stored: 0, lines: [] };
    const errorLines = (r) => errorList(r).map((e) => ({ ok: false, message: (e.path ? name(e.path) + '  ' : '') + e.message }));
    const results = isObj(body) && Array.isArray(body.results) ? body.results : null;
    if (results) {
      results.forEach((r) => {
        if (!isObj(r)) return;
        const ok = r.ok !== false && !(Array.isArray(r.errors) && r.errors.length);
        // A camera file creates its camera; any other file is a saved profile.
        if (ok && typeof r.camera === 'string' && r.camera) out.cameras.push(r.camera);
        else if (ok) out.stored += 1;
        const part = String(r.file || r.source || '');
        out.lines.push({ part: part, ok: ok, message: String(r.message || (ok ? '' : 'failed')) });
        errorLines({ body: r }).forEach((l) => out.lines.push(Object.assign({ part: part }, l)));
      });
    } else {
      if (reply && reply.ok && isObj(body) && typeof body.camera === 'string' && body.camera) out.cameras.push(body.camera);
      else if (reply && reply.ok) out.stored += 1;
      out.lines.push({ part: '', ok: !!(reply && reply.ok), message: (reply && reply.message) || (reply && reply.ok ? '' : 'failed') });
      errorLines(reply).forEach((l) => out.lines.push(Object.assign({ part: '' }, l)));
    }
    return out;
  }

  // The camera_info YAML that camera_calibration writes: top-level scalars, one level of mappings, flow lists over lines.
  function parseCameraInfoText(text) {
    const src = String(text || '');
    try {
      const j = JSON.parse(src);
      if (isObj(j)) return j;
    } catch (e) {
      /* not JSON: read as YAML below */
    }
    const scalar = (raw) => {
      const s = String(raw).trim().replace(/^(['"])(.*)\1$/, '$2');
      if (s === '') return '';
      const n = Number(s);
      return isFinite(n) && /^[-+.0-9eE]+$/.test(s) ? n : s;
    };
    const out = {};
    let parent = null;
    let pending = null;
    src.split(/\r?\n/).forEach((line0) => {
      const line = line0.replace(/\s+#.*$/, '').replace(/^#.*$/, '');
      if (pending) {
        pending.text += ' ' + line.trim();
        if (pending.text.indexOf(']') < 0) return;
        pending.set(pending.text);
        pending = null;
        return;
      }
      if (!line.trim()) return;
      const m = /^(\s*)([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$/.exec(line);
      if (!m) return;
      const nested = m[1].length > 0 && parent;
      const target = nested ? parent : out;
      const key = m[2];
      const val = m[3].trim();
      if (!nested) parent = null;
      if (val === '') {
        if (!nested) {
          out[key] = {};
          parent = out[key];
        }
        return;
      }
      const set = (t) => {
        const inner = t.slice(t.indexOf('[') + 1, t.lastIndexOf(']'));
        target[key] = inner.trim() === '' ? [] : inner.split(',').map(scalar);
      };
      if (val.charAt(0) === '[') {
        if (val.indexOf(']') < 0) pending = { text: val, set: set };
        else set(val);
        return;
      }
      target[key] = scalar(val);
    });
    return out;
  }

  // A row-major 3 by 3 matrix with a positive determinant and M M^T within ROTATION_TOLERANCE of I.
  function isRotation(m) {
    const det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
    if (!(det > 0)) return false;
    for (let i = 0; i < 3; i += 1) {
      for (let j = 0; j < 3; j += 1) {
        const dot = m[3 * i] * m[3 * j] + m[3 * i + 1] * m[3 * j + 1] + m[3 * i + 2] * m[3 * j + 2];
        if (Math.abs(dot - (i === j ? 1 : 0)) > ROTATION_TOLERANCE) return false;
      }
    }
    return true;
  }

  // {ok, width, height, model, lens, errors}: image size, camera matrix, distortion, R and P of a camera_info file.
  function checkCalibration(text) {
    const d = parseCameraInfoText(text);
    const errors = [];
    const w = d.image_width;
    const h = d.image_height;
    const matrix = (key, n) => {
      const m = isObj(d[key]) ? d[key].data : null;
      return Array.isArray(m) && m.length === n && m.every((x) => typeof x === 'number' && isFinite(x)) ? m : null;
    };
    if (!(Number.isInteger(w) && w > 0 && Number.isInteger(h) && h > 0)) errors.push('image_width and image_height not positive whole numbers');
    const km = matrix('camera_matrix', 9);
    if (!km) {
      errors.push('camera_matrix data not 9 numbers');
    } else if (!(km[0] > 0 && km[4] > 0)) {
      errors.push('camera_matrix fx or fy not above 0');
    }
    const dist = isObj(d.distortion_coefficients) ? d.distortion_coefficients.data : null;
    const model = typeof d.distortion_model === 'string' ? d.distortion_model : '';
    const models = Object.keys(DISTORTION_LENGTHS).join(', ');
    if (!has(DISTORTION_LENGTHS, model)) {
      errors.push('distortion_model ' + (model || 'missing') + ', expected one of ' + models);
    }
    if (!Array.isArray(dist) || !dist.every((x) => typeof x === 'number')) {
      errors.push('distortion_coefficients data not numbers');
    } else if (has(DISTORTION_LENGTHS, model)) {
      const want = DISTORTION_LENGTHS[model];
      if (want.indexOf(dist.length) < 0) errors.push('distortion_coefficients ' + dist.length + ' numbers, expected ' + want.join(' or ') + ' for ' + model);
    }
    const r = matrix('rectification_matrix', 9);
    if (!r) errors.push('rectification_matrix data not 9 numbers');
    else if (!isRotation(r)) errors.push('rectification_matrix is not a rotation');
    const p = matrix('projection_matrix', 12);
    if (!p) {
      errors.push('projection_matrix data not 12 numbers');
    } else if (!(p[0] > 0 && p[5] > 0 && p[4] === 0 && p[8] === 0 && p[9] === 0 && p[10] === 1 && p[11] === 0)) {
      errors.push("projection_matrix is not [fx' 0 cx' Tx; 0 fy' cy' Ty; 0 0 1 0] with fx' and fy' above 0");
    }
    // The bridge's shape check of a matrix that states rows and cols; a fixed shape's data count is checked above.
    [['camera_matrix', 3, 3], ['distortion_coefficients', 1, null], ['rectification_matrix', 3, 3],
      ['projection_matrix', 3, 4]].forEach(([key, rows, cols]) => {
      const m = isObj(d[key]) ? d[key] : null;
      if (!m || !Number.isInteger(m.rows) || !Number.isInteger(m.cols)) return;
      const want = cols === null ? m.cols : cols;
      if (m.rows !== rows || m.cols !== want) {
        errors.push(key + ' is ' + m.rows + 'x' + m.cols + ', expected ' + rows + 'x' + (cols === null ? 'n' : cols));
      } else if (cols === null && !(Array.isArray(m.data) && m.data.length === rows * want)) {
        errors.push(key + ' data not ' + rows * want + ' numbers');
      }
    });
    return { ok: !errors.length, width: w, height: h, model: model, lens: lensModel(model), errors: errors };
  }

  // 'Pinhole' or 'Fisheye' for a distortion_model, '' for one the bridge does not read.
  function lensModel(model) {
    return has(LENS_MODELS, model) ? LENS_MODELS[model] : '';
  }

  // ---- Node keys ----------------------------------------------------------------------------------------------------

  // GET /api/node: the Node tab sections, the Cameras area keys as a section of their own, and the node file values.
  function nodeTab(body) {
    const b = isObj(body) ? body : {};
    const keysOf = (list) => (Array.isArray(list) ? list : []).filter((k) => isObj(k) && typeof k.path === 'string' && !k.hidden)
      .map((k) => Object.assign(normKey(k), { basic: !!k.basic }));
    const sections = (Array.isArray(b.sections) ? b.sections : []).filter(isObj).map((sec) => ({
      name: String(sec.name),
      title: typeof sec.title === 'string' && sec.title ? sec.title : String(sec.name),
      keys: keysOf(sec.keys),
    }));
    if (Array.isArray(b.cameras_area)) sections.push({ name: CAMERAS_AREA, title: CAMERAS_AREA, keys: keysOf(b.cameras_area) });
    return { sections: sections.filter((sec) => sec.keys.length), values: isObj(b.values) ? clone(b.values) : {},
      running: isObj(b.running) ? clone(b.running) : null };
  }

  function nodeSpec(tab, path) {
    for (const sec of tab.sections) {
      const k = sec.keys.find((x) => x.path === path);
      if (k) return k;
    }
    return null;
  }

  function nodeValue(tab, path) {
    if (has(tab.values, path)) return tab.values[path];
    const spec = nodeSpec(tab, path);
    return spec ? spec.default : undefined;
  }

  // move: port or address differ from tab.running, applied by moving the page; restart: preview keys differ.
  function webPending(tab) {
    const run = tab && isObj(tab.running) ? tab.running : null;
    const differs = (p) => !!run && has(run, p) && JSON.stringify(nodeValue(tab, p)) !== JSON.stringify(run[p]);
    return { move: ['web.port', 'web.bind'].some(differs),
      restart: ['web.mjpeg_fps', 'web.mjpeg_quality'].some(differs) };
  }

  // {on, state, text, restart} of one adapter service; null without a report or an install; text empty for on, off and stopping.
  function serviceOf(node, name) {
    const all = isObj(node) && isObj(node.services) ? node.services : null;
    const s = all && isObj(all[name]) ? all[name] : null;
    if (!s) return null;
    const raw = String(s.state || '');
    const word = { running: 'on', active: 'on', stopped: 'off', inactive: 'off' }[raw] || raw;
    const state = word || (s.on === true ? 'on' : (s.on === false ? 'off' : ''));
    if (!state || state === 'absent') return null;
    const on = typeof s.on === 'boolean' ? s.on : (typeof s.enabled === 'boolean' ? s.enabled : state === 'on' || state === 'starting');
    const why = String(s.last_line || s.reason || '').trim();
    const text = state === 'failed' && why ? 'failed: ' + why : (state === 'on' || state === 'off' || state === 'stopping' ? '' : state);
    return { on: on, state: state, text: text, restart: s.restart_pending === true };
  }

  // A key the model writes through the camera, not the camera file: the schema's camera_write expression is true.
  function writesCamera(spec, set) {
    return !!spec && !!set && typeof spec.camera_write === 'string' && spec.camera_write !== '' &&
      reqHolds(spec.camera_write, set, null);
  }

  const GIMBAL_WORDS = {
    normal: 'Gimbal normal', holding: 'Gimbal holding', self_test: 'Gimbal self-test', calibrating: 'Gimbal calibrating',
    settling: 'Gimbal setup running', not_settled: 'Gimbal setup not finished', repeating_setup: 'Gimbal repeating its setup',
    limit_warning: 'Gimbal at its limit', not_holding: 'Gimbal not holding', protection: 'Gimbal protection, motors off',
    no_attitude: 'Gimbal sends no attitude', boot_mode: 'Gimbal firmware boot mode',
  };
  // The gimbal state words beside the mount; '' for a normal gimbal or none reported.
  function gimbalWords(cam) {
    const st = cam && typeof cam.gimbal_state === 'string' ? cam.gimbal_state : '';
    if (!st || st === 'normal' || st === 'holding') return '';
    const left = cam && finite(cam.gimbal_state_left_s) && st === 'calibrating' ? ', ' + Math.round(cam.gimbal_state_left_s) + ' s left' : '';
    return GIMBAL_WORDS[st] ? GIMBAL_WORDS[st] + left : '';
  }

  // The mount values a model offers: the model's own list, else the schema's.
  function mountValues(spec, set) {
    const own = spec && Array.isArray(spec.choices) && spec.choices.every((v) => typeof v === 'string') ? spec.choices : null;
    if (own) return own.slice();
    const allowed = spec && Array.isArray(spec.allowed) ? spec.allowed : [];
    const offered = set && Array.isArray(set.mount) ? set.mount : [];
    return offered.length ? allowed.filter((v) => offered.indexOf(v) >= 0) : allowed.slice();
  }

  // 'Bridge up 1:02:05, web UI up 0:42' from the node part of GET /api/status.
  function nodeFactsText(node) {
    const n = isObj(node) ? node : {};
    const parts = [];
    if (finite(n.bridge_uptime_s)) parts.push('bridge up ' + Sky.fmtDuration(n.bridge_uptime_s));
    if (finite(n.uptime_s)) parts.push('web UI up ' + Sky.fmtDuration(n.uptime_s));
    return cap1(parts.join(', '));
  }

  // ---- Camera list --------------------------------------------------------------------------------------------------

  // One row per camera file with the bridge's state; a camera the bridge does not run reads not running.
  function cameraRows(params, status, sch) {
    const byName = {};
    (isObj(status) && Array.isArray(status.cameras) ? status.cameras : []).forEach((c) => {
      if (isObj(c) && c.name) byName[c.name] = c;
    });
    return cameraNames(params).map((name) => {
      const block = isObj(params[name]) ? params[name] : {};
      const entry = sch ? sch.profiles[block.profile] : null;
      const c = byName[name] || null;
      const set = entry ? Sky.capSet(entry) : null;
      const row = {
        name: name, model: (c && c.model) || (entry && entry.model) || String(block.profile || ''),
        ip: (c && c.ip) || block.ip || (entry && entry.default_ip) || '',
        link: 'not running', up: null, recording: '', sd: '', video: '',
      };
      row.label = cameraTitle(name, row.model, block.profile);
      if (!c) return row;
      row.link = c.connected ? 'up' : 'down';
      row.up = !!c.connected;
      if (!set) return row;
      row.recording = Sky.fmtRecording(c, set);
      row.sd = Sky.hasCap(set, 'tag:SDC') && Sky.captureTargets(c, set).card.shown ? Sky.fmtSd(c) : '';
      row.video = Sky.hasCap(set, 'stream') ? Sky.videoStreams(c).map((s) => s.name + (s.alive ? ' up' : ' down')).join(', ') : '';
      return row;
    });
  }

  // The camera's own frame rate setting of the stream, else the rate the bridge reports; null while neither is read.
  function streamFpsMax(stream, cameraFps, statusCam) {
    if (isObj(cameraFps) && finite(cameraFps[stream]) && cameraFps[stream] > 0) return cameraFps[stream];
    const reported = statusCam && isObj(statusCam.stream_fps) ? statusCam.stream_fps[stream] : null;
    return finite(reported) && reported > 0 ? reported : null;
  }

  function fpsNote(fps) {
    return finite(fps) ? 'up to ' + Math.round(fps * 100) / 100 + ' fps' : '';
  }

  // Stream frame rates the camera reports through its settings: a frame rate setting of a lens is that stream's.
  function cameraFpsOf(settingsReply, entry) {
    const rows = isObj(settingsReply) && Array.isArray(settingsReply.settings) ? settingsReply.settings : [];
    const specs = entry && Array.isArray(entry.settings) ? entry.settings : [];
    const out = {};
    specs.filter((s) => s.unit === 'fps' && typeof s.lens === 'string' && s.lens).forEach((s) => {
      const row = rows.find((r) => isObj(r) && r.key === (s.key || s.name));
      if (row && finite(row.value)) out[s.lens] = row.value;
    });
    return out;
  }

  const FIRMWARE_ROUTES = {
    status: (camera) => '/api/firmware/' + encodeURIComponent(camera),
    progress: (camera) => '/api/firmware/' + encodeURIComponent(camera) + '/progress',
    check: (camera) => '/api/firmware/' + encodeURIComponent(camera) + '/check',
    flash: (camera) => '/api/firmware/' + encodeURIComponent(camera) + '/flash',
    upload: (camera) => '/api/firmware/' + encodeURIComponent(camera) + '/upload',
  };

  const FIRMWARE_KINDS = [['camera', 'Camera'], ['gimbal', 'Gimbal']];
  // Models with a gimbal image: the bridge reads a gimbal version only with a yaw axis and GSY or GAM.
  const GIMBAL_FIRMWARE_CAP = 'axis:yaw tag:GSY|tag:GAM';
  const FIRMWARE_POWER = ' Keep the camera powered until the progress bar is full or a result line shows.';

  function fwVersionKey(v) {
    return String(v || '').replace(/^[vV]/, '').split('.').map((x) => (/^\d+$/.test(x) ? Number(x) : -1));
  }

  // Newest version first.
  function fwCompare(a, b) {
    const x = fwVersionKey(a.version);
    const y = fwVersionKey(b.version);
    for (let i = 0; i < Math.max(x.length, y.length); i++) {
      const d = (y[i] === undefined ? -1 : y[i]) - (x[i] === undefined ? -1 : x[i]);
      if (d) return d;
    }
    return 0;
  }

  // 'upgrade', 'downgrade' or 'reinstall' from the installed version to the target; '' while the installed is not read.
  function fwDirection(installed, target) {
    if (!installed) return '';
    const d = fwCompare({ version: installed }, { version: target });
    return d > 0 ? 'upgrade' : d < 0 ? 'downgrade' : 'reinstall';
  }

  // Last-Modified of a stored row, or the date the server states, as YYYY-MM-DD; empty when the row carries none.
  function fwDate(text) {
    if (!text) return '';
    if (/^\d{4}-\d{2}-\d{2}$/.test(String(text))) return String(text);
    const t = Date.parse(text);
    return isFinite(t) ? new Date(t).toISOString().slice(0, 10) : String(text);
  }

  // Unix seconds as the browser's local 'HH:MM' on the day of now, else 'YYYY-MM-DD HH:MM'.
  function fwClock(unix, now) {
    if (!finite(unix)) return '';
    const d = new Date(unix * 1000);
    const pad = (x) => (x < 10 ? '0' : '') + x;
    const day = (x) => x.getFullYear() + '-' + pad(x.getMonth() + 1) + '-' + pad(x.getDate());
    const hm = pad(d.getHours()) + ':' + pad(d.getMinutes());
    return day(d) === day(new Date(finite(now) ? now : Date.now())) ? hm : day(d) + ' ' + hm;
  }

  function fwRow(r, kind) {
    const origin = String(r.origin || (r.stored ? 'downloaded' : 'server'));
    return { id: String(r.id), kind: kind, name: String(r.name || ''), version: String(r.version || ''),
      date: fwDate(r.date || r.last_modified), stored: r.stored === true, server: r.server === true,
      uploaded: origin === 'uploaded', installed: r.installed === true, latest: r.latest === true };
  }

  // Per kind: installed, latest in the kept server index, release line versions and why none is listed; index times.
  function firmwareView(reply) {
    const body = bodyOf(reply);
    const b = body && typeof body === 'object' ? body : {};
    const idx = b.index && typeof b.index === 'object' ? b.index : {};
    const parts = FIRMWARE_KINDS.map(([kind, label]) => {
      const p = b[kind + '_firmware'];
      const read = !!p && typeof p === 'object';
      const l = read && p.latest && typeof p.latest === 'object' && p.latest.version ? p.latest : null;
      const rows = (read && Array.isArray(p.versions) ? p.versions : [])
        .filter((r) => r && r.id && r.version).map((r) => fwRow(r, kind));
      const seen = new Set();
      const versions = rows.filter((r) => (seen.has(r.version) ? false : seen.add(r.version))).sort(fwCompare);
      // A camera reports its version with or without a leading V; the card shows the version alone.
      return { kind, label, read, installed: read && p.installed ? String(p.installed).replace(/^[Vv](?=\d)/, '') : '',
        latest: l ? { version: String(l.version), date: fwDate(l.date) } : null, versions,
        reason: read && typeof p.line_reason === 'string' ? p.line_reason : '' };
    });
    return { model: b.model ? String(b.model) : '', parts, busy: b.busy === true,
      fetched: finite(idx.fetched_unix) ? idx.fetched_unix : null, offline: typeof idx.offline === 'string' ? idx.offline : '',
      pushRefusal: typeof b.push_refusal === 'string' ? b.push_refusal : '', uploadMax: finite(b.upload_max_bytes) ? b.upload_max_bytes : null };
  }

  // 'Installed  1.7.6' and 'Latest  1.7.6, checked 18:25' per the server read; Latest empty while it is read again.
  function fmtFirmwarePart(p, view, checking, now) {
    const installed = 'Installed  ' + (p.installed || 'not read');
    const at = view && view.fetched !== null ? fwClock(view.fetched, now) : '';
    const offline = !!(view && view.offline);
    let latest;
    if (checking) latest = '';
    else if (p.latest) latest = 'Latest  ' + p.latest.version + (at ? ', checked ' + at : '') + (offline ? '; server not reached' : '');
    else if (p.reason && p.installed) latest = 'Latest  not known';
    else if (offline || !at) latest = 'Latest  server not reached';
    else latest = 'Latest  none, checked ' + at;
    return { installed: installed, latest: latest };
  }

  // One row of a card's version list: '1.7.6  2026-08-06  stored  installed, latest'.
  function fmtFirmwareVersion(row) {
    const source = row.uploaded ? 'uploaded' : row.stored ? 'stored' : 'on server';
    const marks = [row.installed ? 'installed' : '', row.latest ? 'latest' : ''].filter(Boolean).join(', ');
    return [row.version, row.date, source, marks].filter(Boolean).join('  ');
  }

  // The line under an empty version list while the camera has not answered the version read.
  function fmtFirmwareHint(p) {
    if (p.versions.length) return '';
    return p.installed ? '' : 'Check the camera link, then reopen this section.';
  }

  // The row a card selects until another is selected: the latest when it is newer than the installed one.
  function fwDefaultPick(p) {
    const latest = p.versions.find((r) => r.latest);
    return latest && fwDirection(p.installed, latest.version) === 'upgrade' ? latest.id : '';
  }

  // Text of the flash confirmation: the version, the camera and the direction from the installed version.
  function firmwareConfirm(camera, model, row, installed, profile) {
    const who = model ? cameraTitle(camera, model, profile) : camera + ', model not read';
    const dir = fwDirection(installed, row.version);
    const what = row.kind + ' firmware ' + row.version + ' on ' + who + '?';
    const verb = row.stored ? 'Flash ' : 'Download and flash ';
    const why = dir === 'reinstall' ? ' Reinstalls the installed version.' : dir ? ' ' + cap1(dir) + ' from ' + installed + '.' : '';
    return verb + what + why + FIRMWARE_POWER;
  }

  // The page's flash refusal from the current camera state, else the bridge's push_refusal; the server repeats each.
  function firmwarePushRefusal(cam, busy, bridgeRefusal) {
    if (!cam) return 'flash refused - camera not running. Choose a listed camera.';
    if (busy) return 'flash refused - flash in progress. Wait for the result line.';
    if (!cam.connected) return 'flash refused - link down. Check the camera link, then flash again.';
    if (cam.recording) return 'flash refused - recording. Stop recording, then flash again.';
    return bridgeRefusal || '';
  }

  // GET /api/firmware/<camera>/progress: ok only for a done flash whose version the camera confirmed.
  function firmwareProgress(reply) {
    const body = bodyOf(reply);
    const b = body && typeof body === 'object' ? body : {};
    const img = b.image && typeof b.image === 'object' ? b.image : {};
    const what = [img.kind, img.name, img.version].filter(Boolean).join(' ');
    const value = finite(b.percent) ? Math.max(0, Math.min(100, Math.round(b.percent))) : 0;
    const message = b.message ? String(b.message) : '';
    if (b.state === 'running') {
      return { running: true, value, text: '' };
    }
    if (b.state === 'done') {
      const verified = !(b.result && b.result.verified === false) && b.phase !== 'UNVERIFIED';
      if (verified) return { running: false, value: 100, ok: true, text: message };
      return { running: false, value: 0, ok: false,
        text: (message || what + '  unverified') + '. Flash again if Installed is unchanged.' };
    }
    if (b.state === 'failed') {
      return { running: false, value: 0, ok: false, text: message || 'flash failed' };
    }
    return { running: false, value: 0, ok: true, text: '' };
  }

  const Config = {
    nameError, normalizeSchema, cameraTitle, exampleOf, inputSize, sinkValue, applyBody, prefillText, rosNameError,
    linkView, routerHold, routerAbsent, routerMissing, routerWarning, checkCalibration, nodeTab, streamFpsMax, modelName,
    webPending, serviceOf, GIMBAL_FIRMWARE_CAP, firmwareConfirm,
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = Config;

  if (typeof document === 'undefined') return;

  const el = Sky.el;
  const $ = (id) => document.getElementById(id);
  const ENTRY_KINDS = { int: 'whole', float: 'decimal', ip: 'ip' };

  // Only the kind's entries, a minus where the range goes below 0, the example on focus; size sets the width.
  function typed(input, spec) {
    const kind = entryKind(spec);
    const r = spec && spec.range;
    const signed = (kind === 'int' || kind === 'float') && !(r && r[0] !== null && r[0] >= 0);
    SkyUI.acceptOnly(input, ENTRY_KINDS[kind] || 'text', { signed: signed });
    const example = exampleOf(spec);
    if (example) SkyUI.example(input, example);
    input.setAttribute('size', String(inputSize(spec, input.value)));
  }

  // Everything of one setting after its label, in this order: the control, any readout or note, the state line.
  function fieldBody(parts) {
    return el('span', { class: 'field-body' }, parts);
  }

  // A drop-down of the values; a value outside them heads the list, and none is selected while the value is unknown.
  function selectControl(spec, dp, values, value, cast, onSet) {
    const list = values.map(String);
    if (known(value) && list.indexOf(String(value)) < 0) list.unshift(String(value));
    const s = el('select', { 'data-path': dp }, list.map((v) => el('option', { value: v, text: optionName(spec, v) })));
    s.value = known(value) ? String(value) : '';
    if (!known(value)) s.selectedIndex = -1;
    s.addEventListener('change', () => onSet(cast(s.value)));
    return s;
  }

  // An on and off setting is a switch; a choice from a set remains a checkbox.
  function toggleInput(checked, attrs) {
    const c = el('input', Object.assign({ type: 'checkbox', role: 'switch', class: 'toggle', checked: !!checked }, attrs || {}));
    const mark = () => c.setAttribute('aria-checked', c.checked ? 'true' : 'false');
    mark();
    c.addEventListener('change', mark);
    SkyUI.toggle(c);
    return c;
  }

  // A refused value stays out of the draft; fields disable while busy(), as an apply reply drops what it sent.
  function nodeEditor(log, redraw, draft, nameOf, busy) {
    // {text, raw, page} per path: page marks a refusal of the page, which holds Apply back; raw is the refused text.
    const marks = {};
    let tab = nodeTab(null);
    const own = (path) => (has(tab.values, path) ? tab.values[path] : null);
    const named = (path) => {
      const spec = nodeSpec(tab, path);
      return (nameOf && nameOf(path)) || (spec ? specLabel(spec) : bareWords(path));
    };

    // The value a text key shows while its value in force is empty; '' for a key without one.
    function prefillOf(spec) {
      const text = spec.type === 'str' || spec.type === 'ip';
      return text && typeof spec.prefill === 'string' && spec.prefill ? spec.prefill : '';
    }

    function blank(path) {
      const v = nodeValue(tab, path);
      return v === '' || v === null || v === undefined;
    }

    // A value back at the one in force leaves the draft, as do the prefill and an emptied field over an empty value.
    function write(spec, value) {
      const path = spec.path;
      const v = value === undefined ? null : value;
      delete marks[path];
      const pre = prefillOf(spec);
      const same = pre && blank(path) && (v === null || v === pre) ? true
        : (v === null ? !has(tab.values, path) : JSON.stringify(v) === JSON.stringify(nodeValue(tab, path)));
      if (same) draft.drop('node', '', path);
      else draft.set('node', '', path, v, own(path));
      redraw();
    }

    function refuse(spec, message, raw) {
      marks[spec.path] = { text: message, raw: raw, page: true };
      draft.drop('node', '', spec.path);
      redraw();
    }

    // The value a control shows: the change waiting, else the value in force; an empty value shows the prefill.
    function shown(spec) {
      const e = draft.get('node', '', spec.path);
      const v = !e ? nodeValue(tab, spec.path) : (e.value === null ? spec.default : e.value);
      const pre = prefillOf(spec);
      return pre && (v === '' || v === null || v === undefined) ? pre : v;
    }

    function listControl(spec, value) {
      const items = Array.isArray(value) ? value.slice() : [];
      const numeric = spec.item === 'float' || spec.item === 'int';
      const label = specLabel(spec);
      const box = el('div', { class: 'list-editor', 'data-list': spec.path });
      const parse = (raw) => (numeric ? parseValue({ type: 'float' }, raw) : { ok: true, value: String(raw).trim() });
      const entry = (attrs) => {
        const n = el('input', Object.assign({ type: 'text' }, attrs));
        typed(n, { type: numeric ? 'float' : 'str', example: spec.example });
        return n;
      };
      items.forEach((v, i) => {
        const n = entry({ value: String(v), 'data-path': spec.path + '.' + i, 'aria-label': label + ' ' + (i + 1) });
        n.addEventListener('change', () => {
          const r = parse(n.value);
          if (!r.ok || r.value === undefined || r.value === '') return refuse(spec, r.error || 'entry empty');
          const next = items.slice();
          next[i] = r.value;
          return write(spec, next);
        });
        box.appendChild(el('div', { class: 'item' }, [n, el('button', {
          type: 'button', text: 'Remove', 'aria-label': 'Remove ' + v + ' from ' + label,
          onclick: () => write(spec, items.filter((_, j) => j !== i)),
        })]));
      });
      const add = entry({ 'aria-label': 'New entry of ' + label });
      box.appendChild(el('div', { class: 'item' }, [add, el('button', {
        type: 'button', text: 'Add', 'aria-label': 'Add to ' + label,
        onclick: () => {
          const r = parse(add.value);
          if (!r.ok || r.value === undefined || r.value === '') return refuse(spec, r.error || 'entry empty');
          return write(spec, items.concat([r.value]));
        },
      })]));
      return box;
    }

    function keyControl(spec) {
      const value = shown(spec);
      const t = spec.type;
      if (t === 'bool') {
        const c = toggleInput(!!value, { 'data-path': spec.path });
        c.addEventListener('change', () => write(spec, c.checked));
        return c;
      }
      const choices = choicesOf(spec, '');
      const onSet = (v) => write(spec, v);
      if (choices) return selectControl(spec, spec.path, choices, value, Number, onSet);
      if (t === 'enum') return selectControl(spec, spec.path, spec.allowed || [], value, (v) => v, onSet);
      if (t === 'list') return listControl(spec, value);
      const mark = marks[spec.path];
      const text = mark && typeof mark.raw === 'string' ? mark.raw : (known(value) ? String(value) : '');
      const n = el('input', { type: 'text', value: text, 'data-path': spec.path });
      typed(n, spec);
      n.addEventListener('change', () => {
        const r = parseValue(spec, n.value);
        if (!r.ok) return refuse(spec, r.error, n.value);
        return write(spec, r.value === undefined ? null : r.value);
      });
      return n;
    }

    // A field waiting for Apply carries the class changed, a mark without words.
    function keyField(spec) {
      const control = keyControl(spec);
      const mark = marks[spec.path];
      const id = 'node-' + spec.path.replace(/[^A-Za-z0-9]+/g, '-');
      if (control.tagName !== 'DIV') control.id = id;
      if (busy()) {
        if (control.tagName !== 'DIV') control.disabled = true;
        else ['input', 'button'].forEach((tag) => control.querySelectorAll(tag).forEach((n) => { n.disabled = true; }));
      }
      const cls = 'field' + (mark ? ' refused' : '') + (draft.has('node', '', spec.path) ? ' changed' : '');
      return el('div', { class: cls, 'data-key': spec.path }, [
        el('label', { for: control.tagName !== 'DIV' ? id : null, text: specLabel(spec), title: helpText(spec) || null }),
        fieldBody([control,
          el('span', { class: 'setting-state', 'aria-live': 'polite', text: mark ? mark.text : '' })]),
      ]);
    }

    function keysBody(sec) {
      return [el('div', { class: 'form-grid' }, sec.keys.map(keyField))];
    }

    // A new read of the node file: a change made over a value that changed since leaves the draft with one line.
    function take(t) {
      draft.entries().filter((e) => e.scope === 'node').forEach((e) => {
        const now = has(t.values, e.path) ? t.values[e.path] : null;
        if (JSON.stringify(now) === JSON.stringify(e.base)) return;
        draft.drop('node', '', e.path);
        const spec = nodeSpec(t, e.path);
        log(named(e.path), { ok: false,
          message: 'change dropped - changed elsewhere to ' + fmtValue(now === null && spec ? spec.default : now) });
      });
      tab = t;
      Object.keys(marks).forEach((k) => { if (!marks[k].page) delete marks[k]; });
    }

    return {
      set: (t) => {
        tab = t;
        Object.keys(marks).forEach((k) => delete marks[k]);
      },
      take: take,
      tab: () => tab,
      keysBody: keysBody,
      own: own,
      named: named,
      mark: (path) => marks[path] || null,
      markError: (path, text) => { marks[path] = { text: text, page: false }; },
      clearMark: (path) => { delete marks[path]; },
      // Every refusal, or with replied only the refusals of an apply reply.
      clearMarks: (replied) => Object.keys(marks).forEach((k) => { if (!replied || !marks[k].page) delete marks[k]; }),
      // The refusals of the page, without those of the keys skip names.
      refusals: (skip) => Object.keys(marks).filter((k) => marks[k].page && !(skip && skip(k))).length,
      // The readback of an applied key: the node file reads the value sent, or the default where null was sent.
      check: (e, after) => {
        const spec = nodeSpec(tab, e.path);
        return { key: e.path, field: named(e.path), camera: '', after: after, need: 'node',
          test: (R) => readsBack(e.path, e.value, has(R.node, e.path) ? R.node[e.path] : undefined,
            spec ? spec.default : undefined) };
      },
      // A key off its default waits as a change to the default; a key at its default takes no change.
      resetAll: (names, except) => {
        tab.sections.filter((sec) => names.indexOf(sec.name) >= 0).forEach((sec) => sec.keys.forEach((spec) => {
          if (except && except(spec.path)) return;
          delete marks[spec.path];
          const differs = has(tab.values, spec.path) && JSON.stringify(tab.values[spec.path]) !== JSON.stringify(spec.default);
          if (differs) draft.set('node', '', spec.path, null, own(spec.path));
          else draft.drop('node', '', spec.path);
        }));
        redraw();
      },
    };
  }

  // fn takes each pushed camera file change {names, kind}, onStatus one status a period; other lines are dropped.
  function onFleetChange(fn, onStatus) {
    let takenAt = -Infinity;
    SkyUI.events(ROUTES.events, {
      cfg: (data) => {
        const ev = Sky.fleetEvent(data);
        if (ev) fn(ev);
      },
      status: (data) => {
        if (!onStatus || Date.now() - takenAt < STATUS_PERIOD_MS) return;
        let body = null;
        try {
          body = JSON.parse(data);
        } catch (e) {
          return;
        }
        if (!isObj(body)) return;
        takenAt = Date.now();
        onStatus(body);
      },
    });
  }

  const APPLY_ROUTE = '/api/apply';

  // A confirm refused sooner than this was answered by the browser, which shows no dialog once dialogs are blocked.
  const CONFIRM_BLOCKED_MS = 150;
  const CONFIRM_BLOCKED = 'apply  not sent - browser blocked the confirmation. Allow dialogs for this page, then apply.';
  const APPLY_CANCELLED = 'apply  cancelled. Changes still wait.';

  // The plan, one confirm when it names an effect or extra adds a line, then the apply; null on a cancelled confirm.
  async function applyRun(body, extra) {
    const r = await Sky.api('POST', APPLY_ROUTE, Object.assign({}, body, { confirm: false }));
    if (!r.ok || !isObj(r.plan)) return r;
    const effects = Array.isArray(r.plan.effects) ? r.plan.effects : [];
    const text = [typeof r.plan.confirm === 'string' ? r.plan.confirm : '', extra || ''].filter(Boolean).join(' ');
    if (effects.length || extra) {
      const asked = Date.now();
      if (!root.confirm(text)) {
        return Date.now() - asked < CONFIRM_BLOCKED_MS ? { ok: false, blocked: true, message: CONFIRM_BLOCKED } : null;
      }
    }
    return Sky.api('POST', APPLY_ROUTE, Object.assign({}, body, { confirm: true }));
  }

  // The line of an apply that changed nothing or stopped part way, for the card head; '' for an apply that ran whole.
  function applyNote(r) {
    if (r === null) return APPLY_CANCELLED;
    return r.ok ? '' : String(r.message || 'apply  failed');
  }

  // An apply reply that moves the page to another address or reloads it; no readback runs.
  function movesPage(r) {
    return (typeof r.move_to === 'string' && !!r.move_to) || finite(r.reload_after_s);
  }

  function followMove(r) {
    if (typeof r.move_to === 'string' && r.move_to && root.location) root.location.href = r.move_to;
    else if (finite(r.reload_after_s) && root.location && typeof root.location.reload === 'function') {
      root.setTimeout(() => root.location.reload(), r.reload_after_s * 1000);
    }
  }

  // cancelled, applied, partial (applied in part before a failure), stale (changed elsewhere), refused or failed.
  function applyKind(r) {
    if (r === null || r.blocked) return 'cancelled';
    if (r.ok) return 'applied';
    if (Array.isArray(r.failed)) return 'partial';
    if (Array.isArray(r.conflicts) && r.conflicts.length) return 'stale';
    if (Array.isArray(r.errors) && r.errors.length) return 'refused';
    return 'failed';
  }

  // A change of the draft named by a Change or FieldError of an apply reply; a reply path under the change's path counts.
  function sameSetting(e, c) {
    const p = String(c && c.path !== undefined ? c.path : '');
    return !!c && e.scope === c.scope && (e.camera || '') === (c.camera || '') &&
      (e.path === p || p.indexOf(e.path + '.') === 0 || (p !== '' && e.path.indexOf(p + '.') === 0));
  }

  function paintBar(apply, discard, waits, refused, running) {
    if (apply) apply.disabled = !!running || !waits || refused > 0;
    if (discard) discard.disabled = !!running || (!waits && !refused);
  }

  function paintReadback(box, lines) {
    box.textContent = '';
    lines.forEach((l) => box.appendChild(el('div', { class: 'notice' + (l.bad ? ' bad' : ''), 'data-readback': l.key },
      [el('span', { text: l.text })])));
  }

  // A card whose Apply runs or reads back is greyed, every control of it disabled.
  function greyCard(node, controls, busy) {
    node.classList.toggle('busy', busy);
    if (!busy) return;
    ['input', 'select', 'button', 'textarea'].forEach((tag) => controls.querySelectorAll(tag).forEach((n) => {
      n.disabled = true;
    }));
  }

  // The reads the readback runs on, each kept only when no later request was read before it.
  function noteNode(reads, body, seq) {
    if (seq <= (reads.seq.node || 0)) return;
    reads.seq.node = seq;
    reads.node = isObj(body) && isObj(body.values) ? clone(body.values) : {};
  }

  function noteStatus(reads, seq) {
    if (seq > (reads.seq.status || 0)) reads.seq.status = seq;
  }

  function labelAll(rows) {
    rows.forEach(([n, text, help]) => {
      n.textContent = text;
      if (help) n.setAttribute('title', help);
    });
  }

  // Clear empties the action log; leaving the page while a change waits asks first.
  function bindLeave(logBox, waits) {
    $('log-clear').addEventListener('click', () => {
      logBox.textContent = '';
    });
    root.addEventListener('beforeunload', (ev) => {
      if (!waits()) return;
      ev.preventDefault();
      ev.returnValue = '';
    });
  }

  // The two adapter services, by service name: the section they head and their words.
  const ADAPTERS = {
    ros: { section: 'ROS', label: 'ROS service' },
    mavlink: { section: 'MAVLink', label: 'MAVLink service' },
  };

  // Bridge-wide settings waiting for Apply, the ROS and MAVLink sections with their service; MAVLink holds the router rows.
  function nodePage() {
    const ui = { sections: $('node-sections'), facts: $('node-facts'), log: $('log'), apply: $('btn-apply'),
      discard: $('btn-discard'), resetAll: $('btn-reset-all'), card: $('node-card'), readback: $('node-readback') };
    const log = Sky.makeLog(ui.log);
    const ROUTER_CONF = 'mavlink.router_conf';
    const ROUTER_MANAGE = 'mavlink.router_manage';
    let schemaTexts = { labels: {}, help: {} };
    const textOf = (id, fallback) => (typeof schemaTexts.labels[id] === 'string' && schemaTexts.labels[id] ? schemaTexts.labels[id] : fallback);
    const helpOf = (id) => (typeof schemaTexts.help[id] === 'string' ? schemaTexts.help[id] : '') || null;
    const nameOf = (path) => (path === ROUTER_CONF ? textOf('router-path', 'Router file')
      : (path === ROUTER_MANAGE ? textOf('router-manage', 'Manage router file') : ''));
    // The changes of this page until Apply: node keys, the services, the MAVLink camera and its port and ids.
    const draft = draftStore();
    const editor = nodeEditor(log, draw, draft, nameOf, () => greyed());
    let status = { node: {} };
    // Until the first status the router state is unknown and counts as absent.
    let statusSeen = false;
    let pushedAt = -Infinity;
    // Adapter services with a restart request pending.
    const serviceBusy = {};
    // Parts that follow the bridge status: the service switches and their restart buttons.
    let liveParts = [];
    // The MAVLink router as GET /api/router reports it; null where this bridge serves no router route.
    let router = null;
    // The router file as the editor contains it, kept across redraws until Save or a reload.
    let routerDraft = null;
    let routerBusy = false;
    // The reply line of the last router file save or restore, shown under its buttons.
    let routerNote = null;
    // The line of the last Apply that did not run whole, shown under the card head.
    let applyLine = '';
    // The camera linked to MAVLink as GET /api/mavlink reports it; null where this bridge serves no such route.
    let link = null;
    let applying = false;
    // The readback of the node card after its Apply, and the reads it runs on, each with its request number.
    const rb = readbackStore();
    const reads = { seq: {}, node: null, link: null };
    let reqSeq = 0;
    let polling = false;
    // A pushed change that came while an apply ran, read once it ends.
    let pushDue = false;
    // The refusal beside the service switches, the Camera list and the route fields, by field id: {text, raw, page}.
    const fieldMarks = {};
    const LINK_ROUTE = '/api/mavlink';
    const RESTORE_ROUTE = '/api/router/restore';
    // A router installed during an apply is read once the apply ends.
    let routerDue = false;

    // The node card is greyed from its Apply until every applied setting reads back.
    function greyed() {
      return applying || rb.busy('node');
    }

    function noRouter() {
      return !statusSeen || routerMissing(status.node);
    }

    // A change of the MAVLink section: its keys, its service, the camera link and the port and ids of the linked camera.
    function mavlinkChange(e) {
      return (e.scope === 'node' && mavlinkPath(e.path)) || (e.scope === 'service' && e.path === 'mavlink') ||
        e.scope === 'link' || (e.scope === 'camera' && !!routeId(e.path));
    }

    // A field of the MAVLink section other than a node key, by field id.
    function mavlinkField(id) {
      return id === 'service-mavlink' || id.indexOf('mavlink-') === 0;
    }

    function branches() {
      return Object.keys(ADAPTERS).filter((n) => serviceOf(status.node, n));
    }

    // The adapter service of a Node tab section: ros for ROS, mavlink for MAVLink; '' for any other section.
    function branchOf(secName) {
      return branches().find((n) => ADAPTERS[n].section === secName) || '';
    }

    // The service that hides a node key while it shows off; '' while the key is shown.
    function governedOff(path) {
      const sec = editor.tab().sections.find((x) => x.name !== CAMERAS_AREA && x.keys.some((k) => k.path === path));
      const name = sec ? branchOf(sec.name) : '';
      return name && !serviceShown(name) ? name : '';
    }

    // A refusal of a hidden field does not disable Apply.
    function refusals() {
      const gone = noRouter();
      return editor.refusals((k) => governedOff(k) || (gone && mavlinkPath(k))) +
        Object.keys(fieldMarks).filter((k) => fieldMarks[k].page && !(gone && mavlinkField(k))).length;
    }

    // Waits without turning Apply on: a change of a key its service hides, other than a return to its default, and any MAVLink change without mavlink-router.
    function heldHidden(e) {
      return (noRouter() && mavlinkChange(e)) || (e.scope === 'node' && e.value !== null && governedOff(e.path) !== '');
    }

    // The changes Apply sends.
    function shownEntries() {
      return draft.entries().filter((e) => !heldHidden(e));
    }

    function renderBar() {
      paintBar(ui.apply, null, shownEntries().length > 0, refusals(), greyed());
      paintBar(null, ui.discard, !draft.empty(), refusals(), greyed());
      ui.resetAll.disabled = greyed();
    }

    // The readback lines under the card head; every control of the card greyed while its Apply runs.
    function paintBusy() {
      paintReadback(ui.readback, (applyLine ? [{ key: 'apply', bad: true, text: applyLine }] : []).concat(rb.lines('node')));
      greyCard(ui.card, ui.sections, greyed());
    }

    // The service switches, the MAVLink camera controls and the bar follow the draft and the status.
    function repaint() {
      liveParts.forEach((fn) => fn());
      renderBar();
      paintBusy();
    }

    // The address the web UI moves to: the Web UI address, else this host where the web UI listens on every address.
    function webUrl(tab) {
      const bind = String(nodeValue(tab, 'web.bind') || '');
      const host = bind && bind !== '0.0.0.0' ? bind : String((root.location && root.location.hostname) || 'localhost');
      return 'http://' + host + ':' + nodeValue(tab, 'web.port') + '/node';
    }

    // The Web UI section applies its own port and address, and restarts for the preview.
    function webActions(tab) {
      const pend = webPending(tab);
      const out = [];
      if (pend.move) {
        out.push(el('button', {
          type: 'button', id: 'btn-web-apply', class: 'primary', text: textOf('web-apply', 'Apply web UI address'),
          title: helpOf('web-apply'),
          onclick: async () => {
            const url = webUrl(tab);
            if (!root.confirm('Move the web UI to ' + url.replace(/node$/, '') + '?')) return;
            const r = await Sky.api('POST', ROUTES.webApply, { confirm: true });
            if (!r.ok) log('web UI address', r);
            if (r.ok && root.location) root.location.href = url;
          },
        }));
      }
      if (pend.restart) {
        out.push(el('button', {
          type: 'button', id: 'btn-web-restart', class: 'primary', text: textOf('web-restart', 'Restart web UI to apply'),
          title: helpOf('web-restart'),
          onclick: async () => {
            const r = await Sky.api('POST', ROUTES.webRestart, {});
            if (!r.ok) log('web UI restart', r);
            if (r.ok && root.location && typeof root.location.reload === 'function') root.setTimeout(() => root.location.reload(), 2000);
          },
        }));
      }
      return out.length ? [el('div', { class: 'row web-apply' }, out)] : [];
    }

    // One router read at a time: a status read and an apply that both start one share it.
    let routerRead = null;
    function loadRouter() {
      if (!routerRead) routerRead = readRouter().finally(() => { routerRead = null; });
      return routerRead;
    }

    async function readRouter() {
      routerDue = false;
      // Both routes refuse with 409 without mavlink-router.
      if (noRouter()) {
        router = null;
        takeLink(null);
        routerDraft = null;
        dropLocked();
        draw();
        return;
      }
      const seq = ++reqSeq;
      const [r, m] = await Promise.all([Sky.api('GET', ROUTES.router), Sky.api('GET', LINK_ROUTE)]);
      if (m.ok) noteLink(linkView(m.body), seq);
      // A bridge without the route answers 404 or 501, and that part is left out.
      const quiet = (x) => x.status === 404 || x.status === 409 || x.status === 501;
      if (!r.ok && !quiet(r)) log('router', r);
      if (!m.ok && !quiet(m)) log('MAVLink camera', m);
      // Without mavlink-router, with the file managed by hand, or with no router running and no file named, no router file is read.
      const bare = r.ok ? routerView(r.body, null) : null;
      const f = bare && bare.installed && bare.manage && (bare.running || bare.operator) ? await Sky.api('GET', ROUTES.routerFile) : null;
      if (f && !f.ok) log('router', f);
      router = r.ok ? routerView(r.body, f && f.ok && typeof f.text === 'string' ? f.text : null) : null;
      takeLink(m.ok ? linkView(m.body) : null);
      routerDraft = null;
      dropLocked();
      draw();
    }

    // Link changes stay while their base values are in force; during an apply the reply's own changes leave with it.
    function takeLink(next) {
      if (!applying) draft.entries().forEach((e) => {
        if (e.scope !== 'link' && !(e.scope === 'camera' && routeId(e.path))) return;
        // Without a reply the camera controls are absent, and their changes with them.
        if (!next) {
          draft.drop(e.scope, e.camera, e.path);
          dropMark(e);
          return;
        }
        const now = e.scope === 'link' ? next.camera || null
          : (next.routes[e.camera] ? routeValue(next, e.camera, routeId(e.path)) : null);
        if (JSON.stringify(now) === JSON.stringify(e.base)) return;
        draft.drop(e.scope, e.camera, e.path);
        dropMark(e);
        const subject = e.scope === 'link' ? textOf('mavlink-camera', 'Camera') : textOf(routeId(e.path), LINK_FIELDS[routeId(e.path)].label);
        const shown = e.scope === 'link' ? (now ? linkTitleIn(next, now) : 'None') : fmtValue(now);
        log(subject, { ok: false, message: 'change dropped - changed elsewhere to ' + shown });
      });
      link = next;
    }

    async function routerCall(subject, method, route, body) {
      routerBusy = true;
      routerNote = null;
      draw();
      const r = await Sky.api(method, route, body);
      if (!r.ok || r.message) log(subject, r);
      routerNote = r.message ? { ok: !!r.ok, message: String(r.message) } : null;
      routerBusy = false;
      if (r.ok) await loadRouter();
      else draw();
      return r;
    }

    // Router file: an emptied field returns to the running router's file; the found file shown over no path is no change.
    function setRouterPath(input) {
      const v = router;
      const value = input.value.trim();
      editor.clearMark(ROUTER_CONF);
      const same = value === v.path || (!v.path && value === v.detected) || (!value && !v.operator);
      if (same) draft.drop('node', '', ROUTER_CONF);
      else draft.set('node', '', ROUTER_CONF, value || null, editor.own(ROUTER_CONF));
      draw();
    }

    // Manage router file hands the router file to the operator, or back to the bridge.
    function setRouterManage(on) {
      editor.clearMark(ROUTER_MANAGE);
      if (on === router.manage) draft.drop('node', '', ROUTER_MANAGE);
      else draft.set('node', '', ROUTER_MANAGE, on, editor.own(ROUTER_MANAGE));
      draw();
    }

    // A camera as the camera list of a GET /api/mavlink reply names it.
    function linkTitleIn(view, name) {
      const c = view ? view.cameras.find((x) => x.name === name) : null;
      return cameraTitle(name, c ? c.model : '', c ? c.profile : '');
    }

    // The camera linked once the changes apply: the change waiting, else the camera linked now; '' for none.
    function linkedCamera() {
      const e = draft.get('link', '', 'camera');
      return e ? e.value || '' : link.camera;
    }

    // One camera, or none, linked to MAVLink; the cameras whose link changes restart at Apply.
    function setLink(name) {
      delete fieldMarks['mavlink-camera'];
      if ((name || '') === link.camera) draft.drop('link', '', 'camera');
      else draft.set('link', '', 'camera', name || null, link.camera || null);
      draw();
    }

    // The listening port and component ids of the linked camera, by field id: the camera key of each.
    const LINK_FIELDS = {
      'mavlink-port': { path: 'mavlink.endpoint.port', key: 'port', label: 'Listening port' },
      'mavlink-camera-id': { path: 'mavlink.camera_component_id', key: 'cameraId', label: 'Camera component id' },
      'mavlink-gimbal-id': { path: 'mavlink.gimbal_component_id', key: 'gimbalId', label: 'Gimbal component id' },
    };

    function routeId(path) {
      return Object.keys(LINK_FIELDS).find((id) => LINK_FIELDS[id].path === path) || '';
    }

    function routeValue(view, cam, id) {
      const r = view && view.routes[cam];
      return r ? r[LINK_FIELDS[id].key] : null;
    }

    // The value a route field shows: the change waiting, else the value in force.
    function routeShown(cam, id) {
      const e = draft.get('camera', cam, LINK_FIELDS[id].path);
      return e ? e.value : routeValue(link, cam, id);
    }

    // One field of the linked camera after the page check; a refused value keeps its text with the reason beside it.
    function setRoute(id, input) {
      const f = LINK_FIELDS[id];
      const cam = linkedCamera();
      const raw = String(input.value).trim();
      const was = routeValue(link, cam, id);
      const ids = id === 'mavlink-camera-id' ? link.cameraIds : link.gimbalIds;
      let parsed;
      if (id === 'mavlink-port') parsed = parseValue({ type: 'int', range: link.portRange }, raw);
      else if (ids.length && ids.indexOf(Number(raw)) < 0 && Number(raw) !== was) parsed = { ok: false, error: raw + ' is not one of ' + ids.join(', ') };
      else parsed = { ok: true, value: Number(raw) };
      if (!parsed.ok || parsed.value === undefined) {
        const text = parsed.error || 'empty';
        fieldMarks[id] = { text: text, raw: raw, page: true };
        draft.drop('camera', cam, f.path);
        repaint();
        return;
      }
      delete fieldMarks[id];
      if (parsed.value === was) draft.drop('camera', cam, f.path);
      else draft.set('camera', cam, f.path, parsed.value, was);
      repaint();
    }

    // {absent, hold}: the router states that lock the MAVLink section's camera controls.
    function linkLock() {
      // The status, read again each period, wins over the reply of GET /api/mavlink, which a draft keeps.
      const live = !!routerOf(status.node);
      const absent = live ? routerAbsent(status.node) : link.absent;
      return { absent: absent, hold: absent ? '' : (live ? routerHold(status.node) : link.held) };
    }

    // A change whose control locks leaves the draft; a lock seen during an apply waits for the next read.
    function dropLocked() {
      if (applying) return;
      const gone = (e) => {
        draft.drop(e.scope, e.camera, e.path);
        dropMark(e);
      };
      const lock = link ? linkLock() : { absent: '', hold: '' };
      const line = lock.absent || lock.hold;
      const hidden = noRouter();
      const mavlinkLock = routerHold(status.node);
      draft.entries().forEach((e) => {
        if (hidden && mavlinkChange(e)) gone(e);
        else if (line && e.scope === 'link') gone(e);
        else if (line && e.scope === 'camera' && routeId(e.path)) gone(e);
        else if (mavlinkLock && e.scope === 'service' && e.path === 'mavlink') gone(e);
        else if (router && e.scope === 'node' && (e.path === ROUTER_MANAGE || e.path === ROUTER_CONF)) {
          const locked = !router.installed || (e.path === ROUTER_CONF && !router.manage);
          if (locked) gone(e);
        }
      });
    }

    // A camera control of the MAVLink section: disabled while the router lock holds, else showing its refusal.
    function lockedRow(id, label, control, extra, changed) {
      const state = el('span', { class: 'setting-state', 'aria-live': 'polite' });
      const row = el('div', { class: 'field', 'data-key': id },
        [el('label', { for: id, text: label, title: helpOf(id) }), fieldBody([control].concat(extra, [state]))]);
      const paint = () => {
        const lock = linkLock();
        const mark = !lock.absent && !lock.hold ? fieldMarks[id] || null : null;
        control.disabled = greyed() || !!lock.hold || !!lock.absent;
        row.classList.toggle('held', !!lock.hold);
        row.classList.toggle('refused', !!mark);
        row.classList.toggle('changed', changed());
        state.textContent = mark ? mark.text : '';
      };
      paint();
      liveParts.push(paint);
      return row;
    }

    function routeRow(id, control, extra) {
      control.addEventListener('change', () => setRoute(id, control));
      return lockedRow(id, textOf(id, LINK_FIELDS[id].label), control, extra || [],
        () => draft.has('camera', linkedCamera(), LINK_FIELDS[id].path));
    }

    function idSelect(id, ids, value) {
      const list = ids.map(String);
      if (list.indexOf(String(value)) < 0) list.unshift(String(value));
      const s = el('select', { id: id, title: helpOf(id) }, list.map((v) => el('option', { value: v, text: v })));
      s.value = String(value);
      return s;
    }

    // The camera selector, then the port and ids of the camera linked once the changes apply.
    function linkRows() {
      const cam = linkedCamera();
      const pick = el('select', { id: 'mavlink-camera', title: helpOf('mavlink-camera') });
      pick.appendChild(el('option', { value: '', text: 'None' }));
      link.cameras.forEach((c) => pick.appendChild(el('option', { value: c.name, text: linkTitleIn(link, c.name) })));
      pick.value = cam;
      pick.addEventListener('change', () => setLink(pick.value));
      // The camera selector is disabled until the router runs.
      const rows = [lockedRow('mavlink-camera', textOf('mavlink-camera', 'Camera'), pick, [],
        () => draft.has('link', '', 'camera'))];
      const r = cam ? link.routes[cam] : null;
      if (r && r.port !== null) {
        const mark = fieldMarks['mavlink-port'];
        const value = mark && typeof mark.raw === 'string' ? mark.raw : String(routeShown(cam, 'mavlink-port'));
        const port = el('input', { type: 'text', id: 'mavlink-port', value: value, title: helpOf('mavlink-port') });
        typed(port, { type: 'int', range: link.portRange, example: link.portExample });
        // The address a router block written by hand sends to.
        rows.push(routeRow('mavlink-port', port, [el('span', { class: 'readout', text: 'UDP ' + link.address })]));
      }
      // A camera component id fixed at one value is no choice.
      if (r && r.cameraId !== null && link.cameraIds.length !== 1) {
        rows.push(routeRow('mavlink-camera-id', idSelect('mavlink-camera-id', link.cameraIds, routeShown(cam, 'mavlink-camera-id'))));
      }
      if (r && r.gimbalId !== null) {
        rows.push(routeRow('mavlink-gimbal-id', idSelect('mavlink-gimbal-id', link.gimbalIds, routeShown(cam, 'mavlink-gimbal-id'))));
      }
      return rows;
    }

    // After the MAVLink service switch.
    function addLinkRows(body) {
      if (!link) return;
      let grid = body.find((n) => n.classList && n.classList.contains('form-grid'));
      if (!grid) {
        grid = el('div', { class: 'form-grid' });
        body.unshift(grid);
      }
      const kids = Array.from(grid.children);
      const at = kids.findIndex((n) => n.getAttribute('data-key') === 'service-mavlink');
      const ref = kids[at + 1] || null;
      linkRows().forEach((n) => grid.insertBefore(n, ref));
    }

    // The warning lines of the MAVLink router, painted from each status read.
    function foreignNotice() {
      const text = el('span', { text: '' });
      const box = el('div', { class: 'notice hidden', 'data-notice': 'router-foreign' }, [text]);
      const paint = () => {
        const line = routerWarning(status.node);
        text.textContent = line;
        box.classList.toggle('hidden', !line);
      };
      paint();
      liveParts.push(paint);
      return box;
    }

    const ROUTER_FOLD = 'open.node.router-file';

    // The router rows of the MAVLink section; the file rows show only while the bridge manages the file in force.
    function routerRows() {
      const v = router;
      const manageWait = draft.get('node', '', ROUTER_MANAGE);
      const manage = toggleInput(manageWait ? manageWait.value !== false : v.manage, { id: 'router-manage', title: helpOf('router-manage') });
      manage.disabled = routerBusy || greyed() || !v.installed;
      manage.addEventListener('change', () => setRouterManage(manage.checked));
      const manageMark = editor.mark(ROUTER_MANAGE);
      const manageRow = el('div', { class: 'field' + (manageWait ? ' changed' : '') + (manageMark ? ' refused' : ''),
        'data-key': 'router-manage' }, [
        el('label', { for: 'router-manage', text: textOf('router-manage', 'Manage router file'), title: helpOf('router-manage') }),
        fieldBody([manage,
          manageMark ? el('span', { class: 'setting-state', 'aria-live': 'polite', text: manageMark.text }) : null])]);
      const rows = [manageRow, foreignNotice()];
      if (!v.installed || !v.manage) return rows;
      const lines = v.text.split('\n').length;
      const editor0 = el('textarea', { id: 'router-text', class: 'router-text', rows: String(Math.min(40, Math.max(8, lines + 1))),
        spellcheck: 'false', 'aria-label': 'MAVLink router file text', disabled: !v.readable });
      editor0.value = routerDraft !== null ? routerDraft : v.text;
      editor0.addEventListener('input', () => { routerDraft = editor0.value; });
      const save = el('button', { type: 'button', id: 'btn-router-save', class: 'primary',
        text: textOf('router-save', 'Save router file'), disabled: routerBusy || !v.readable,
        title: helpOf('router-save'),
        onclick: () => routerCall('router', 'PUT', ROUTES.routerFile, { text: editor0.value, confirm: true }) });
      const restore = el('button', { type: 'button', id: 'btn-router-restore',
        text: textOf('router-restore', 'Restore router file'), disabled: routerBusy || !v.running,
        title: helpOf('router-restore'),
        onclick: () => {
          if (!root.confirm('Restore router file? MAVLink camera unlinks and restarts; ' +
            'ground station link drops for about 2 s.')) return undefined;
          return routerCall('router', 'POST', RESTORE_ROUTE, { confirm: true });
        } });
      const pathWait = draft.get('node', '', ROUTER_CONF);
      // An emptied field returns to the file the bridge found.
      const pathShown = pathWait ? String(pathWait.value || v.detected) : (v.path || v.detected);
      const path = el('input', { type: 'text', id: 'router-path', value: pathShown,
        size: String(inputSize({ type: 'text', example: v.detected }, pathShown)), spellcheck: 'false',
        disabled: routerBusy || greyed(), title: helpOf('router-path') });
      path.addEventListener('change', () => setRouterPath(path));
      const pathMark = editor.mark(ROUTER_CONF);
      const field = el('div', { class: 'field' + (pathMark ? ' refused' : '') + (pathWait ? ' changed' : ''),
        'data-key': 'router-path' }, [
        el('label', { for: 'router-path', text: textOf('router-path', 'Router file'), title: helpOf('router-path') }),
        fieldBody([path,
          pathMark ? el('span', { class: 'setting-state', 'aria-live': 'polite', text: pathMark.text }) : null])]);
      // The file of a stopped router with no file named is not read: the editor stays, disabled.
      const fold = el('details', { class: 'subfold router-fold', 'data-fold': 'router-file' }, [
        el('summary', { text: textOf('router', 'Router file text'), title: helpOf('router') }),
        el('div', { class: 'subfold-body' }, [
          v.readable || !(v.running || v.operator) ? editor0
            : el('div', { class: 'muted', text: 'Router file not readable' }),
          el('div', { class: 'row' }, [save, restore]),
          routerNote ? el('div', { class: 'notice' + (routerNote.ok ? '' : ' bad'), 'data-notice': 'router-reply' },
            [el('span', { text: routerNote.message })]) : null])]);
      fold.open = !!SkyUI.load(ROUTER_FOLD, false);
      fold.addEventListener('toggle', () => SkyUI.save(ROUTER_FOLD, !!fold.open));
      return rows.concat([field, fold]);
    }

    // After the link rows and the MAVLink keys, and shown with the service off.
    function addRouterRows(body) {
      let grid = body.find((n) => n.classList && n.classList.contains('form-grid'));
      if (!grid) {
        grid = el('div', { class: 'form-grid' });
        body.unshift(grid);
      }
      routerRows().forEach((n) => grid.appendChild(n));
    }

    // The switch shows the change waiting, else the state the status reports.
    function serviceShown(name) {
      const e = draft.get('service', '', name);
      const sv = serviceOf(status.node, name);
      return e ? e.value === true : !!(sv && sv.on);
    }

    // Painted from the draft and each status read; off hides the governed keys, except a field holding a refusal.
    function serviceParts(name) {
      const a = ADAPTERS[name];
      let governed = [];
      const id = 'service-' + name;
      const c = toggleInput(false, { id: id, 'data-service': name });
      const state = el('span', { class: 'setting-state', 'aria-live': 'polite' });
      const row = el('div', { class: 'field', 'data-key': id }, [
        el('label', { for: id, text: textOf(id, a.label), title: helpOf(id) }), fieldBody([c, state])]);
      const restart = el('button', {
        type: 'button', id: 'btn-restart-' + name, class: 'primary hidden', text: textOf('service-restart-' + name, 'Restart ' + a.section + ' to apply'),
        title: helpOf('service-restart-' + name), onclick: () => restartService(name),
      });
      const paint = () => {
        const sv = serviceOf(status.node, name);
        if (!sv) return;
        const on = serviceShown(name);
        c.checked = on;
        c.setAttribute('aria-checked', on ? 'true' : 'false');
        // The MAVLink switch is disabled until the router runs.
        const hold = name === 'mavlink' ? routerHold(status.node) : '';
        const mark = fieldMarks[id] || null;
        c.disabled = greyed() || !!serviceBusy[name] || !!hold;
        row.classList.toggle('held', !!hold);
        row.classList.toggle('refused', sv.state === 'failed' || (!!mark && !hold));
        row.classList.toggle('changed', draft.has('service', '', name));
        state.textContent = serviceBusy[name] ? '' : (mark ? mark.text : sv.text);
        // A restart applies only to a service that runs and stays on.
        restart.classList.toggle('hidden', !sv.restart || !!serviceBusy[name] || !sv.on || !on);
        governed.forEach((n) => n.classList.toggle('hidden', !on));
      };
      c.addEventListener('change', () => {
        if (name === 'ros') rosNote();
        setService(name, c.checked);
      });
      paint();
      liveParts.push(paint);
      return { row: row, restart: restart, govern: (nodes) => { governed = nodes; paint(); } };
    }

    // A camera publishes only with both switches on.
    function rosNote() {
      const text = 'A camera publishes on ROS only with ROS service and its ROS topics and services on.';
      if (typeof root.alert === 'function') root.alert(text);
    }

    function setService(name, on) {
      const sv = serviceOf(status.node, name);
      delete fieldMarks['service-' + name];
      if (sv && on === sv.on) draft.drop('service', '', name);
      else draft.set('service', '', name, on, sv ? sv.on : null);
      repaint();
    }

    async function restartService(name) {
      const tab = editor.tab();
      const text = name === 'ros'
        ? 'Restart ROS? Topics return on domain ' + fmtValue(nodeValue(tab, 'ros.domain_id')) +
          (nodeValue(tab, 'ros.local_only') === true ? ', host only' : '') + '.'
        : 'Restart MAVLink? Autopilot and ground station lose every camera and gimbal briefly.';
      if (!root.confirm(text)) return;
      serviceBusy[name] = true;
      liveParts.forEach((fn) => fn());
      const r = await Sky.api('POST', ROUTES.service(name), { restart: true });
      if (!r.ok) log(name, r);
      delete serviceBusy[name];
      await readStatus();
    }

    // The refusal beside the field of a change that left the draft goes with it.
    function dropMark(e) {
      if (e.scope === 'node') editor.clearMark(e.path);
      else if (fieldIdOf(e)) delete fieldMarks[fieldIdOf(e)];
    }

    // The field id of a reply's setting on this page; '' for a node key, which its own field shows.
    function fieldIdOf(c) {
      if (c.scope === 'service') return 'service-' + c.path;
      if (c.scope === 'link') return 'mavlink-camera';
      if (c.scope === 'camera') return routeId(c.path);
      return '';
    }

    function subjectOf(c) {
      if (c.scope === 'node') return editor.named(c.path);
      if (c.scope === 'service') return ADAPTERS[c.path] ? ADAPTERS[c.path].label : c.path;
      if (c.scope === 'link') return textOf('mavlink-camera', 'Camera');
      const id = routeId(c.path);
      return id ? textOf(id, LINK_FIELDS[id].label) : c.path;
    }

    // Each refusal of an apply reply beside its field.
    function markErrors(list) {
      (list || []).filter(isObj).forEach((e) => {
        const text = String(e.message || 'refused');
        const id = fieldIdOf(e);
        if (e.scope === 'node') editor.markError(String(e.path), text);
        else if (id) fieldMarks[id] = { text: text, page: false };
        else log(subjectOf(e), { ok: false, message: text });
      });
    }

    // Reads the node file again; the changes still waiting stay over values unchanged.
    async function readNode() {
      const seq = ++reqSeq;
      const r = await Sky.api('GET', ROUTES.node);
      if (!r.ok) return;
      editor.take(nodeTab(r.body));
      noteNode(reads, r.body, seq);
    }

    // Reads the node file, the router and the camera link again.
    async function reread() {
      await readNode();
      await Promise.all([readStatus(), loadRouter()]);
    }

    function noteLink(view, seq) {
      if (seq <= (reads.seq.link || 0)) return;
      reads.seq.link = seq;
      reads.link = view;
    }

    // The readback of one applied change of the node card: the node file, the service state or the camera link.
    function checkOf(e, after) {
      if (e.scope === 'node') return editor.check(e, after);
      const key = e.scope === 'camera' ? e.camera + '.' + e.path : e.scope + '.' + e.path;
      const out = { key: key, field: subjectOf(e), camera: '', after: after };
      if (e.scope === 'service') {
        return Object.assign(out, { need: 'status', test: () => {
          const sv = serviceOf(status.node, e.path);
          return !!sv && sv.on === (e.value === true);
        } });
      }
      if (e.scope === 'link') {
        return Object.assign(out, { need: 'link', test: (R) => !!R.link && (R.link.camera || null) === (e.value || null) });
      }
      const id = routeId(e.path);
      return Object.assign(out, { need: 'link', test: (R) => !!R.link && routeValue(R.link, e.camera, id) === e.value });
    }

    // Runs the readback on the reads in hand; the card ungreys once no check waits.
    function stepReadback() {
      if (!rb.pending()) return;
      if (rb.step(reads, Date.now()).length) draw();
      else paintBusy();
    }

    // While a readback waits, each period reads again what its checks need.
    async function pollReadback() {
      if (!rb.pending() || polling) return;
      polling = true;
      const needs = rb.needs();
      const seq = ++reqSeq;
      const [n, m] = await Promise.all([needs.node ? Sky.api('GET', ROUTES.node) : null,
        needs.link ? Sky.api('GET', LINK_ROUTE) : null]);
      if (n && n.ok) noteNode(reads, n.body, seq);
      if (m && m.ok) noteLink(linkView(m.body), seq);
      polling = false;
      stepReadback();
    }

    async function apply() {
      if (greyed() || !shownEntries().length || refusals()) return;
      // A change of a key its service hides is never applied; it leaves once the confirm is passed.
      const hidden = draft.entries().filter(heldHidden);
      rb.clear('node');
      const sent = shownEntries();
      const routerKey = sent.some((e) => e.scope === 'node' && (e.path === ROUTER_CONF || e.path === ROUTER_MANAGE));
      const extra = routerKey && router && routerDraft !== null && routerDraft !== router.text
        ? 'Unsaved editor changes are discarded.' : '';
      applying = true;
      applyLine = '';
      pushDue = false;
      draw();
      const r = await applyRun(applyBody(sent), extra);
      const mark = reqSeq;
      applying = false;
      applyLine = applyNote(r);
      const kind = applyKind(r);
      if (kind === 'cancelled') {
        draw();
        if (pushDue) takeFleetChange();
        return;
      }
      hidden.forEach((h) => {
        draft.drop(h.scope, h.camera, h.path);
        dropMark(h);
      });
      if (!r.ok || r.message) log('apply', r);
      if (kind === 'stale') {
        r.conflicts.filter(isObj).forEach((c) => {
          draft.entries().filter((e) => sameSetting(e, c)).forEach((e) => {
            draft.drop(e.scope, e.camera, e.path);
            dropMark(e);
          });
          log(subjectOf(c), { ok: false, message: 'change dropped - changed elsewhere to ' + fmtValue(c.value) });
        });
      }
      if (kind !== 'stale' && kind !== 'failed') {
        editor.clearMarks(true);
        Object.keys(fieldMarks).forEach((k) => { if (!fieldMarks[k].page) delete fieldMarks[k]; });
      }
      if (kind === 'refused') markErrors(r.errors);
      if (kind === 'applied') sent.forEach((e) => draft.drop(e.scope, e.camera, e.path));
      if (kind === 'partial') {
        (Array.isArray(r.applied) ? r.applied : []).filter(isObj).forEach((c) => {
          sent.filter((e) => sameSetting(e, c)).forEach((e) => draft.drop(e.scope, e.camera, e.path));
        });
        markErrors(r.failed);
      }
      const done = kind === 'applied' ? sent : (kind === 'partial'
        ? sent.filter((e) => (Array.isArray(r.applied) ? r.applied : []).some((c) => sameSetting(e, c))) : []);
      if (done.length && !movesPage(r)) rb.start('node', done.map((e) => checkOf(e, mark)), Date.now());
      if (kind === 'applied' || kind === 'partial' || kind === 'stale' || pushDue) await reread();
      else draw();
      stepReadback();
      followMove(r);
    }

    // Every field back at its value in force, the refusals of the page and the readback lines cleared.
    function discard() {
      if (greyed()) return;
      applyLine = '';
      draft.clear();
      editor.clearMarks();
      Object.keys(fieldMarks).forEach((k) => delete fieldMarks[k]);
      rb.clear('node');
      draw();
    }

    // Every Node tab key to its default as a waiting change; services, camera link and router file keep their values.
    function resetAll() {
      if (greyed()) return;
      const hidden = noRouter();
      const names = editor.tab().sections.filter((sec) => sec.name !== CAMERAS_AREA &&
        !(hidden && sec.name === ADAPTERS.mavlink.section)).map((sec) => sec.name);
      editor.resetAll(names, (p) => p === ROUTER_CONF || p === ROUTER_MANAGE);
    }

    function draw() {
      ui.sections.textContent = '';
      liveParts = [];
      const tab = editor.tab();
      const shown = branches();
      const names = tab.sections.filter((sec) => sec.name !== CAMERAS_AREA).map((sec) => sec.name);
      shown.forEach((n) => { if (names.indexOf(ADAPTERS[n].section) < 0) names.push(ADAPTERS[n].section); });
      if ((link || router) && names.indexOf(ADAPTERS.mavlink.section) < 0) names.push(ADAPTERS.mavlink.section);
      const hidden = noRouter();
      names.forEach((secName) => {
        if (hidden && secName === ADAPTERS.mavlink.section) return;
        const sec = tab.sections.find((x) => x.name === secName) || { name: secName, title: secName, keys: [] };
        const branch = shown.find((n) => ADAPTERS[n].section === secName);
        const sv = branch ? serviceParts(branch) : null;
        const linkHere = !!link && secName === ADAPTERS.mavlink.section;
        const routerHere = !!router && secName === ADAPTERS.mavlink.section;
        const opens = !!sv || linkHere || routerHere || sec.keys.some((k) => k.basic);
        const web = sec.keys.some((k) => k.path === 'web.port');
        const body = sec.keys.length ? editor.keysBody(sec) : [];
        if (sv) {
          const grid = body.find((n) => n.classList && n.classList.contains('form-grid'));
          // Link and router rows join after this and stay shown with the service off: the router follows the camera.
          sv.govern(grid ? Array.from(grid.children) : []);
          if (grid) grid.insertBefore(sv.row, grid.firstChild);
          else body.push(el('div', { class: 'form-grid' }, [sv.row]));
          body.push(el('div', { class: 'row' }, [sv.restart]));
        }
        if (linkHere) addLinkRows(body);
        if (routerHere) addRouterRows(body);
        const s = SkyUI.section({
          page: 'node', id: sec.name, title: sec.title, open: opens, cls: 'panel',
          children: body.concat(web ? webActions(tab) : []),
        });
        ui.sections.appendChild(s.node);
      });
      renderBar();
      paintBusy();
    }

    async function load() {
      const [r, sch] = await Promise.all([Sky.api('GET', ROUTES.node), Sky.api('GET', ROUTES.schema)]);
      const norm = sch.ok ? normalizeSchema(sch.body) : null;
      if (norm) schemaTexts = { labels: norm.labels, help: norm.help };
      labelAll([[ui.apply, textOf('apply', 'Apply'), helpOf('apply')],
        [ui.discard, textOf('discard', 'Discard changes'), helpOf('discard')],
        [ui.resetAll, textOf('reset-all', 'Reset all'), helpOf('reset-all')]]);
      if (!r.ok) {
        log('node', r);
        return;
      }
      editor.set(nodeTab(r.body));
      draw();
    }

    // A changed service set or router install redraws, a router change rereads unless drafted; during an apply that waits for its reply.
    function takeStatus(body) {
      const shown = () => branches().join(',') + '|' + noRouter();
      const routerKey = () => routerHold(status.node) + '|' + routerAbsent(status.node) + '|' +
        ((routerOf(status.node) || {}).manage === false);
      const before = shown();
      const routerBefore = routerKey();
      const missingBefore = noRouter();
      status = Sky.normalizeStatus(body);
      statusSeen = true;
      ui.facts.textContent = nodeFactsText(status.node);
      const waits = draft.entries().length;
      // Without mavlink-router a waiting MAVLink change is dropped without a log line.
      draft.entries().filter((e) => e.scope === 'service' && !applying && !(noRouter() && mavlinkChange(e))).forEach((e) => {
        const sv = serviceOf(status.node, e.path);
        if (!sv || sv.on === e.base) return;
        draft.drop('service', '', e.path);
        dropMark(e);
        log(ADAPTERS[e.path].label, { ok: false, message: 'change dropped - changed elsewhere to ' + (sv.on ? 'on' : 'off') });
      });
      dropLocked();
      if (shown() !== before || draft.entries().length !== waits) draw();
      else repaint();
      // Boot reads the router and the camera link only here, once a status shows mavlink-router.
      if (missingBefore && !noRouter()) {
        routerDue = true;
        if (applying) pushDue = true;
        else loadRouter();
        return;
      }
      if (!router || routerDraft !== null || routerKey() === routerBefore) return;
      if (applying) pushDue = true;
      else loadRouter();
    }

    async function readStatus() {
      const seq = ++reqSeq;
      const r = await Sky.api('GET', ROUTES.status);
      if (!r.ok) return;
      takeStatus(r.body);
      noteStatus(reads, seq);
      stepReadback();
    }

    // Rereads the node file and the camera link, and the router unless its editor holds a draft.
    async function takeFleetChange() {
      if (applying) {
        pushDue = true;
        return;
      }
      pushDue = false;
      await readNode();
      if (router && routerDraft !== null) {
        const m = await Sky.api('GET', LINK_ROUTE);
        if (m.ok) takeLink(linkView(m.body));
        draw();
        return;
      }
      if (router || link || routerDue) await loadRouter();
      else draw();
    }

    function boot() {
      bindLeave(ui.log, () => !draft.empty());
      ui.apply.addEventListener('click', apply);
      ui.discard.addEventListener('click', discard);
      ui.resetAll.addEventListener('click', resetAll);
      load();
      readStatus();
      // The page reads the status itself only after two periods without a pushed one.
      root.setInterval(async () => {
        if (Date.now() - pushedAt >= 2 * STATUS_PERIOD_MS) await readStatus();
        await pollReadback();
      }, STATUS_PERIOD_MS);
      onFleetChange(takeFleetChange, (body) => {
        pushedAt = Date.now();
        takeStatus(body);
        noteStatus(reads, ++reqSeq);
        stepReadback();
      });
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', boot);
    else boot();
  }

  // The configuration page: the Cameras area, then the shown camera; every change waits for Apply.
  function configPage() {
    const ui = {};
    // The page view: the camera files with every change waiting for Apply.
    let params = null;
    // The camera files in force, as the page last read them.
    let loaded = {};
    let schema = null;
    let selected = '';
    let errors = [];
    let serverErrors = [];
    // Values the page refused, by data path: {message, raw}. Apply waits until it is empty.
    let clientErrs = {};
    // Changes outside the camera file blocks: names, keys written through the camera, gateways and search keys.
    const draft = draftStore();
    // Cameras the bridge names as pending a restart to run their written block.
    let waiting = [];
    let applying = false;
    // Parts of the shown camera that follow the bridge status: the camera-written rows and the MAVLink switch.
    let liveParts = [];
    // The refusal of each camera-written field of an apply, by data path.
    const camMarks = {};
    // The topic and service names fold of each camera, open or closed, kept across redraws of the page.
    const namesOpen = {};
    let fieldSeq = 0;
    let log = () => undefined;
    let presets = [];
    let status = { node: {}, cameras: [] };
    let found = [];
    let search = null;
    // The defaults state of each camera file, from GET /api/config.
    let defaults = {};
    // The Add camera setup of a camera on a held or factory address while it runs; null otherwise.
    let onboard = null;
    // A pushed camera change deferred while a field has the focus.
    let fleetDue = false;
    // The pushed camera changes deferred with it, for the renames they name.
    const fleetEvents = [];
    // Stream frame rates each camera reports through its settings, by camera.
    const cameraFps = {};
    // The last library reply of each calibration stream, by camera/stream; a redraw shows it until the next read.
    const calLibrary = {};
    const picks = new Set();
    // The card whose Apply request runs: a camera name, or search for the Camera search card.
    let applyingCard = '';
    // The line of each card's last Apply that did not run whole, shown under the card head.
    const applyLines = {};
    const noteLines = (card) => (applyLines[card] ? [{ key: 'apply', bad: true, text: applyLines[card] }] : []);
    // The readback of each card after its Apply, and the reads it runs on, each with its request number.
    const rb = readbackStore();
    const reads = { seq: {}, files: null, pending: [], node: null };
    let reqSeq = 0;
    let polling = false;
    // The head buttons of the shown camera card.
    let cardUi = null;
    const SEARCH = 'search';
    const MAVLINK_SWITCH = switchKey('mavlink');
    // The router install the shown camera was drawn with; a status that differs redraws it.
    let drawnNoRouter = false;
    // Until the first status the router state is unknown and counts as absent.
    let statusSeen = false;

    function noRouter() {
      return !statusSeen || routerMissing(status.node);
    }

    const cams = () => cameraNames(params || {});
    const shownPath = (p) => displayPath(p, cams(), schema, params);

    function count(n) {
      return n + (n === 1 ? ' refused value' : ' refused values');
    }

    function them(n) {
      return n === 1 ? 'it' : 'them';
    }

    function entryOf(profile) {
      return (schema && schema.profiles[profile]) || null;
    }

    // A model offering a choice of links: transport and port pairs in one drop-down.
    function linkChoiceOf(entry) {
      return !!entry && Array.isArray(entry.link_choices) && entry.link_choices.length > 1;
    }

    function titleOf(name) {
      const block = isObj(params && params[name]) ? params[name] : {};
      const entry = entryOf(block.profile);
      return cameraTitle(name, entry ? entry.model : '', block.profile);
    }

    function pageHelp(id) {
      return schema && typeof schema.help[id] === 'string' ? schema.help[id] : '';
    }

    function pageLabel(id, fallback) {
      return schema && typeof schema.labels[id] === 'string' && schema.labels[id] ? schema.labels[id] : fallback;
    }

    function pageExample(id) {
      return schema && typeof schema.examples[id] === 'string' ? schema.examples[id] : '';
    }

    // The last number of an address the bridge writes by default for a page input; null where none is served.
    function pageHost(id) {
      return schema && schema.hosts && has(schema.hosts, id) ? schema.hosts[id] : null;
    }

    // Hover help of the static page controls and their label text, from the schema's page help by control id.
    function applyPageHelp() {
      if (!schema) return;
      Object.keys(schema.help).forEach((id) => {
        if (typeof schema.help[id] !== 'string') return;
        [$(id), $(id + '-label')].forEach((n) => { if (n) n.setAttribute('title', schema.help[id]); });
      });
    }

    function camErrors(name) {
      return errors.filter((e) => errorCamera(params || {}, e.path) === name).length;
    }

    function refreshMarks() {
      renderList();
      renderRestart();
      paintDraft();
    }

    // The leaf changes of a camera's block in the page view over its file in force.
    function blockChanges(cam) {
      return isObj(params && params[cam]) ? blockWrites(isObj(loaded[cam]) ? loaded[cam] : {}, params[cam]) : [];
    }

    // Block changes, topic and service names as one mapping, then the draft changes, each with its base.
    function camEntries(cam) {
      const out = [];
      let names = false;
      blockChanges(cam).forEach((w) => {
        if (w.path === 'ros.names' || w.path.indexOf('ros.names.') === 0) {
          names = true;
          return;
        }
        const was = getPath(loaded[cam], w.path);
        out.push({ scope: 'camera', camera: cam, path: w.path, value: w.value, base: was === undefined ? null : was });
      });
      if (names) {
        const now = getPath(params[cam], ['ros', 'names']);
        const was = getPath(loaded[cam], ['ros', 'names']);
        out.push({ scope: 'camera', camera: cam, path: 'ros.names', value: isObj(now) ? clone(now) : {},
          base: isObj(was) ? clone(was) : null });
      }
      return out.concat(draft.entries().filter((e) => e.scope === 'camera' && e.camera === cam));
    }

    function hasDraft() {
      return !draft.empty() || cams().some((cam) => blockChanges(cam).length > 0);
    }

    function camWaits(name) {
      return blockChanges(name).length > 0 || draft.entries().some((e) => e.scope === 'camera' && e.camera === name);
    }

    // The changes of one card: the Camera search keys, or every change of one camera.
    function cardEntries(card) {
      return card === SEARCH ? draft.entries().filter((e) => e.scope === 'node') : camEntries(card);
    }

    // A card is greyed from its Apply until every applied setting reads back.
    function cardBusy(card) {
      return (applying && applyingCard === card) || rb.busy(card);
    }

    // The values the page refused that hold the Apply of a card back; a refusal of a hidden field holds nothing.
    function cardRefusals(card) {
      if (card === SEARCH) return search.refusals();
      return Object.keys(clientErrs).filter((k) => k.indexOf(card + '.') === 0 && !gateOf(card, k.slice(card.length + 1)))
        .length;
    }

    // The data paths of the changes waiting.
    function changedPaths() {
      const out = [];
      const offs = (b) => {
        const v = getPath(b, ['ros', 'off']);
        return Array.isArray(v) ? v.map(String) : [];
      };
      cams().forEach((cam) => blockChanges(cam).forEach((w) => {
        if (w.path !== 'ros.off') {
          out.push(cam + '.' + w.path);
          return;
        }
        // Each name switched on or off is a change of its own row.
        const now = offs(params[cam]);
        const was = offs(loaded[cam]);
        now.concat(was).filter((k) => (now.indexOf(k) >= 0) !== (was.indexOf(k) >= 0))
          .forEach((k) => out.push(cam + '.ros.off.' + k));
      }));
      draft.entries().forEach((e) => out.push(e.scope === 'camera' ? e.camera + '.' + e.path : e.path));
      return out;
    }

    // A field with a change waiting carries the class changed, a mark without words.
    function paintDraft() {
      const paths = changedPaths();
      const marked = new Set();
      ui.cameras.querySelectorAll('[data-path]').forEach((n) => {
        const f = n.closest('div.field');
        if (f && paths.some((p) => matches(n.getAttribute('data-path'), p))) marked.add(f);
      });
      ui.cameras.querySelectorAll('div.field:not(.names-group)').forEach((f) => f.classList.toggle('changed', marked.has(f)));
    }

    // An earlier apply's refusal leaves with the change it named, and when the field at dp changes again.
    function markDirty(dp) {
      const paths = changedPaths();
      const kept = serverErrors.filter((e) => paths.some((p) => matches(p, e.path)) && !(dp && matches(dp, e.path)));
      if (kept.length === serverErrors.length) {
        refreshMarks();
        return;
      }
      serverErrors = kept;
      syncErrors();
    }

    // The bridge compares each running camera with its written block; a reply without the list leaves it unchanged.
    function takeWaiting(reply) {
      const list = reply && Array.isArray(reply.restart_pending) ? reply.restart_pending : null;
      if (list) waiting = list.filter((n) => typeof n === 'string' && n);
    }

    // The bar shows Apply and Discard changes at all times, and Restart <camera> to apply while a camera waits.
    function renderRestart() {
      const names = waiting.slice();
      ui.restart.textContent = names.length ? 'Restart ' + listText(names.map(titleOf)) + ' to apply' : 'Restart to apply';
      ui.restart.classList.toggle('hidden', !names.length);
      paintBar(null, ui.discard, hasDraft(), pageRefusals(), applying);
      paintCards();
    }

    // Apply counts only the changes the card sends, never a hidden field's.
    function paintHead(card, apply, discard, resetAll) {
      const all = cardEntries(card);
      const busy = applying || cardBusy(card);
      const refused = cardRefusals(card);
      paintBar(apply, null, splitHidden(card, all).send.length > 0, refused, busy);
      paintBar(null, discard, all.length > 0, refused, busy);
      resetAll.disabled = busy;
    }

    function paintCards() {
      paintHead(SEARCH, ui.applySearch, ui.discardSearch, ui.resetAllSearch);
      paintReadback(ui.searchReadback, noteLines(SEARCH).concat(rb.lines(SEARCH)));
      greyCard(ui.searchSection, ui.searchBody, cardBusy(SEARCH));
      if (!cardUi || cardUi.name !== selected) return;
      paintHead(selected, cardUi.apply, cardUi.discard, cardUi.resetAll);
      paintReadback(cardUi.lines, noteLines(selected).concat(rb.lines(selected)));
      greyCard(cardUi.node, cardUi.node, cardBusy(selected));
    }

    function matches(dp, ep) {
      return dp === ep || dp.indexOf(ep + '.') === 0 || ep.indexOf(dp + '.') === 0;
    }

    // Opening for an error fires the toggle that remembers the open state; the once listener restores it.
    function openForError(d) {
      if (d.open) return;
      const key = 'open.config.' + d.getAttribute('data-section');
      d.open = true;
      d.addEventListener('toggle', () => SkyUI.save(key, false), { once: true });
    }

    // A refusal named by a camera alone marks every field of the camera, but its reason shows only in the panel.
    function fieldReason(e) {
      return !!e.path && cams().indexOf(e.path) < 0;
    }

    // The reasons of the refused values at data path dp, for the state line of its field; '' while none.
    function fieldError(dp) {
      return errors.filter((e) => fieldReason(e) && matches(dp, e.path)).map((e) => e.message)
        .filter((m, i, all) => all.indexOf(m) === i).join('  ');
    }

    // Each refused value marked on its field, with its reason in the field's state line.
    function applyErrors() {
      document.querySelectorAll('.field-error').forEach((n) => n.classList.remove('field-error'));
      document.querySelectorAll('.has-error').forEach((n) => n.classList.remove('has-error'));
      ui.cameras.querySelectorAll('.setting-state[data-error]').forEach((s) => {
        const f = s.closest('div.field');
        if (f) f.classList.remove('refused');
        if (s.getAttribute('data-error') === 'own') s.remove();
        else {
          s.textContent = '';
          s.removeAttribute('data-error');
        }
      });
      const fields = document.querySelectorAll('[data-path]');
      const reasons = new Map();
      errors.forEach((e) => {
        if (!e.path) return;
        fields.forEach((n) => {
          if (!matches(n.getAttribute('data-path'), e.path)) return;
          n.classList.add('field-error');
          const f = n.closest('div.field');
          if (f) f.classList.add('has-error');
          if (f && fieldReason(e) && ui.cameras.contains(f)) {
            const list = reasons.get(f) || [];
            if (list.indexOf(e.message) < 0) list.push(e.message);
            reasons.set(f, list);
          }
          const d = n.closest('details.section');
          if (d) {
            d.classList.add('has-error');
            openForError(d);
          }
        });
      });
      reasons.forEach((list, f) => {
        const body = Array.from(f.children).find((c) => c.classList.contains('field-body')) || f;
        let s = Array.from(body.children).find((c) => c.classList.contains('setting-state'));
        if (!s) {
          s = el('span', { class: 'setting-state', 'aria-live': 'polite', 'data-error': 'own' });
          body.appendChild(s);
        } else if (!s.hasAttribute('data-error')) s.setAttribute('data-error', '1');
        s.textContent = list.join('  ');
        f.classList.add('refused');
      });
    }

    function clientCount() {
      return Object.keys(clientErrs).length;
    }

    // The values the page refused that hold Apply back: in the camera card and in the Camera search keys.
    function pageRefusals() {
      return clientCount() + search.refusals();
    }

    function syncErrors() {
      errors = serverErrors.concat(Object.keys(clientErrs).map((k) => ({ path: k, message: clientErrs[k].message })));
      ui.errors.textContent = '';
      ui.errorsPanel.classList.toggle('hidden', !errors.length);
      errors.forEach((e) => {
        const cam = errorCamera(params || {}, e.path);
        ui.errors.appendChild(el('li', {
          text: (e.path ? shownPath(e.path) + '  ' : '') + e.message,
          class: cam ? 'link' : '',
          onclick: cam ? () => select(cam) : null,
        }));
      });
      refreshMarks();
      applyErrors();
    }

    function refuse(nodes, key, message, raw) {
      nodes.forEach((n) => n.classList.add('invalid'));
      clientErrs[key] = { message: message, raw: raw };
      syncErrors();
    }

    // The last refusal cleared: Apply takes the changes again.
    function accept(nodes, key) {
      nodes.forEach((n) => n.classList.remove('invalid'));
      if (!(key in clientErrs)) return;
      delete clientErrs[key];
      syncErrors();
    }

    function dropClient(prefix) {
      Object.keys(clientErrs).forEach((k) => { if (k.indexOf(prefix) === 0) delete clientErrs[k]; });
    }

    function liveNodes(key) {
      const all = (sel, attr) => Array.from(document.querySelectorAll(sel)).filter((n) => n.getAttribute(attr) === key);
      return all('[data-path]', 'data-path').concat(all('[data-list]', 'data-list'));
    }

    // After a redraw a refused field shows its refused text again; a refusal whose field is gone is dropped.
    function sweepClient() {
      let dropped = false;
      Object.keys(clientErrs).forEach((k) => {
        const cam = errorCamera(params || {}, k);
        if (cam && cam !== selected) return;
        const nodes = liveNodes(k);
        if (!nodes.length) {
          delete clientErrs[k];
          dropped = true;
          return;
        }
        nodes.forEach((n) => {
          if (n.tagName !== 'INPUT' || typeof clientErrs[k].raw !== 'string') return;
          n.value = clientErrs[k].raw;
          n.classList.add('invalid');
        });
      });
      if (dropped) syncErrors();
    }

    function showErrors(list) {
      serverErrors = list;
      syncErrors();
      const named = list.map((e) => errorCamera(params || {}, e.path)).filter((n) => n);
      if (named.length && named.indexOf(selected) < 0) select(named[0]);
    }

    function newId() {
      fieldSeq += 1;
      return 'f-' + fieldSeq;
    }

    function invalid(n, dp, r) {
      const key = n.getAttribute('data-path') || dp;
      if (r.ok) accept([n], key);
      else refuse([n], key, r.error, n.value);
      return !r.ok;
    }

    function cameraOf(block) {
      return cams().find((n) => params[n] === block) || '';
    }

    // The prefill template of a key: the served one; Namespace takes the schema's ROS namespace where none is served.
    function prefillOf(spec) {
      if (typeof spec.prefill === 'string' && spec.prefill) return spec.prefill;
      return spec.path === 'ros.namespace' && schema && schema.rosNamespace ? schema.rosNamespace : '';
    }

    // The stream a stream key path names; '' for any other key.
    function streamOf(path) {
      const m = STREAM_PATH_RE.exec(String(path));
      return m ? m[1] : '';
    }

    function blockDefault(spec, block, cam) {
      const pre = prefillOf(spec);
      const own = cam || cameraOf(block);
      if (pre && own) {
        const v = prefillText(pre, own, streamOf(spec.path));
        return { value: v, text: 'default: ' + v };
      }
      const entry = entryOf(block.profile);
      return keyDefault(spec, block.profile, entry ? entry.model : '');
    }

    // The value the block sets; an empty prefilled value means its prefill.
    function ownValue(spec, block) {
      const v = getPath(block, spec.path);
      return prefillOf(spec) && (v === '' || v === null) ? undefined : v;
    }

    // A value back at the one in force leaves the draft; a prefill over the file's own value is null to follow renames.
    function settled(spec, cam, path, v) {
      const inForce = cam && isObj(loaded[cam]) ? getPath(loaded[cam], path) : undefined;
      const pre = prefillOf(spec);
      if (pre && cam && v === prefillText(pre, cam, streamOf(path))) {
        return inForce === undefined || inForce === null || inForce === '' ? inForce : null;
      }
      let shown = inForce;
      if (inForce === undefined && cam) {
        const d = blockDefault(spec, params[cam]);
        shown = d ? d.value : undefined;
      }
      return JSON.stringify(v) === JSON.stringify(shown) ? inForce : v;
    }

    // One field: the heading with the served hover help beside the control showing the value in effect.
    function keyRow(spec, dp, block, onSet, opts) {
      const o = opts || {};
      const row = el('div', { class: 'field' });
      const d = blockDefault(spec, block);
      const own = ownValue(spec, block);
      const value = branchSwitch(spec.path) ? switchValue(block, spec.path) : own;
      const c = control(spec, dp, value !== undefined ? value : (d ? d.value : undefined), block.profile, onSet);
      c.id = c.id || newId();
      row.appendChild(el('label', { for: c.id, text: specLabel(spec), title: helpText(spec) || null }));
      row.appendChild(fieldBody([c, o.note || null]));
      return row;
    }

    function listControl(spec, dp, value, onSet) {
      const items = Array.isArray(value) ? value.slice() : [];
      const numericDefault = Array.isArray(spec.default) && spec.default.length > 0 && spec.default.every(finite);
      const numeric = spec.item === 'float' || spec.item === 'int' || numericDefault;
      const length = Number(spec.length) || 0;
      const box = el('div', { class: 'list-editor', 'data-list': dp });
      const label = specLabel(spec);
      // A vector field shows the part of the served example at its own place.
      const parts = exampleOf(spec).split(/\s*,\s*/);
      const entry = (attrs, i) => {
        const n = el('input', Object.assign({ type: 'text' }, attrs));
        typed(n, { type: numeric ? 'float' : 'str', range: spec.range,
          example: length && parts.length === length && i !== undefined ? parts[i] : spec.example });
        return n;
      };
      if (numeric && length) {
        const vec = Array.isArray(value) && value.length === length ? value.slice()
          : (numericDefault && spec.default.length === length ? spec.default.slice() : new Array(length).fill(0));
        const row = el('div', { class: 'item vector' });
        vec.forEach((v, i) => {
          const n = entry({ value: String(v), 'data-path': dp + '.' + i, 'aria-label': label + ' ' + (i + 1) }, i);
          n.addEventListener('change', () => {
            const r = parseValue({ type: 'float' }, n.value);
            if (invalid(n, dp, r.value === undefined ? { ok: false, error: 'empty value' } : r)) return;
            vec[i] = r.value;
            onSet(vec.slice());
          });
          row.appendChild(n);
        });
        box.appendChild(row);
        return box;
      }
      const parse = (raw) => (numeric ? parseValue({ type: 'float' }, raw) : { ok: true, value: raw.trim() });
      const redraw = () => {
        box.textContent = '';
        items.forEach((v, i) => {
          const n = entry({ value: String(v), 'data-path': dp + '.' + i, 'aria-label': label + ' ' + (i + 1) });
          n.addEventListener('change', () => {
            const r = parse(n.value);
            if (invalid(n, dp, r) || r.value === undefined || r.value === '') return;
            items[i] = r.value;
            onSet(items.slice());
          });
          box.appendChild(el('div', { class: 'item' }, [n, el('button', {
            type: 'button', text: 'Remove', 'aria-label': 'Remove ' + v + ' from ' + label,
            onclick: () => {
              items.splice(i, 1);
              dropClient(dp + '.');
              onSet(items.slice());
              redraw();
              sweepClient();
            },
          })]));
        });
        const add = entry({ 'aria-label': 'New entry of ' + label });
        box.appendChild(el('div', { class: 'item' }, [add, el('button', {
          type: 'button', text: 'Add', 'aria-label': 'Add to ' + label,
          onclick: () => {
            const r = parse(add.value);
            if (invalid(add, dp, r) || r.value === undefined || r.value === '') return;
            items.push(r.value);
            onSet(items.slice());
            redraw();
            sweepClient();
          },
        })]));
      };
      redraw();
      return box;
    }

    // One control for one key, showing value; onSet(undefined) removes the key so the default applies.
    function control(spec, dp, value, profile, onSet) {
      const t = spec.type;
      if (t === 'bool' && isObj(spec.labels) && has(spec.labels, 'true') && has(spec.labels, 'false')) {
        return selectControl(spec, dp, ['true', 'false'], known(value) ? String(!!value) : value, (v) => v === 'true', onSet);
      }
      if (t === 'bool') {
        const c = toggleInput(!!value, { 'data-path': dp });
        c.addEventListener('change', () => onSet(c.checked));
        return c;
      }
      const choices = choicesOf(spec, profile);
      if (choices) return selectControl(spec, dp, choices, value, Number, onSet);
      if (spec.path === 'profile') {
        // A camera model choice shows the model name alone.
        const names = spec.allowed && spec.allowed.length ? spec.allowed : Object.keys(schema.profiles).sort();
        const models = {};
        names.forEach((p) => { models[p] = entryOf(p) && entryOf(p).model ? entryOf(p).model : optionName(spec, p); });
        return selectControl(Object.assign({}, spec, { labels: models }), dp, names, value, (v) => v, onSet);
      }
      if (t === 'enum') {
        return selectControl(spec, dp, spec.allowed || [], value, spec.value_type === 'int' ? Number : (v) => v, onSet);
      }
      if (t === 'list') return listControl(spec, dp, value, onSet);
      const n = el('input', { type: 'text', value: known(value) ? (isObj(value) ? JSON.stringify(value) : String(value)) : '', 'data-path': dp });
      typed(n, spec);
      n.addEventListener('change', () => {
        const r = parseValue(spec, n.value);
        if (invalid(n, dp, r)) return;
        onSet(r.value);
      });
      return n;
    }

    // The camera keys that set the namespace or switch on image names.
    const HOLD_PATH_RE = /^(ros\.namespace|video\.streams\.[^.]+\.(raw|compressed|packets))$/;

    // A change of a field in the camera block of the page view; spec settles a value back at the one in force.
    function writer(obj, path, after, spec) {
      return (v0) => {
        const cam = cameraOf(obj);
        const v = spec ? settled(spec, cam, path, v0) : v0;
        if (cam && HOLD_PATH_RE.test(path)) {
          const next = clone(obj);
          if (v === undefined) deletePruned(next, path);
          else setPath(next, path, v);
          const clash = rosClash(cam, next);
          if (clash) {
            refuseClash(cam + '.' + path, clash, path === 'ros.namespace' ? '' : null);
            render();
            return;
          }
        }
        if (v === undefined) deletePruned(obj, path);
        else setPath(obj, path, v);
        markDirty(cam + '.' + path);
        if (after) after(v0);
      };
    }

    function nameField(name) {
      const wait = draft.get('camera', name, 'name');
      const n = el('input', { type: 'text', value: wait ? wait.value : name, 'data-path': name + '.name', 'aria-label': 'Camera name' });
      typed(n, { type: 'str', example: pageExample('name') });
      // The name is a value of the camera file; the page checks the form and the other names, the bridge the rest.
      n.addEventListener('change', () => {
        const to = n.value.trim();
        if (to === name) {
          draft.drop('camera', name, 'name');
          accept([n], name + '.name');
          markDirty(name + '.name');
          return;
        }
        const err = nameError(params, to, name);
        if (err) {
          draft.drop('camera', name, 'name');
          refuse([n], name + '.name', err, n.value);
          return;
        }
        // A new name moves the default namespace, and every name under it, with the camera.
        const clash = rosClash(name, params[name], to);
        if (clash) {
          const now = draft.get('camera', name, 'name');
          n.value = now ? now.value : name;
          accept([n], name + '.name');
          log(shownPath(name + '.name'), { ok: false, message: 'refused - ' + clashText(clash) });
          return;
        }
        draft.set('camera', name, 'name', to, name);
        accept([n], name + '.name');
        markDirty(name + '.name');
      });
      // A rename typed while an apply runs would wait under the name that apply may change.
      const paint = () => { n.disabled = cardBusy(name); };
      paint();
      liveParts.push(paint);
      const id = newId();
      n.id = id;
      return el('div', { class: 'field' }, [
        el('label', { for: id, text: (schema && schema.labels.name) || 'Name', title: pageHelp('name') || null }),
        fieldBody([n]),
      ]);
    }

    // Forward video to: one <host>:<port> per target, stored in the camera file form.
    function sinksEditor(block, name, sname, spec) {
      const box = el('div', { class: 'list-editor' });
      const base = name + '.video.streams.' + sname + '.sinks';
      const label = specLabel(spec);
      const sinks = () => {
        const st = streamEntries(block)[sname];
        return st && Array.isArray(st.sinks) ? st.sinks : [];
      };
      const writable = () => {
        const w = writableStream(block, sname);
        if (!Array.isArray(w.sinks)) w.sinks = [];
        return w.sinks;
      };
      const entry = (attrs) => {
        const n = el('input', Object.assign({ type: 'text' }, attrs));
        typed(n, { type: 'str', example: spec.example });
        return n;
      };
      const redraw = (user) => {
        box.textContent = '';
        sinks().forEach((s, i) => {
          const n = entry({ value: sinkText(s), 'data-path': base + '.' + i, 'aria-label': label + ', target ' + (i + 1) });
          n.addEventListener('change', () => {
            const r = sinkValue(n.value);
            if (!r.ok) {
              refuse([n], base + '.' + i, r.error, n.value);
              return;
            }
            accept([n], base + '.' + i);
            writable()[i] = r.value;
            markDirty();
          });
          box.appendChild(el('div', { class: 'item' }, [n, el('button', {
            type: 'button', text: 'Remove target', 'aria-label': 'Remove target ' + sinkText(s),
            onclick: () => {
              writable().splice(i, 1);
              dropClient(base + '.');
              markDirty();
              redraw(true);
            },
          })]));
        });
        const add = entry({ 'data-path': base, 'aria-label': 'New target of ' + label });
        box.appendChild(el('div', { class: 'item' }, [add, el('button', {
          type: 'button', text: 'Add target',
          onclick: () => {
            if (add.value.trim() === '') {
              accept([add], base);
              return;
            }
            const r = sinkValue(add.value);
            if (!r.ok) {
              refuse([add], base, r.error, add.value);
              return;
            }
            accept([add], base);
            writable().push(r.value);
            markDirty();
            redraw(true);
          },
        })]));
        if (user) {
          sweepClient();
          syncErrors();
        }
      };
      redraw(false);
      return el('div', { class: 'field' }, [el('label', { text: label, title: helpText(spec) || null }), fieldBody([box])]);
    }

    // Files dropped on one zone go to its handler; the rest of the page accepts no drop.
    function dropTarget(zone, onFiles) {
      const hasFiles = (ev) => !!(ev.dataTransfer && Array.from(ev.dataTransfer.types || []).indexOf('Files') >= 0);
      const stop = (ev) => {
        if (ev.preventDefault) ev.preventDefault();
        if (ev.stopPropagation) ev.stopPropagation();
      };
      zone.addEventListener('dragover', (ev) => {
        if (!hasFiles(ev)) return;
        stop(ev);
        if (ev.dataTransfer) ev.dataTransfer.dropEffect = 'copy';
        zone.classList.add('dropping');
      });
      zone.addEventListener('dragleave', () => zone.classList.remove('dropping'));
      zone.addEventListener('drop', (ev) => {
        if (!hasFiles(ev)) return undefined;
        stop(ev);
        zone.classList.remove('dropping');
        const files = Array.from(ev.dataTransfer.files || []);
        return files.length ? onFiles(files) : undefined;
      });
    }

    function statusCam(name) {
      return (status.cameras || []).find((c) => c.name === name) || null;
    }

    // Runs every part of the shown camera that follows the status.
    function paintLive() {
      liveParts.forEach((fn) => fn());
      renderRestart();
    }

    function noteFiles(r, seq) {
      if (seq <= (reads.seq.files || 0)) return;
      const p = paramsOf(clone(configOf(r.body)));
      if (!isObj(p)) return;
      reads.seq.files = seq;
      reads.files = p;
      reads.pending = Array.isArray(r.restart_pending) ? r.restart_pending.map(String) : [];
    }

    // The schema key of a camera key path; a stream key path names its video.streams.<stream> key.
    function schemaKey(path) {
      const st = STREAM_PATH_RE.exec(String(path));
      return specOf(schema, st ? STREAM_SPEC + st[2] : path);
    }

    // The value a camera key takes when null is written: the model's own value, else the schema default.
    function defaultAt(cam, path) {
      const block = isObj(params && params[cam]) ? params[cam] : null;
      const model = isObj(defaults[cam]) && isObj(defaults[cam].block) ? defaults[cam].block : null;
      if (model && getPath(model, path) !== undefined) return getPath(model, path);
      const spec = schemaKey(path);
      if (!spec || !block) return undefined;
      const d = blockDefault(specFor(Object.assign({}, spec, { path: path }), entryOf(block.profile)), block);
      return d ? d.value : undefined;
    }

    // Keys the camera reports, by the status field it reports each in.
    const REPORTED = { ip: 'ip', gateway: 'gateway', 'gimbal.mount': 'mount', 'ai.install_angle_deg': 'install_angle_deg' };

    // Node file, camera report or camera file; a camera whose link drops after Apply, as on a mount change, is awaited.
    function checkOf(cam, e, after, linked) {
      if (e.scope === 'node') return search.check(e, after);
      const block = isObj(params[cam]) ? params[cam] : {};
      const out = { key: cam + '.' + e.path, field: e.path === 'name' ? pageLabel('name', 'Name')
        : fieldName(e.path, schema, block.profile), camera: titleOf(cam), after: after };
      if (e.path === 'name') return Object.assign(out, { need: 'files', test: (R) => cameraNames(R.files).indexOf(cam) >= 0 });
      const field = REPORTED[e.path];
      if (field) {
        return Object.assign(out, { need: 'status', test: () => {
          const now = statusCam(cam);
          if (!now || !now.connected) return linked ? 'away' : 'camera';
          if (e.path === 'gateway' && !known(now.gateway)) return true;
          return stableText(now[field]) === stableText(e.value);
        } });
      }
      return Object.assign(out, { need: 'files', test: (R) => {
        const b = R.files && isObj(R.files[cam]) ? R.files[cam] : null;
        if (!b || R.pending.indexOf(cam) >= 0) return false;
        return readsBack(e.path, e.value, getPath(b, e.path), defaultAt(cam, e.path));
      } });
    }

    // Runs the readback on the reads in hand; a card ungreys once no check of it waits.
    function stepReadback() {
      if (!rb.pending()) return;
      const freed = rb.step(reads, Date.now());
      if (freed.indexOf(SEARCH) >= 0) drawSearch();
      // The shown card is drawn again only when it freed: text typed in a field of another camera stays.
      if (selected && freed.indexOf(selected) >= 0) render();
      else paintCards();
    }

    // While a readback waits, each status period reads again what its checks need.
    async function pollReadback() {
      if (!rb.pending() || polling) return;
      polling = true;
      const needs = rb.needs();
      const seq = ++reqSeq;
      const [fr, nr] = await Promise.all([needs.files ? Sky.api('GET', ROUTES.config) : null,
        needs.node ? Sky.api('GET', ROUTES.node) : null]);
      if (fr && fr.ok) noteFiles(fr, seq);
      if (nr && nr.ok) noteNode(reads, nr.body, seq);
      polling = false;
      stepReadback();
    }

    // The mounts the model in force offers, from the capabilities the status reports, else the camera file's model.
    function mountsOffered(name, block, spec, set) {
      const cam = statusCam(name);
      const entry = cam && isObj(cam.entry) ? cam.entry : entryOf(block.profile);
      const live = cam && isObj(cam.capabilities) && entry ? Sky.cameraCapSet(entry, cam.capabilities) : null;
      return live ? live.mount : mountValues(spec, set);
    }

    // The mount and install angle the camera reports, else the camera file's value, else the model default.
    function writtenInForce(spec, name, block, set) {
      const cam = statusCam(name);
      if (spec.path === 'gimbal.mount' && cam && mountsOffered(name, block, spec, set).indexOf(cam.mount) >= 0) return cam.mount;
      if (spec.path === 'ai.install_angle_deg' && cam && finite(cam.install_angle_deg)) return cam.install_angle_deg;
      const own = getPath(isObj(loaded[name]) ? loaded[name] : block, spec.path);
      if (own !== undefined) return own;
      const d = blockDefault(spec, block);
      return d ? d.value : undefined;
    }

    // The install angle of a model without a Nose mount is written by itself.
    function angleAlone(path, set) {
      return path === 'ai.install_angle_deg' && !!set && !reqHolds('mount:nose', set, null);
    }

    // The install angle the camera reports, null while it reports none.
    function reportedAngle(name) {
      const cam = statusCam(name);
      return cam && finite(cam.install_angle_deg) ? cam.install_angle_deg : null;
    }

    // A key written through the camera drafts over the file's value; a change differs from same where given, else shownNow.
    function draftWritten(name, path, value, shownNow, same) {
      const dp = name + '.' + path;
      delete camMarks[dp];
      if (JSON.stringify(value) === JSON.stringify(same === undefined ? shownNow : same)) draft.drop('camera', name, path);
      else {
        const own = getPath(loaded[name], path);
        draft.set('camera', name, path, value, own === undefined ? null : own, shownNow);
      }
      markDirty(dp);
    }

    // Apply sends the key to the camera, never the file; the field shows the waiting change, else the value in force.
    function cameraKeyRow(spec, name, block, set) {
      const path = spec.path;
      const dp = name + '.' + path;
      const isMount = path === 'gimbal.mount';
      const label = specLabel(spec);
      const values = isMount ? mountValues(spec, set) : null;
      const row = el('div', { class: 'field', 'data-key': path });
      const state = el('span', { class: 'setting-state', 'aria-live': 'polite' });
      const id = newId();
      const inForce = () => writtenInForce(spec, name, block, set);
      const shown = () => {
        const e = draft.get('camera', name, path);
        return e ? e.value : inForce();
      };
      let c = null;
      // The mount toggle's buttons by the mount value each sends.
      const buttons = {};
      const paintToggle = () => {
        const now = shown();
        const offered = mountsOffered(name, block, spec, set);
        Object.keys(buttons).forEach((v) => {
          const b = buttons[v];
          const off = offered.indexOf(v) < 0;
          b.classList.toggle('absent', off);
          b.hidden = off;
          b.classList.toggle('active', v === now);
          b.setAttribute('aria-pressed', v === now ? 'true' : 'false');
          b.disabled = cardBusy(name);
        });
      };
      const paint = () => {
        const err = fieldError(dp);
        row.classList.toggle('refused', has(camMarks, dp) || !!err);
        // The angle shown while the camera reports none is the file's or the default, not the camera's.
        const unreported = path === 'ai.install_angle_deg' && reportedAngle(name) === null;
        state.textContent = err || (isMount ? gimbalWords(statusCam(name)) : (unreported ? 'Not reported' : ''));
        if (isMount) {
          paintToggle();
          return;
        }
        c.disabled = cardBusy(name);
        if (document.activeElement !== c && !clientErrs[dp]) {
          const v = shown();
          c.value = known(v) ? String(v) : '';
        }
      };
      if (isMount) {
        // The mount in force is never sent again: a repeat restarts the gimbal setup.
        const all = (Array.isArray(spec.allowed) ? spec.allowed.map(String) : []).concat(values)
          .filter((v, i, list) => list.indexOf(v) === i);
        c = el('div', { class: 'segmented', role: 'group', id: id, 'data-path': dp, 'aria-labelledby': id + '-label' },
          all.map((v) => {
            const bid = 'mount-' + v;
            buttons[v] = el('button', { type: 'button', id: bid, 'aria-pressed': 'false',
              text: pageLabel(bid, optionName(spec, v)), title: pageHelp(bid) || null, onclick: () => {
                if (v === shown()) return;
                draftWritten(name, path, v, inForce());
                paint();
              } });
            return buttons[v];
          }));
      } else {
        c = el('input', { type: 'text', 'data-path': dp, id: id });
        typed(c, spec);
        c.addEventListener('change', () => {
          const r = parseValue(spec, c.value);
          if (!r.ok || r.value === undefined) {
            draft.drop('camera', name, path);
            refuse([c], dp, r.ok ? 'empty value' : r.error, c.value);
            if (path === 'ip') paintLive();
            return;
          }
          accept([c], dp);
          draftWritten(name, path, r.value, inForce(), angleAlone(path, set) ? reportedAngle(name) : undefined);
          // The gateway shown follows the address drafted.
          if (path === 'ip') paintLive();
          else paint();
        });
      }
      row.appendChild(el('label', { for: isMount ? null : id, id: isMount ? id + '-label' : null, text: label,
        title: helpText(spec) || null }));
      row.appendChild(fieldBody([c, state]));
      paint();
      liveParts.push(paint);
      return row;
    }

    // The gateway of a model that writes it with its address is written through the camera at Apply.
    function gatewayRow(name, block) {
      const id = 'gateway';
      const dp = name + '.gateway';
      const row = el('div', { class: 'field', 'data-key': 'gateway' });
      const n = el('input', { type: 'text', id: id, 'data-path': dp });
      typed(n, { type: 'ip', example: pageExample('gateway') });
      const ipOf = () => {
        const d = draft.get('camera', name, 'ip');
        if (d && known(d.value)) return String(d.value);
        const cam = statusCam(name);
        return (cam && cam.ip) || block.ip || '';
      };
      const inForce = () => {
        const cam = statusCam(name);
        return cam && cam.gateway ? String(cam.gateway) : '';
      };
      // The camera's gateway, else the bridge's default: the address drafted or in force with the served last number.
      const shownNow = () => {
        const host = pageHost('gateway');
        const m = /^(\d{1,3}\.\d{1,3}\.\d{1,3})\.\d{1,3}$/.exec(String(ipOf()).trim());
        return inForce() || (host !== null && m ? m[1] + '.' + host : '');
      };
      const paint = () => {
        row.classList.toggle('refused', has(camMarks, dp) || !!fieldError(dp));
        n.disabled = cardBusy(name);
        const e = draft.get('camera', name, 'gateway');
        if (document.activeElement !== n && !clientErrs[dp]) n.value = e ? e.value : shownNow();
      };
      n.addEventListener('change', () => {
        const typedText = n.value.trim();
        const req = Sky.networkRequest(ipOf(), typedText);
        if (typedText && req.error) {
          draft.drop('camera', name, 'gateway');
          refuse([n], dp, req.error, n.value);
          return;
        }
        accept([n], dp);
        // An empty Gateway keeps the camera's own; the default shown is a change while the camera reports none.
        draftWritten(name, 'gateway', typedText || inForce(), inForce());
        paint();
      });
      row.appendChild(el('label', { for: id, text: pageLabel('gateway', 'Gateway'), title: pageHelp('gateway') || null }));
      row.appendChild(fieldBody([n]));
      paint();
      liveParts.push(paint);
      return row;
    }

    // One drop-down of the links a model offers, each a link kind and its port.
    function linkRow(name, block, entry) {
      const tSpec = specFor(specOf(schema, 'transport'), entry);
      const pSpec = specFor(specOf(schema, 'port'), entry) || {};
      const choices = entry.link_choices.filter(isObj).map((x) => ({ kind: String(x.kind || x.transport), port: Number(x.port) }));
      const valueOf = (x) => x.kind + ':' + x.port;
      const pick = (k) => {
        const v = getPath(block, k);
        if (v !== undefined) return v;
        const d = blockDefault(k === 'port' ? pSpec : tSpec, block);
        return d ? d.value : undefined;
      };
      const current = pick('transport') + ':' + pick('port');
      const s = el('select', { 'data-path': name + '.transport', id: newId() },
        choices.map((x) => el('option', { value: valueOf(x), text: optionName(tSpec, x.kind) + ' ' + x.port })));
      s.value = current;
      s.addEventListener('change', () => {
        const hit = choices.find((x) => valueOf(x) === s.value);
        if (!hit) return;
        block.transport = settled(tSpec, name, 'transport', hit.kind);
        block.port = settled(pSpec, name, 'port', hit.port);
        ['transport', 'port'].forEach((k) => { if (block[k] === undefined) delete block[k]; });
        markDirty(name + '.transport');
      });
      return el('div', { class: 'field' }, [
        el('label', { for: s.id, text: specLabel(tSpec), title: helpText(tSpec) || null }), fieldBody([s])]);
    }

    function branchSwitch(path) {
      return !!schema && schema.sections.some((s) => s.switch === path);
    }

    // As the bridge reads a switch: a bool, number or switch word; else ROS and MAVLink on only when absent or blank, others their default.
    function switchValue(block, path) {
      const v = getPath(block, path);
      if (typeof v === 'boolean') return v;
      if (typeof v === 'number') return v !== 0;
      const word = typeof v === 'string' ? v.trim().toLowerCase() : '';
      if (SWITCH_WORDS.has(word)) return SWITCH_WORDS.get(word);
      if (branchSwitch(path)) return v === undefined || v === null || (typeof v === 'string' && word === '');
      const spec = schemaKey(path);
      return !spec || spec.default !== false;
    }

    // MAVLink reads off without mavlink-router: the keys it governs are hidden and their changes stay unsent.
    function switchOn(block, path) {
      return !(path === MAVLINK_SWITCH && noRouter()) && switchValue(block, path);
    }

    function switchLabel(key) {
      const spec = schemaKey(key);
      return spec ? specLabel(spec, true) : bareWords(key);
    }

    // Labels of the switches hiding the key, in force or as a waiting change; '' while it shows.
    function gateOf(cam, path) {
      const block = isObj(params && params[cam]) ? params[cam] : null;
      if (!block || !schema) return '';
      const p = String(path);
      const named = /^ros\.(names|off)\.(.+)$/.exec(p);
      if (named) return gateOf(cam, 'ros.' + named[1]) || (named[1] === 'names' ? nameGate(cam, named[2]) : '');
      const st = STREAM_PATH_RE.exec(p);
      const tpl = st ? STREAM_SPEC + st[2] : p.replace(/\.[0-9]+$/, '');
      const sec = schema.sections.find((x) => x.keys.some((k) => k.path === tpl));
      if (!sec) return '';
      const spec = specFor(sec.keys.find((k) => k.path === tpl), entryOf(block.profile));
      const on = (k) => switchOn(block, st ? k.split('<stream>').join(st[1]) : k);
      if (sec.switch && sec.switch !== tpl && !on(sec.switch)) return switchLabel(sec.switch);
      const set = capsOf(schema, block.profile);
      if (reqHolds(spec.requires, set, on)) return '';
      const off = [];
      String(spec.requires || '').trim().split(/\s+/).filter(Boolean).forEach((tok) => {
        const alts = tok.split('|');
        if (reqHolds(tok, set, on)) return;
        alts.filter((a) => a.indexOf('on:') === 0).forEach((a) => {
          const label = switchLabel(switchKey(a.slice(3)));
          if (off.indexOf(label) < 0) off.push(label);
        });
      });
      return listText(off);
    }

    // The switch that hides one name of a camera's ROS names: its own switch, or the stream switch of an image name.
    function nameGate(cam, key) {
      const names = rosNamesOf(params[cam], cam);
      const s = names.streamOfKey(key);
      if (!s) return names.isOff(key) ? key : '';
      const row = names.streamList(s).find((x) => x.name === key.slice(s.length + 1));
      return row ? names.rowGate(s, row) : '';
    }

    // The switches that hide the on switch of one name: Raw and Compressed images off hide the camera_info switch.
    function offGate(cam, key) {
      const names = rosNamesOf(params[cam], cam);
      const s = names.streamOfKey(key);
      const row = s ? names.streamList(s).find((x) => x.name === key.slice(s.length + 1)) : null;
      return row ? names.decodeGate(s, row) : '';
    }

    // The Names switched off of a change, sorted without repeats.
    const offNames = (v) => (Array.isArray(v) ? Array.from(new Set(v.map(String))).sort() : []);

    // Hidden changes drop, a hidden name keeping its mapping value in force; a hidden key reset to default is sent.
    function splitHidden(card, entries) {
      const out = { send: [], hidden: [] };
      if (card === SEARCH) {
        out.send = entries.slice();
        return out;
      }
      const atDefault = (e) => e.value === null ||
        stableText(storedForm(e.path, e.value)) === stableText(storedForm(e.path, defaultAt(card, e.path)));
      entries.forEach((e) => {
        const gate = atDefault(e) ? '' : gateOf(card, e.path);
        if (gate) {
          out.hidden.push({ entry: e, path: e.path, gate: gate });
          return;
        }
        if (e.path === 'ros.off') {
          // A hidden on switch keeps its value in force, apart from one set back to its default.
          const was = offNames(getPath(loaded[card], ['ros', 'off']));
          const now = offNames(e.value);
          const dflt = offNames(defaultAt(card, 'ros.off'));
          const value = [];
          let hid = false;
          now.concat(was).filter((k, i, all) => all.indexOf(k) === i).forEach((k) => {
            const off = now.indexOf(k) >= 0;
            const g = off !== (was.indexOf(k) >= 0) && off !== (dflt.indexOf(k) >= 0) ? offGate(card, k) : '';
            if (g) {
              hid = true;
              out.hidden.push({ entry: e, path: 'ros.off.' + k, off: k, gate: g });
            }
            if (g ? was.indexOf(k) >= 0 : off) value.push(k);
          });
          value.sort();
          if (!hid) out.send.push(e);
          else if (stableText(value) !== stableText(was)) out.send.push(Object.assign({}, e, { value: value }));
          return;
        }
        if (e.path !== 'ros.names') {
          out.send.push(e);
          return;
        }
        const w = getPath(loaded[card], ['ros', 'names']);
        const was = isObj(w) ? w : {};
        const now = isObj(e.value) ? e.value : {};
        const value = clone(now);
        Object.keys(Object.assign({}, was, now)).forEach((k) => {
          if (now[k] === was[k] || !has(now, k)) return;
          const g = nameGate(card, k);
          if (!g) return;
          out.hidden.push({ entry: e, path: 'ros.names.' + k, name: k, gate: g });
          if (has(was, k)) value[k] = was[k];
          else delete value[k];
        });
        if (stableText(storedForm('ros.names', value)) !== stableText(storedForm('ros.names', was))) {
          out.send.push(Object.assign({}, e, { value: value }));
        }
      });
      return out;
    }

    // A change of a hidden field leaves the page view.
    function dropHidden(card, hidden) {
      hidden.forEach((h) => {
        if (h.name) {
          const m = getPath(params[card], ['ros', 'names']);
          const w = getPath(loaded[card], ['ros', 'names']);
          if (isObj(m)) {
            if (isObj(w) && has(w, h.name)) m[h.name] = w[h.name];
            else delete m[h.name];
            if (!Object.keys(m).length && !isObj(w)) deletePruned(params[card], ['ros', 'names']);
          }
        } else if (h.off) {
          const w = getPath(loaded[card], ['ros', 'off']);
          const next = offNames(getPath(params[card], ['ros', 'off'])).filter((k) => k !== h.off);
          if (offNames(w).indexOf(h.off) >= 0) next.push(h.off);
          next.sort();
          if (w === undefined && !next.length) deletePruned(params[card], ['ros', 'off']);
          else setPath(params[card], ['ros', 'off'], next);
        } else dropEntry(h.entry);
      });
    }

    // Name in effect, default and switch per name; stream names follow their base, compressed images the raw ones.
    function rosNamesOf(block, name) {
      const entry = entryOf(block.profile);
      const list = entry && Array.isArray(entry.ros_names)
        ? entry.ros_names.filter((x) => isObj(x) && typeof x.name === 'string' && x.name) : [];
      const streamList = (s) => {
        const x = list.find((y) => y.kind === 'stream' && y.name === s);
        const rows = x && Array.isArray(x.names) ? x.names.filter((n) => isObj(n) && typeof n.name === 'string' && n.name) : [];
        return rows.length ? rows : null;
      };
      const mapping = () => {
        const m = getPath(block, ['ros', 'names']);
        return isObj(m) ? m : {};
      };
      const own = (k) => {
        const v = mapping()[k];
        return typeof v === 'string' ? v : '';
      };
      const streamOfKey = (k) => {
        const at = k.indexOf('/');
        const s = at > 0 ? k.slice(0, at) : '';
        return s && streamList(s) ? s : '';
      };
      function defaultOf(k) {
        const s = streamOfKey(k);
        if (!s) return k;
        const rel = k.slice(s.length + 1);
        if (rel === 'image_raw/compressed') return inEffect(s + '/image_raw') + '/compressed';
        if (rel === 'camera_info') {
          // camera_info sits beside its image topic, as image transport camera subscribers look for it.
          const image = inEffect(s + '/image_raw');
          const at = image.lastIndexOf('/');
          return at < 0 ? 'camera_info' : image.slice(0, at) + '/camera_info';
        }
        return inEffect(s) + '/' + rel;
      }
      function inEffect(k) {
        return own(k) || defaultOf(k);
      }
      const namespace = () => {
        const nsSpec = specOf(schema, 'ros.namespace') || { path: 'ros.namespace' };
        const v = ownValue(nsSpec, block);
        const d = blockDefault(nsSpec, block, name);
        return String(v !== undefined ? v : (d ? d.value : '')).replace(/\/+$/, '');
      };
      const resolve = (n) => (n.charAt(0) === '/' ? n : namespace() + '/' + n);
      const keys = () => {
        const out = [];
        list.forEach((x) => {
          out.push(x.name);
          (x.kind === 'stream' ? streamList(x.name) || [] : []).forEach((n) => out.push(x.name + '/' + n.name));
        });
        return out;
      };
      const offList = () => {
        const v = getPath(block, ['ros', 'off']);
        return Array.isArray(v) ? v.map(String) : [];
      };
      const isOff = (k) => offList().indexOf(k) >= 0;
      // The switch labels that hide camera_info, which publishes only with Raw or Compressed images on; '' for others.
      const decodeGate = (s, row) => {
        if (row.switch !== '' && row.name !== 'camera_info') return '';
        const on = (sw) => switchValue(block, 'video.streams.' + s + '.' + sw);
        return on('raw') || on('compressed') ? '' : listText([switchLabel(STREAM_SPEC + 'raw'),
          switchLabel(STREAM_SPEC + 'compressed')]);
      };
      // The switch labels that hide an image name, or the name itself while its own switch is off.
      const rowGate = (s, row) => {
        const decoded = decodeGate(s, row);
        if (decoded || row.switch === '') return decoded;
        if (row.switch === 'off') return isOff(s + '/' + row.name) ? s + '/' + row.name : '';
        return switchValue(block, 'video.streams.' + s + '.' + row.switch) ? '' : switchLabel(STREAM_SPEC + row.switch);
      };
      // The full name of each name the camera serves, switched on or off; a stream's names keyed <stream>/<name>.
      const fullNames = () => {
        const full = {};
        list.forEach((x) => {
          if (x.kind !== 'stream') full[x.name] = resolve(inEffect(x.name));
          else {
            (streamList(x.name) || []).forEach((r) => {
              const k = x.name + '/' + r.name;
              full[k] = resolve(inEffect(k));
            });
          }
        });
        return full;
      };
      // Names no other camera may take: the namespace with all under it, each full name on or off; null when none.
      const hold = () => {
        const ns = getPath(block, ['ros', 'namespace']);
        // A namespace or name that is no ROS name is refused at Apply on its own.
        if (typeof ns === 'string' && ns && !ROS_NAMESPACE_RE.test(ns)) return null;
        if (Object.keys(mapping()).map(own).some((v) => v && rosNameError(v)) || !namespace()) return null;
        const active = list.some((x) => (x.kind !== 'stream' ? x.switch !== 'off' || !isOff(x.name)
          : (streamList(x.name) || []).some((r) => !rowGate(x.name, r))));
        return active ? { namespace: namespace(), full: fullNames() } : null;
      };

      function setName(key, n) {
        const dp = name + '.ros.names.' + key;
        const v = n.value.trim();
        const d = defaultOf(key);
        if (v && v !== d) {
          const err = rosNameError(v);
          if (err) {
            refuse([n], dp, err, n.value);
            return;
          }
          const other = keys().find((y) => y !== key && resolve(inEffect(y)) === resolve(v));
          if (other) {
            refuse([n], dp, v + ' is the name of ' + other, n.value);
            return;
          }
        }
        const next = clone(mapping());
        // A stream name typed as its key names the key under the namespace, apart from a renamed stream base.
        if (!v || v === d) delete next[key];
        else next[key] = v === key && d !== key ? resolve(v) : v;
        const after = clone(block);
        setPath(after, ['ros', 'names'], next);
        // The names that follow the renamed one move with it, as camera_info follows its image topic.
        const was = fullNames();
        const moved = rosNamesOf(after, name).fullNames();
        const twin = Object.keys(moved).filter((k) => moved[k] !== was[k]).map((k) => [k, Object.keys(moved)
          .find((y) => y !== k && moved[y] === moved[k] && was[y] !== was[k])]).find((p) => p[1]);
        if (twin) {
          refuse([n], dp, twin[0] + ' name ' + moved[twin[0]] + ' is the name of ' + twin[1], n.value);
          return;
        }
        accept([n], dp);
        const clash = rosClash(name, after);
        if (clash) {
          n.value = inEffect(key);
          refuseClash(dp, clash, key);
          return;
        }
        if (!Object.keys(next).length && !isObj(getPath(loaded[name], ['ros', 'names']))) deletePruned(block, ['ros', 'names']);
        else setPath(block, ['ros', 'names'], next);
        if (!v) n.value = d;
        markDirty(dp);
        if (streamList(key) || streamOfKey(key)) render();
      }

      function setOffKeys(keys, off) {
        const next = offList().filter((k) => keys.indexOf(k) < 0);
        if (off) keys.forEach((k) => next.push(k));
        next.sort();
        const after = clone(block);
        setPath(after, ['ros', 'off'], next);
        const clash = off ? null : rosClash(name, after);
        if (clash) {
          refuseClash(name + '.ros.off.' + keys[0], clash, null);
          render();
          return;
        }
        const w = getPath(loaded[name], ['ros', 'off']);
        if (stableText(next) !== stableText(offNames(w))) setPath(block, ['ros', 'off'], next);
        else if (w === undefined) deletePruned(block, ['ros', 'off']);
        else setPath(block, ['ros', 'off'], clone(w));
        keys.forEach((k) => markDirty(name + '.ros.off.' + k));
        render();
      }

      const setOff = (key, off) => setOffKeys([key], off);

      // The gimbal names the camera can leave out; the TF frames are no names and stay.
      const gimbalKeys = list.filter((x) => x.switch === 'off' && x.name.indexOf('gimbal/') === 0).map((x) => x.name);

      // The state topics the camera can leave out.
      const STATUS_NAMES = ['status', 'recording', 'camera/status', 'camera/settings', 'camera/zoom', 'camera/image_captured'];
      const statusKeys = list.filter((x) => x.switch === 'off' && STATUS_NAMES.indexOf(x.name) >= 0).map((x) => x.name);

      // One switch over a group of names, on while any of them is on; null for a camera that serves none of them.
      const groupRow = (keys, group, label) => {
        if (!keys.length) return null;
        const t = toggleInput(keys.some((k) => !isOff(k)), { id: newId() });
        t.addEventListener('change', () => setOffKeys(keys, !t.checked));
        const waits = stableText(offList().filter((k) => keys.indexOf(k) >= 0)) !==
          stableText(offNames(getPath(loaded[name], ['ros', 'off'])).filter((k) => keys.indexOf(k) >= 0));
        return el('div', { class: 'field names-group' + (waits ? ' changed' : ''), 'data-key': group + '-names' }, [
          el('label', { for: t.id, text: pageLabel('names-' + group, label), title: pageHelp('names-' + group) || null }),
          fieldBody([t])]);
      };
      const groupRows = () => [groupRow(gimbalKeys, 'gimbal', 'Gimbal Control / Topics'),
        groupRow(statusKeys, 'status', 'Status Information')].filter(Boolean);

      // The on switch of a name the camera can leave out.
      const offToggle = (key) => {
        const t = toggleInput(!isOff(key), { 'data-path': name + '.ros.off.' + key, 'aria-label': key + ' on', id: newId() });
        t.addEventListener('change', () => setOff(key, !t.checked));
        return t;
      };

      // One name row: its heading, its switch, and the name field while the switch is on.
      const row = (key, label, sw, shown, help) => {
        const parts = sw ? [sw] : [];
        let input = null;
        if (shown) {
          input = el('input', { type: 'text', 'data-path': name + '.ros.names.' + key, value: inEffect(key), id: newId(),
            'aria-label': key + ' name' });
          typed(input, { type: 'str', example: defaultOf(key) });
          input.addEventListener('change', () => setName(key, input));
          parts.push(input);
        }
        const target = input || sw;
        return el('div', { class: 'field', 'data-key': 'ros.names.' + key }, [
          el('label', { for: target ? target.id : null, text: label, title: help || null }),
          fieldBody([parts.length > 1 ? el('span', { class: 'name-pair' }, parts) : parts[0]])]);
      };

      return { list: list, streamList: streamList, streamOfKey: streamOfKey, isOff: isOff, decodeGate: decodeGate,
        rowGate: rowGate, fullNames: fullNames, hold: hold, offToggle: offToggle, row: row, groupRows: groupRows };
    }

    const under = (n, ns) => n === ns || n.indexOf(ns + '/') === 0;

    // Clashes of hold a with hold b of camera other in the bridge's order; key names a's name, '' for the namespace.
    function holdClashes(a, b, other) {
      const who = ' of ' + titleOf(other);
      const out = [];
      const add = (kind, key, value, cond) => out.push({ kind: kind, key: key, value: value, cond: cond + who });
      if (a.namespace === b.namespace) add('namespace', '', a.namespace, 'is the namespace');
      else if (under(a.namespace, b.namespace)) add('namespace', '', a.namespace, 'is under the namespace ' + b.namespace);
      else if (under(b.namespace, a.namespace)) add('namespace', '', a.namespace, 'contains the namespace ' + b.namespace);
      Object.keys(a.full).forEach((k) => {
        const same = Object.keys(b.full).find((o) => b.full[o] === a.full[k]);
        if (same) add('name', k, a.full[k], 'is the ' + same + ' name');
        else if (under(a.full[k], b.namespace)) add('name', k, a.full[k], 'is under the namespace ' + b.namespace);
      });
      Object.keys(b.full).forEach((o) => {
        if (under(b.full[o], a.namespace)) add('name', '', a.namespace, 'contains the ' + o + ' name ' + b.full[o]);
      });
      return out;
    }

    // First clash per name-creating camera with an earlier one: namespace before name; a namespace clash holds nothing.
    function fleetClashes(order, blocks) {
      const held = [];
      const out = [];
      order.forEach((n) => {
        const mine = isObj(blocks[n]) ? rosNamesOf(blocks[n], n).hold() : null;
        if (!mine) return;
        const hits = held.map((h) => ({ cam: n, other: h.name, clash: holdClashes(mine, h.hold, h.name)[0] }))
          .filter((x) => x.clash);
        const hit = hits.find((x) => x.clash.kind === 'namespace') || hits[0];
        if (hit) out.push(hit);
        if (!hit || hit.clash.kind !== 'namespace') held.push({ name: n, hold: mine });
      });
      return out;
    }

    // The first clash new after cam's change, as its Apply checks the others; told from cam's side, null for none.
    function rosClash(cam, after, as) {
      const to = as || cam;
      const holdOf = (block, n) => (isObj(block) ? rosNamesOf(block, n).hold() : null);
      const id = (e) => (e.cam === to ? cam : e.cam) + ' ' + e.clash.key + ' ' + e.clash.value + ' ' + e.clash.cond;
      const views = [loaded, params];
      for (let i = 0; i < views.length; i += 1) {
        const view = views[i];
        const fleet = (block, n) => {
          const out = {};
          cams().forEach((o) => { if (o !== cam) out[o] = view[o]; });
          out[n] = block;
          return out;
        };
        const was = fleetClashes(cams(), fleet(view[cam], cam)).map(id);
        const fresh = fleetClashes(cams().map((n) => (n === cam ? to : n)), fleet(after, to))
          .filter((e) => was.indexOf(id(e)) < 0);
        const own = fresh.find((e) => e.cam === to);
        if (own) return own.clash;
        const met = fresh.find((e) => e.other === to);
        if (met) return holdClashes(holdOf(after, to), holdOf(view[met.cam], met.cam), met.cam)[0] || met.clash;
        if (fresh.length) return fresh[0].clash;
      }
      return null;
    }

    // The subject and condition of a clash: the namespace or the name that takes it, then what it takes.
    const clashText = (c) => (c.key ? c.key + ' name ' : 'namespace ') + c.value + ' ' + c.cond;

    // Logs the refusal of a clash at dp; edited is null for a switch, '' for the namespace, the name key for a name.
    function refuseClash(dp, clash, edited) {
      const text = edited === clash.key ? clash.value + ' ' + clash.cond : clashText(clash);
      log(shownPath(dp), { ok: false, message: 'refused - ' + text });
    }

    // Image base, then each name with its switch; camera_info shows while raw or compressed images publish.
    function imageRows(names, sname, block, name, entry, keys) {
      const list = names.streamList(sname);
      if (!list) return [];
      const rows = [names.row(sname, 'Image base', null, true, '')];
      list.forEach((x) => {
        const key = sname + '/' + x.name;
        const gate = names.rowGate(sname, x);
        if (names.decodeGate(sname, x)) return;
        if (x.switch === '') {
          rows.push(names.row(key, x.name, null, true));
          return;
        }
        if (x.switch === 'off') {
          rows.push(names.row(key, x.name, names.offToggle(key), !gate));
          return;
        }
        const k = keys.find((y) => y.spec.path === STREAM_SPEC + x.switch);
        if (!k) return;
        const spec = specFor(k.spec, entry);
        const sp = Object.assign({}, spec, { path: 'video.streams.' + sname + '.' + x.switch });
        const sw = control(sp, name + '.' + sp.path, switchValue(block, sp.path), block.profile,
          writer(block, sp.path, () => render(), sp));
        sw.id = sw.id || newId();
        rows.push(names.row(key, specLabel(spec), sw, !gate, helpText(spec)));
      });
      return rows;
    }

    // The stream switches the image rows of a stream carry.
    function imageSwitches(names, sname) {
      return (names.streamList(sname) || []).map((x) => x.switch).filter((sw) => sw && sw !== 'off');
    }

    // The branch switch alone while off, else every allowed key, with stream keys grouped under the stream heading.
    function sectionRows(sec, block, name, entry) {
      const set = capsOf(schema, block.profile);
      const on = (p) => switchOn(block, p);
      const off = sec.switch && !on(sec.switch);
      const rows = [];
      const groups = {};
      const switches = switchPaths(schema);
      const after = (spec) => (switches.indexOf(spec.path) >= 0 ? () => render() : null);
      const streamRow = (spec, sname) => {
        const sub = streamSub(spec);
        const sp = Object.assign({}, spec, { path: 'video.streams.' + sname + '.' + sub });
        const dp = name + '.' + sp.path;
        if (sub === 'sinks') return sinksEditor(block, name, sname, spec);
        const note = sub === 'max_fps' ? el('span', { class: 'muted readout', 'data-fps': sname }) : null;
        return keyRow(sp, dp, block, writer(block, sp.path, after(spec), sp), { note: note });
      };
      const keys = sec.keys.map((k) => ({ spec: k, from: sec.name })).concat(sec.folded || []);
      // The section holding the ROS names heads each stream group with the image names of the stream.
      const names = keys.some((k) => k.spec.type === 'names') ? rosNamesOf(block, name) : null;
      keys.forEach(({ spec, from }) => {
        if (off && spec.path !== sec.switch) return;
        // Names switched off are the switches of the name rows.
        if (spec.type === 'names_off') return;
        // The calibration key is written by the bridge alone: the Advanced fold activates, applies and removes.
        if (streamSub(spec) === 'calibration' || spec.type === 'calibration') return;
        if (streamSub(spec)) {
          if (!reqHolds(spec.requires, set, null)) return;
          streamsFor(spec, entry, block).forEach((sname) => {
            if (!reqHolds(spec.requires, set, (p) => on(p.split('<stream>').join(sname)))) return;
            // Each optical frame sits under Optical TF, the switch that publishes it, at its place in the key order.
            if (streamSub(spec) === 'optical_frame') {
              const label = cap1(sname) + ' ' + specLabel(spec).toLowerCase();
              rows.push({ node: streamRow(Object.assign({}, spec, { label: label }), sname), basic: !!spec.basic, from: from });
              return;
            }
            const key = from + '/' + sname;
            if (!groups[key]) {
              groups[key] = { box: el('div', { class: 'stream', 'data-stream': sname }, [el('div', { class: 'sub', text: groupHeading(spec, sname, entry) })]), basic: false };
              rows.push({ node: groups[key].box, basic: false, group: groups[key], from: from });
              if (from === 'Video link') groups[key].box.appendChild(streamUrlRow(name, sname));
              if (names) imageRows(names, sname, block, name, entry, keys).forEach((n) => groups[key].box.appendChild(n));
            }
            if (spec.basic) groups[key].basic = true;
            if (names && imageSwitches(names, sname).indexOf(streamSub(spec)) >= 0) return;
            groups[key].box.appendChild(streamRow(spec, sname));
          });
          return;
        }
        if (!reqHolds(spec.requires, set, on)) return;
        const dp = name + '.' + spec.path;
        const linkChoice = linkChoiceOf(entry);
        if (linkChoice && spec.path === 'port') return;
        let node;
        if (linkChoice && spec.path === 'transport') node = linkRow(name, block, entry);
        else if (writesCamera(spec, set)) node = cameraKeyRow(spec, name, block, set);
        else if (spec.path === 'profile') node = keyRow(spec, dp, block, changeModel(name));
        else if (spec.type === 'names') {
          (names ? names.groupRows() : []).forEach((g) => rows.push({ node: g, basic: true, from: from, path: 'ros.off' }));
          node = namesEditor(names, spec, name);
        } else node = keyRow(spec, dp, block, writer(block, spec.path, after(spec), spec));
        if (!node) return;
        rows.push({ node: node, basic: !!spec.basic, from: from, path: spec.path });
      });
      rows.forEach((r) => {
        if (r.group) r.basic = r.group.basic;
      });
      return rows;
    }

    // The calibration kind each button of the gimbal block sends with the calibrate action, and the PTZ code it needs.
    const CALIBRATIONS = [['btn-calibrate', 'Calibrate gimbal', 'calibrate', ''],
      ['btn-calibrate-horizontal', 'Calibrate horizontal', 'horizontal', 'ptz:calibrate_horizontal'],
      ['btn-calibrate-vertical', 'Calibrate vertical', 'vertical', 'ptz:calibrate_vertical']];
    const CALIBRATE_CONFIRM = 'Calibrate the gimbal on {name}? Keep the vehicle level and still until it ends.';
    // A calibration sent, by camera: null while its request runs, then the status in hand at the camera's answer.
    const calibrateSent = {};

    function calibrationRuns(cam) {
      return !!cam && (cam.calibrating === true || cam.gimbal_state === 'calibrating');
    }

    function cameraSlug(name) {
      return String(name || '').toLowerCase().replace(/[^a-z0-9]+/g, '-');
    }

    // Calibrate buttons while the camera calibrates on its mount, a trim per listed code, then the refusal.
    function gimbalCalibrationBlock(name, set) {
      const box = el('div', { class: 'gimbal-calibration', 'data-block': 'gimbal' });
      const refusal = el('div', { id: 'calibration-refusal', class: 'refusal', role: 'status' });
      const show = (node, on) => {
        node.classList.toggle('absent', !on);
        node.hidden = !on;
      };
      const listed = (expr) => !expr || (!!set && Sky.hasCap(set, expr));
      const calibrateBusy = () => has(calibrateSent, name) || calibrationRuns(statusCam(name));
      const press = async (action, body, words, confirm) => {
        const cal = action === 'calibrate';
        if (cal && calibrateBusy()) return;
        if (confirm && !root.confirm(CALIBRATE_CONFIRM.replace('{name}', titleOf(name)))) return;
        if (cal) {
          calibrateSent[name] = null;
          paintLive();
        }
        const r = await Sky.api('POST', ROUTES.action(name, action), body);
        if (cal && r.ok) calibrateSent[name] = status;
        else if (cal) delete calibrateSent[name];
        if (!r.ok || r.message) log(titleOf(name) + ' ' + words, r);
        const said = String(r.message || '').replace(/^\S+ {2}/, '');
        refusal.textContent = r.ok ? '' : (said || words + ' refused');
        if (cal) paintLive();
      };
      const button = (id, text, onclick, attrs) => el('button', Object.assign({ type: 'button', id: id,
        text: pageLabel(id, text), title: pageHelp(id) || null, onclick: onclick }, attrs || {}));
      const calibrateButtons = CALIBRATIONS.map(([id, text, kind, expr]) => {
        const b = button(id, text, () => press('calibrate', { kind: kind },
          kind === 'calibrate' ? 'calibrate gimbal' : 'calibrate ' + kind, true));
        show(b, listed(expr));
        return b;
      });
      const calibrateRow = el('div', { id: 'calibrate-row', class: 'row' }, calibrateButtons);
      box.appendChild(calibrateRow);
      ['x', 'y', 'z'].forEach((axis) => {
        const row = el('div', { id: 'trim-' + axis + '-row', class: 'row trim-row' },
          [el('span', { class: 'trim-axis', text: 'Trim ' + axis.toUpperCase() })]);
        [['minus', '-'], ['plus', '+']].forEach(([dir, sign]) => {
          const code = 'trim_' + axis + '_' + dir;
          const words = 'trim ' + axis.toUpperCase() + ' ' + dir;
          const b = button('btn-trim-' + axis + '-' + dir, sign, () => press('ptz', { name: code }, words, false),
            { class: 'step', 'aria-label': 'Trim ' + axis.toUpperCase() + ' ' + dir, text: sign });
          show(b, listed('ptz:' + code));
          row.appendChild(b);
        });
        show(row, listed('ptz:trim_' + axis + '_minus|ptz:trim_' + axis + '_plus'));
        box.appendChild(row);
      });
      const clearRow = el('div', { id: 'trim-clear-row', class: 'row' },
        [button('btn-trim-clear', 'Clear trims', () => press('ptz', { name: 'trim_clear' }, 'trim clear', false))]);
      show(clearRow, listed('ptz:trim_clear'));
      box.appendChild(clearRow);
      box.appendChild(refusal);
      // Mount-aware, none on an inverted C12 class mount; the buttons stay disabled until a status shows it done.
      const paint = () => {
        const cam = statusCam(name);
        const own = cam && isObj(cam.capabilities) ? cam.capabilities.can_calibrate : undefined;
        show(calibrateRow, typeof own === 'boolean' ? own : listed('cap:can_calibrate'));
        if (calibrateSent[name] && calibrateSent[name] !== status && !calibrationRuns(cam)) delete calibrateSent[name];
        const busy = calibrateBusy();
        calibrateButtons.forEach((b) => { b.disabled = busy; });
      };
      paint();
      liveParts.push(paint);
      return box;
    }

    const sizeText = (size) => (Array.isArray(size) && size.length === 2 ? size[0] + 'x' + size[1] : '');
    const rmsText = (v) => (finite(v) ? v.toFixed(2) + ' px' : '');
    // A bridge message without the subject it opens with.
    const afterSubject = (m) => {
      const t = String(m || '');
      const i = t.indexOf('  ');
      return i >= 0 ? t.slice(i + 2) : t;
    };

    // Kept in the page and in the last written copy, so no later write sends the value held before.
    function takeCalibrationKey(name, stream, value) {
      [params && params[name], loaded && loaded[name]].forEach((b) => {
        if (isObj(b)) writableStream(b, stream).calibration = value;
      });
    }

    // Active file, stored entries with Rename, Activate, Download and Delete, the upload; each action rereads the list.
    function calibrationLibraryBlock(name, stream, entry) {
      const key = name + '/' + stream;
      const keyPath = name + '.video.streams.' + stream + '.calibration';
      const box = el('div', { class: 'cal-library-block', 'data-block': 'library', 'data-stream': stream },
        [el('div', { class: 'sub', text: groupHeading(null, stream, entry) + ' calibrations' })]);
      const body = el('div', { class: 'cal-library-body' });
      const refusal = el('div', { id: 'cal-refusal-' + stream, class: 'refusal', role: 'status' });
      const subject = titleOf(name) + ' ' + stream + ' calibration';
      // A Name field is wide enough for the name a commit stores: <stream>_<date>_<time>.
      const nameSize = (value) => String(inputSize({ type: 'str', example: stream + '_YYYYMMDD_HHMMSS' }, value));
      const control = (key, text, onclick, attrs) => el('button', Object.assign({ type: 'button',
        text: pageLabel(key, text), title: pageHelp(key) || null, onclick: onclick }, attrs || {}));
      const link = (key, text, href, what) => el('a', { href: href, download: '', text: pageLabel(key, text),
        title: pageHelp(key) || null, 'data-action': 'download', 'aria-label': text + ' ' + what });
      const load = async () => {
        calLibrary[key] = await Sky.api('GET', ROUTES.calibrationLibrary(name, stream));
        draw();
      };
      const act = async (method, route, reqBody, words) => {
        const r = await Sky.api(method, route, reqBody);
        if (!r.ok || r.message) log(subject + ' ' + words, Object.assign({}, r, { message: afterSubject(r.message) }));
        refusal.textContent = r.ok ? '' : (afterSubject(r.message) || words + ' refused');
        if (r.ok && r.path === keyPath && typeof r.value === 'string') takeCalibrationKey(name, stream, r.value);
        if (r.ok) {
          takeWaiting(r);
          renderRestart();
        }
        await load();
        return r;
      };
      const entryRow = (e) => {
        const li = el('li', { 'data-entry': e.name, class: e.active ? 'active' : null });
        const bad = e.valid === false;
        const facts = bad ? [e.name, 'invalid: ' + (e.message || 'unreadable')]
          : [e.name, lensModel(e.distortion_model), sizeText(e.image_size), rmsText(e.rms_px), e.modified,
            e.active ? 'active' : ''];
        li.appendChild(el('span', { class: bad ? 'setting-state bad' : 'readout', text: facts.filter(Boolean).join('  ') }));
        if (!bad) {
          const nameIn = el('input', { type: 'text', value: e.name, size: nameSize(e.name), 'aria-label': 'Name of ' + e.name,
            title: pageHelp('cal-entry-name') || null });
          const rename = control('cal-entry-rename', 'Rename', () => act('POST',
            ROUTES.calibrationEntryRename(name, stream, e.name), { to: nameIn.value.trim() }, 'rename ' + e.name),
          { disabled: true, 'data-action': 'rename' });
          const changed = () => { rename.disabled = !nameIn.value.trim() || nameIn.value.trim() === e.name; };
          nameIn.addEventListener('input', changed);
          nameIn.addEventListener('change', changed);
          li.appendChild(nameIn);
          li.appendChild(rename);
          if (!e.active) {
            li.appendChild(control('cal-entry-activate', 'Activate', () => act('POST',
              ROUTES.calibrationEntryActivate(name, stream, e.name), {}, 'activate ' + e.name), { 'data-action': 'activate' }));
          }
          li.appendChild(link('cal-entry-download', 'Download', ROUTES.calibrationEntryFile(name, stream, e.name), e.name));
        }
        li.appendChild(control('cal-entry-delete', 'Delete', () => {
          if (!root.confirm('Delete the calibration ' + e.name + ' of ' + titleOf(name) + '?')) return undefined;
          return act('DELETE', ROUTES.calibrationEntry(name, stream, e.name), { confirm: true }, 'delete ' + e.name);
        }, { class: 'danger', 'data-action': 'delete' }));
        return li;
      };
      const draw = () => {
        body.textContent = '';
        const r = calLibrary[key];
        if (!r) return;
        if (!r.ok) {
          body.appendChild(el('div', { class: 'refusal', text: afterSubject(r.message) || 'library not read' }));
          return;
        }
        const active = isObj(r.active) ? r.active : null;
        if (active) {
          const row = el('div', { class: 'row cal-active' });
          const facts = active.valid === false ? ['Active', active.file, 'invalid: ' + (active.message || 'unreadable')]
            : ['Active', active.file, lensModel(active.distortion_model), sizeText(active.image_size),
              rmsText(active.rms_px), active.entry];
          row.appendChild(el('span', { class: 'readout', text: facts.filter(Boolean).join('  ') }));
          row.appendChild(link('cal-active-download', 'Download', ROUTES.calibrationFile(name, stream), 'the active calibration'));
          row.appendChild(control('cal-active-remove', 'Remove calibration', () => {
            if (!root.confirm(Sky.removeCalibrationConfirm(titleOf(name), stream))) return undefined;
            return act('DELETE', ROUTES.calibration(name, stream), { confirm: true }, 'remove');
          }, { id: 'cal-active-remove-' + stream, class: 'danger' }));
          if (active.valid !== false && !isObj(active.orientation)) {
            row.appendChild(control('cal-record-orientation', 'Record orientation', () => act('POST',
              ROUTES.calibrationCommit(name, stream), { record_orientation: true }, 'record orientation'),
            { id: 'cal-record-orientation-' + stream }));
          }
          body.appendChild(row);
        }
        const entries = Array.isArray(r.entries) ? r.entries.filter((e) => isObj(e) && typeof e.name === 'string') : [];
        const ul = el('ul', { id: 'cal-library-' + stream, class: 'cal-library', title: pageHelp('cal-library') || null,
          'aria-label': pageLabel('cal-library', 'Stored calibrations') + ' of the ' + stream + ' stream' });
        entries.forEach((e) => ul.appendChild(entryRow(e)));
        ul.classList.toggle('hidden', !entries.length);
        body.appendChild(ul);
      };
      const uploadName = el('input', { type: 'text', id: 'cal-upload-name-' + stream, size: nameSize(''),
        title: pageHelp('cal-upload-name') || null, 'aria-label': 'Name of the uploaded ' + stream + ' calibration' });
      const pick = el('input', { type: 'file', accept: '.yaml,.yml', hidden: true,
        'aria-label': 'Calibration file of the ' + stream + ' stream' });
      const take = async (f) => {
        if (!f) return;
        const stem = String(f.name || '').replace(/\.ya?ml$/i, '');
        const refuse = (why) => {
          refusal.textContent = 'refused - ' + why;
          log(subject + ' upload ' + stem, { ok: false, message: 'refused - ' + why });
        };
        let text = '';
        try {
          text = await f.text();
        } catch (e) {
          refuse(f.name + ' unreadable: ' + (e && e.message ? e.message : e) + '. Drop the file again.');
          return;
        }
        const c = checkCalibration(text);
        if (!c.ok) {
          refuse(f.name + ': ' + c.errors.join('; ') + '. Drop a calibration file.');
          return;
        }
        const entryName = uploadName.value.trim() || stem;
        const r = await act('POST', ROUTES.calibrationLibrary(name, stream), { name: entryName, text: text }, 'upload ' + entryName);
        if (r.ok) uploadName.value = '';
      };
      pick.addEventListener('change', () => {
        const f = pick.files && pick.files[0];
        pick.value = '';
        return take(f);
      });
      const zone = el('div', { id: 'cal-upload-drop-' + stream, class: 'cal-drop', title: pageHelp('cal-upload-drop') || null }, [
        el('span', { class: 'muted', text: pageLabel('cal-upload-drop', 'Drop a calibration file here') }),
        control('cal-upload', 'Upload file', () => pick.click(), { id: 'cal-upload-' + stream }),
        pick,
        el('label', { class: 'inline', title: pageHelp('cal-upload-name') || null }, ['Name', uploadName]),
      ]);
      dropTarget(zone, (files) => take(files[0]));
      box.appendChild(body);
      box.appendChild(zone);
      box.appendChild(refusal);
      draw();
      return { node: box, load: load };
    }

    // The gimbal block, then each calibration stream under adv-lens-<slug>, read at build when open and on opening.
    function advancedSection(name, set, entry) {
      const blocks = calibrationStreams(entry).map((stream) => calibrationLibraryBlock(name, stream, entry));
      const lens = el('div', { id: 'adv-lens-' + cameraSlug(name), class: 'adv-lens' }, blocks.map((b) => b.node));
      const s = SkyUI.section({ page: 'config', id: 'Advanced', title: 'Advanced', open: false,
        children: [gimbalCalibrationBlock(name, set), lens] });
      const read = () => blocks.forEach((b) => b.load());
      if (s.node.open) read();
      s.node.addEventListener('toggle', () => { if (s.node.open) read(); });
      return s.node;
    }

    // One row per served name under Topics, Services, Actions and Images; empty or default names leave the mapping.
    function namesEditor(names, spec, name) {
      if (!names || !names.list.length) return null;
      const groups = [['Topics', ['topic_out', 'topic_in']], ['Services', ['service']], ['Actions', ['action']],
        ['Images', ['stream']]];
      const body = [];
      groups.forEach(([title, kinds]) => {
        const these = names.list.filter((x) => kinds.indexOf(x.kind) >= 0 && !(x.kind === 'stream' && names.streamList(x.name)));
        if (!these.length) return;
        body.push(el('div', { class: 'sub', text: title }));
        these.forEach((x) => body.push(names.row(x.name, x.name, x.switch === 'off' ? names.offToggle(x.name) : null,
          !(x.switch === 'off' && names.isOff(x.name)), x.help)));
      });
      if (!body.length) return null;
      const fold = el('details', { class: 'subfold names-fold', 'data-fold': 'ros-names' }, [
        el('summary', { text: specLabel(spec), title: helpText(spec) || null }),
        el('div', { class: 'subfold-body form-grid' }, body)]);
      fold.open = !!namesOpen[name];
      fold.addEventListener('toggle', () => { namesOpen[name] = !!fold.open; });
      return fold;
    }

    // A camera answering away from its pinned address, with the change back to it; painted from each status read.
    function pinOfferNotice(name) {
      const text = el('span');
      const write = el('button', { type: 'button', text: 'Write pinned address', onclick: () => writePinned(name) });
      const box = el('div', { class: 'notice hidden', 'data-notice': 'pin', 'data-camera': name }, [text, write]);
      const paint = () => {
        const cam = statusCam(name);
        const pin = pinOf(cam);
        box.classList.toggle('hidden', !pin);
        text.textContent = pin ? titleOf(name) + ' answers at ' + (cam.ip || '-') + ', pinned address ' + pin
          : '';
        write.disabled = cardBusy(name);
      };
      paint();
      liveParts.push(paint);
      return box;
    }

    function pinOf(cam) {
      return cam && typeof cam.pin_offer === 'string' ? cam.pin_offer : '';
    }

    // The relay URL of a stream on the host the page was opened on, painted from each status read; hidden without one.
    function streamUrlRow(name, sname) {
      const id = newId();
      const field = el('input', { type: 'text', class: 'stream-url', id: id, readonly: true,
        size: String(inputSize({ type: 'str' }, '')), 'aria-label': Sky.streamText(sname) + ' stream URL' });
      const row = el('div', { class: 'field hidden', 'data-stream-url': sname, title: pageHelp('stream-url') || null },
        [el('label', { for: id, text: pageLabel('stream-url', 'Stream URL') }), fieldBody([field])]);
      const paint = () => {
        const host = root.location && root.location.hostname ? String(root.location.hostname) : '';
        const hit = Sky.relayUrlRows(statusCam(name), host).find((r) => r.name === sname);
        const url = hit ? hit.url : '';
        row.classList.toggle('hidden', !url);
        if (!url || field.value === url) return;
        field.value = url;
        field.setAttribute('size', String(inputSize({ type: 'str' }, url)));
      };
      paint();
      liveParts.push(paint);
      return row;
    }

    // The shown camera's settings under its name, with Reset to defaults, Discard changes, Reset all and Apply.
    function cameraCard(name) {
      const block = params[name];
      const entry = entryOf(block.profile);
      const button = (id, key, text, onclick, cls) => el('button', { type: 'button', id: id, class: cls || null,
        text: pageLabel(key, text), title: pageHelp(key) || null, onclick: onclick });
      const reset = button('btn-reset-defaults', 'reset-defaults', 'Reset to defaults', () => resetCamera(name));
      cardUi = { name: name, discard: button('btn-discard-card', 'discard', 'Discard changes', () => discardCard(name)),
        resetAll: button('btn-reset-all', 'reset-all', 'Reset all', () => resetAll(name)),
        apply: button('btn-apply', 'apply', 'Apply', () => apply(name), 'primary'),
        lines: el('div', { class: 'readback-lines', 'data-card': name }) };
      const card = el('section', { class: 'panel cam-card', 'data-camera': name },
        [el('div', { class: 'card-head' }, [el('h2', { text: titleOf(name) + ' Settings' }), reset, cardUi.discard,
          cardUi.resetAll, cardUi.apply])]);
      cardUi.node = card;
      const set = capsOf(schema, block.profile);
      card.appendChild(cardUi.lines);
      sectionPlan(schema, block).forEach((sec) => {
        if (sec.name === ADAPTERS.mavlink.section && noRouter()) return;
        let rows = sectionRows(sec, block, name, entry);
        if (sec.name === 'Camera') {
          // The name heads the camera's fields; the gateway follows an address the camera writes, then folded fields.
          const own = rows.filter((r) => r.from === sec.name);
          const ipSpec = specOf(schema, 'ip');
          const at = own.findIndex((r) => r.path === 'ip');
          const writes = at >= 0 && ipSpec && writesCamera(specFor(ipSpec, entry), set);
          if (writes) own.splice(at + 1, 0, { node: pinOfferNotice(name), basic: true });
          if (writes && Sky.hasCap(set, 'tag:GTW|ai:network')) {
            own.splice(at + 1, 0, { node: gatewayRow(name, block), basic: true });
          }
          rows = [{ node: nameField(name), basic: true }].concat(own, rows.filter((r) => r.from !== sec.name));
        }
        if (!rows.length) return;
        const s = SkyUI.section({
          page: 'config', id: sec.name, title: sec.name, open: rows.some((r) => r.basic),
          children: [el('div', { class: 'form-grid' }, rows.map((r) => r.node))],
        });
        card.appendChild(s.node);
      });
      card.appendChild(advancedSection(name, set, entry));
      return card;
    }

    // The frame rate cap of each stream states the highest rate it can take.
    function paintFps() {
      if (!selected || !params || !isObj(params[selected])) return;
      const cam = statusCam(selected);
      ui.cameras.querySelectorAll('[data-fps]').forEach((n) => {
        n.textContent = fpsNote(streamFpsMax(n.getAttribute('data-fps'), cameraFps[selected], cam));
      });
    }

    // A setting the camera reports otherwise than its camera file names the camera's value on hover only.
    function paintDiffer() {
      if (!selected || !params || !isObj(params[selected])) return;
      const cam = statusCam(selected);
      const differ = cam && Array.isArray(cam.settings_differ) ? cam.settings_differ : [];
      const reported = cam && isObj(cam.settings) ? cam.settings : {};
      const entry = cam && isObj(cam.entry) ? cam.entry : entryOf(params[selected].profile);
      const specs = entry && Array.isArray(entry.settings) ? entry.settings : [];
      const prefix = selected + '.settings.';
      ui.cameras.querySelectorAll('[data-path]').forEach((n) => {
        const dp = n.getAttribute('data-path');
        const key = dp.indexOf(prefix) === 0 ? dp.slice(prefix.length) : '';
        const v = key && differ.indexOf(key) >= 0 ? reported[key] : undefined;
        if (known(v)) {
          const spec = specs.find((s) => (s.key || s.name) === key) || null;
          const unit = spec && spec.unit ? ' ' + spec.unit : '';
          n.setAttribute('title', 'Camera reports ' + (typeof v === 'boolean' ? (v ? 'on' : 'off') : optionName(spec, v) + unit));
        } else if (/^Camera reports /.test(n.getAttribute('title') || '')) {
          n.removeAttribute('title');
        }
      });
    }

    async function readCameraFps(name) {
      const block = isObj(params && params[name]) ? params[name] : {};
      const entry = entryOf(block.profile);
      if (!entry || !entry.settings.some((s) => s.unit === 'fps' && s.lens)) return;
      const r = await Sky.api('GET', ROUTES.settings(name));
      if (!r.ok) return;
      cameraFps[name] = cameraFpsOf(r.body, entry);
      paintFps();
    }

    function renderList() {
      const box = ui.cameraList;
      box.textContent = '';
      const rows = cameraRows(params || { cameras: [] }, status, schema);
      ui.remove.classList.toggle('hidden', !selected);
      // A new camera starts empty or from a listed camera's settings.
      SkyUI.fillSelect(ui.addCopyFrom, [{ value: '', text: 'none' }].concat(cams().map((n) => ({ value: n, text: titleOf(n) }))),
        ui.addCopyFrom.value || '');
      if (!rows.length) return;
      const head = el('tr', null, ['Camera', 'IP address', 'Link', 'Recording', 'SD card', 'Video'].map((h) => el('th', { text: h })));
      const body = el('tbody', null, rows.map((r) => {
        const ne = camErrors(r.name);
        const open = () => select(r.name);
        return el('tr', {
          class: r.name === selected ? 'selected' : '', 'data-camera': r.name, tabindex: '0',
          'aria-selected': r.name === selected ? 'true' : 'false', onclick: open,
          onkeydown: (ev) => { if (ev && ev.key === 'Enter') open(); },
        }, [
          el('td', null, [r.label].concat(ne ? [' ', el('span', { class: 'badge bad', text: count(ne) })] : [],
            camWaits(r.name) ? [' ', el('span', { class: 'badge warn', 'data-badge': 'draft', text: 'Not applied' })] : [])),
          el('td', { text: r.ip || '-' }),
          el('td', null, [el('span', { class: 'badge' + (r.up ? ' ok' : (r.up === false ? ' bad' : '')), text: r.link })]),
          el('td', { text: r.recording }),
          el('td', { text: r.sd }),
          el('td', { text: r.video }),
        ]);
      }));
      box.appendChild(el('table', { class: 'fleet' }, [el('thead', null, [head]), body]));
      // Another unit at a listed camera's address, and a listed camera's unit found at another address.
      cams().forEach((name) => {
        const c = statusCam(name);
        const clash = Sky.collisionText(name, c);
        const offer = Sky.followOffer(name, c);
        if (clash) box.appendChild(el('div', { class: 'notice bad', 'data-notice': 'collision', 'data-camera': name, text: clash }));
        if (offer) {
          box.appendChild(el('div', { class: 'notice', 'data-notice': 'follow', 'data-camera': name }, [el('span', { text: offer.text }),
            el('button', { type: 'button', text: 'Follow', onclick: () => follow(name, offer.ip) })]));
        }
      });
    }

    function render() {
      ui.cameras.textContent = '';
      liveParts = [];
      drawnNoRouter = noRouter();
      if (!params) return;
      if (cams().indexOf(selected) < 0) selected = '';
      if (!schema) {
        ui.cameras.appendChild(el('div', { class: 'panel muted', text: 'Schema not read: ' + (ui.schemaWhy || 'no reply') + '. Reload the page.' }));
      } else if (selected) {
        ui.cameras.appendChild(cameraCard(selected));
        paintFps();
        paintDiffer();
      }
      const models = schema ? Object.keys(schema.profiles).sort().map((p) => ({ value: p, text: schema.profiles[p].model || p })) : [];
      SkyUI.fillSelect(ui.addProfile, models);
      drawPresets();
      refreshMarks();
      applyErrors();
      sweepClient();
      showFirmware();
    }

    function select(name) {
      if (!params || cams().indexOf(name) < 0) return;
      const changed = selected !== name;
      selected = name;
      render();
      if (changed) readCameraFps(name);
    }

    // A field that has the focus keeps what is typed: a pushed change is deferred to the next status read.
    function typing() {
      const a = document.activeElement;
      return !!a && /^(INPUT|TEXTAREA|SELECT)$/.test(a.tagName || '') && !!a.getAttribute('data-path');
    }

    // A pushed change reads the camera files and the search keys again; the changes waiting stay over them.
    async function takeFleetChange(ev) {
      if (ev && typeof ev === 'object') fleetEvents.push(ev);
      if (typing() || applying) {
        fleetDue = true;
        return;
      }
      fleetDue = false;
      await Promise.all([adoptFile(fleetEvents.splice(0)), loadSearch(), refreshStatus()]);
    }

    async function refreshStatus() {
      if (fleetDue && !typing() && !applying) {
        takeFleetChange();
        return;
      }
      const seq = ++reqSeq;
      const r = await Sky.api('GET', ROUTES.status);
      if (!r.ok) return;
      status = Sky.normalizeStatus(r.body);
      statusSeen = true;
      noteStatus(reads, seq);
      // A waiting mount or install angle whose report changed leaves the draft; one an apply sent goes with its reply.
      let dropped = false;
      draft.entries().filter((e) => !applying && e.scope === 'camera' &&
        (e.path === 'gimbal.mount' || e.path === 'ai.install_angle_deg'))
        .forEach((e) => {
          const spec = specOf(schema, e.path);
          const block = isObj(params && params[e.camera]) ? params[e.camera] : null;
          if (!spec || !block) return;
          const now = writtenInForce(specFor(spec, entryOf(block.profile)), e.camera, block, capsOf(schema, block.profile));
          if (JSON.stringify(now) === JSON.stringify(e.shown)) return;
          draft.drop('camera', e.camera, e.path);
          dropped = true;
          log(shownPath(e.camera + '.' + e.path), { ok: false, message: 'change dropped - changed elsewhere to ' +
            optionName(spec, now) });
        });
      if (dropped || (noRouter() !== drawnNoRouter && !typing() && !applying)) render();
      else {
        renderList();
        paintFps();
        paintDiffer();
        paintLive();
      }
      await pollReadback();
    }

    async function loadSearch() {
      const seq = ++reqSeq;
      const r = await Sky.api('GET', ROUTES.node);
      if (!r.ok) {
        log('search keys', r);
        return;
      }
      search.take(nodeTab(r.body));
      noteNode(reads, r.body, seq);
      drawSearch();
    }

    function drawSearch() {
      const tab = search.tab();
      const sec = tab.sections.find((s) => s.name === CAMERAS_AREA);
      ui.searchBody.textContent = '';
      ui.searchSection.classList.toggle('hidden', !sec);
      if (sec) search.keysBody(sec).forEach((n) => ui.searchBody.appendChild(n));
      renderRestart();
    }

    // The defaults state of a GET /api/config reply.
    function takeFiles(body) {
      const b = isObj(body) ? body : {};
      defaults = isObj(b.defaults) ? clone(b.defaults) : {};
    }

    // The camera files of a GET /api/config reply; null after logging a reply without cameras.
    function filesOf(r) {
      const p = paramsOf(clone(configOf(r.body)));
      if (isObj(p)) return p;
      log('config', { ok: false, message: 'config  refused - no cameras in the reply. Reload the page.' });
      return null;
    }

    // Takes the GET /api/config reply of a page load as the files in force; false after a reply without cameras.
    function takeConfig(r) {
      const p = filesOf(r);
      if (!p) return false;
      params = p;
      loaded = clone(p);
      takeFiles(r.body);
      takeWaiting(r);
      return true;
    }

    // The cameras a pushed rename moved: {old name: new name}.
    function renamesOf(evs, before, after) {
      const out = {};
      (Array.isArray(evs) ? evs : []).forEach((ev) => {
        if (!isObj(ev) || ev.kind !== 'renamed' || !Array.isArray(ev.names) || ev.names.length !== 2) return;
        const from = ev.names[0];
        const to = ev.names[1];
        if (cameraNames(before).indexOf(from) >= 0 && cameraNames(after).indexOf(from) < 0 &&
          cameraNames(after).indexOf(to) >= 0) out[from] = to;
      });
      return out;
    }

    // A camera renamed: the page view, the files in force and the changes waiting go by the new name.
    function renameCamera(from, to) {
      if (from === to) return;
      if (has(applyLines, from)) applyLines[to] = applyLines[from];
      delete applyLines[from];
      [params, loaded].forEach((p) => {
        if (!isObj(p)) return;
        if (isObj(p[from])) p[to] = p[from];
        delete p[from];
        if (Array.isArray(p.cameras)) p.cameras = p.cameras.map((n) => (n === from ? to : n));
      });
      draft.rename(from, to);
      rb.rename(from, to);
      if (selected === from) selected = to;
      if (cameraFps[from]) cameraFps[to] = cameraFps[from];
      dropClient(from + '.');
    }

    // A change over a since-changed value leaves with one line; changes follow renames elsewhere, leave with removals.
    function mergeConfig(r, evs) {
      const p = filesOf(r);
      if (!p) return false;
      const renames = renamesOf(evs, params || {}, p);
      Object.keys(renames).forEach((from) => renameCamera(from, renames[from]));
      const was = loaded || {};
      const view = params || { cameras: [] };
      const next = clone(p);
      const gone = [];
      cameraNames(view).forEach((cam) => {
        if (!isObj(view[cam]) || !isObj(next[cam])) return;
        blockWrites(isObj(was[cam]) ? was[cam] : {}, view[cam]).forEach((w) => {
          const base = getPath(was[cam], w.path);
          const now = getPath(p[cam], w.path);
          if (JSON.stringify(base) !== JSON.stringify(now)) {
            gone.push({ path: cam + '.' + w.path, value: now });
            return;
          }
          const v = getPath(view[cam], w.path);
          if (v === undefined) deletePruned(next[cam], w.path);
          else setPath(next[cam], w.path, clone(v));
        });
      });
      draft.entries().filter((e) => e.scope === 'camera').forEach((e) => {
        if (cameraNames(p).indexOf(e.camera) < 0) {
          draft.drop('camera', e.camera, e.path);
          return;
        }
        if (e.path === 'gateway') return;
        const own = getPath(p[e.camera], e.path);
        const now = e.path === 'name' ? e.camera : (own === undefined ? null : own);
        if (JSON.stringify(now) === JSON.stringify(e.base)) return;
        draft.drop('camera', e.camera, e.path);
        gone.push({ path: e.camera + '.' + e.path, value: now });
      });
      Object.keys(clientErrs).forEach((k) => {
        const top = k.split('.')[0];
        if (cameraNames(view).indexOf(top) >= 0 && cameraNames(p).indexOf(top) < 0) delete clientErrs[k];
      });
      params = next;
      loaded = p;
      takeFiles(r.body);
      takeWaiting(r);
      gone.forEach((g) => log(shownPath(g.path), { ok: false, message: 'change dropped - changed elsewhere to ' + fmtValue(g.value) }));
      return true;
    }

    async function load() {
      const [cfg, sch] = await Promise.all([Sky.api('GET', ROUTES.config), Sky.api('GET', ROUTES.schema)]);
      if (!cfg.ok) {
        log('config', cfg);
        return false;
      }
      schema = normalizeSchema(sch.ok ? sch.body : null);
      // The reason without the subject the server message opens with.
      ui.schemaWhy = sch.ok ? 'no camera sections' : String(sch.message || 'HTTP ' + sch.status).replace(/^\S+ {2}/, '');
      if (!takeConfig(cfg)) return false;
      applyPageHelp();
      labelAll([[ui.discard, pageLabel('discard', 'Discard changes'), pageHelp('discard')],
        [ui.applySearch, pageLabel('apply', 'Apply'), pageHelp('apply')],
        [ui.discardSearch, pageLabel('discard', 'Discard changes'), pageHelp('discard')],
        [ui.resetAllSearch, pageLabel('reset-all', 'Reset all'), pageHelp('reset-all')]]);
      if (schema && !ui.rowsTyped) {
        ui.rowsTyped = true;
        typed(ui.addName, { type: 'str', example: pageExample('add-name') });
        typed(ui.addIp, { type: 'ip', example: (specOf(schema, 'ip') || {}).example });
      }
      errors = [];
      clientErrs = {};
      showErrors([]);
      render();
      if (selected) readCameraFps(selected);
      await listPresets();
      return true;
    }

    // A refused value is still in its field while the document contains the previous one, so nothing is written.
    function refusedInForm(subject) {
      const n = clientCount();
      if (n) log(subject, { ok: false, message: 'refused - ' + count(n) + '. Correct ' + them(n) + ' first.' });
      return n > 0;
    }

    // A change of the camera block of the page view back at the value in force; any other change leaves the draft.
    function dropEntry(e) {
      if (e.scope === 'camera' && !draft.has('camera', e.camera, e.path) && isObj(params[e.camera])) {
        const v = getPath(loaded[e.camera], e.path);
        if (v === undefined) deletePruned(params[e.camera], e.path);
        else setPath(params[e.camera], e.path, clone(v));
      }
      draft.drop(e.scope, e.camera, e.path);
    }

    // The files in force take the applied change; the toggle shows the mount sent until a status reports the camera's.
    function commitEntry(e) {
      const cam = e.scope === 'camera' ? statusCam(e.camera) : null;
      if (cam && e.path === 'gimbal.mount') cam.mount = e.value;
      if (cam && e.path === 'ai.install_angle_deg') cam.install_angle_deg = e.value;
      if (e.scope === 'camera' && !draft.has('camera', e.camera, e.path) && isObj(loaded[e.camera])) {
        // The bridge writes an empty Names switched off as an empty list.
        const empty = e.value === null || (isObj(e.value) && !Object.keys(e.value).length);
        if (empty) deletePruned(loaded[e.camera], e.path);
        else setPath(loaded[e.camera], e.path, clone(e.value));
      }
      draft.drop(e.scope, e.camera, e.path);
    }

    function subjectOf(c) {
      if (c.scope === 'node') return search.named(String(c.path));
      return shownPath(String(c.camera || '') + (c.path ? '.' + c.path : ''));
    }

    // On the camera's field and under Refused values, or beside a search key; other cards' refusals stay.
    function showApplyErrors(list, card) {
      const errs = [];
      if (card === SEARCH) search.clearMarks(true);
      (list || []).filter(isObj).forEach((e) => {
        const text = String(e.message || 'refused');
        if (e.scope === 'node') {
          search.markError(String(e.path), text);
          return;
        }
        if (e.scope !== 'camera' || !e.camera) {
          log('apply', { ok: false, message: text });
          return;
        }
        const dp = e.camera + (e.path ? '.' + e.path : '');
        errs.push({ path: dp, message: text });
        if (CAMERA_WRITTEN.indexOf(e.path) >= 0 || e.path === 'gateway') camMarks[dp] = text;
      });
      serverErrors = serverErrors.filter((e) => card === SEARCH || errorCamera(params || {}, e.path) !== card).concat(errs);
      syncErrors();
      const named = errs.map((e) => errorCamera(params || {}, e.path)).filter((n) => n);
      if (named.length && named.indexOf(selected) < 0) select(named[0]);
      drawSearch();
    }

    // One POST /api/apply after a confirm naming what drops and how long; hidden changes leave unsent.
    async function apply(card) {
      if (applying || cardBusy(card) || !params) return;
      const split = splitHidden(card, cardEntries(card));
      if (!split.send.length || cardRefusals(card)) return;
      rb.clear(card);
      const sent = split.send;
      const now = card === SEARCH ? null : statusCam(card);
      const linked = !!now && now.connected === true;
      applying = true;
      applyingCard = card;
      delete applyLines[card];
      paintLive();
      drawSearch();
      const r = await applyRun(applyBody(sent));
      const mark = reqSeq;
      applying = false;
      applyingCard = '';
      if (applyNote(r)) applyLines[card] = applyNote(r);
      drawSearch();
      const kind = applyKind(r);
      if (kind === 'cancelled') {
        render();
        if (fleetDue) takeFleetChange();
        return;
      }
      dropHidden(card, split.hidden);
      if (!r.ok || r.message) log('apply', r);
      takeWaiting(r);
      if (kind === 'stale') {
        r.conflicts.filter(isObj).forEach((c) => {
          sent.filter((e) => sameSetting(e, c)).forEach(dropEntry);
          log(subjectOf(c), { ok: false, message: 'change dropped - changed elsewhere to ' + fmtValue(c.value) });
        });
      }
      if (kind === 'refused') showApplyErrors(r.errors, card);
      let done = [];
      let final = card;
      if (kind === 'applied' || kind === 'partial') {
        Object.keys(camMarks).forEach((k) => { if (k.indexOf(card + '.') === 0) delete camMarks[k]; });
        done = kind === 'applied' ? sent
          : sent.filter((e) => (Array.isArray(r.applied) ? r.applied : []).some((c) => sameSetting(e, c)));
        done.forEach(commitEntry);
        const renamed = isObj(r.renamed) ? r.renamed : {};
        Object.keys(renamed).forEach((from) => renameCamera(from, String(renamed[from])));
        if (card !== SEARCH && has(renamed, card)) final = String(renamed[card]);
        showApplyErrors(kind === 'partial' ? r.failed : [], card);
      }
      const checks = movesPage(r) ? [] : done.map((e) => checkOf(final, e, mark, linked));
      if (checks.length) rb.start(final, checks, Date.now());
      if (kind === 'applied' || kind === 'partial' || kind === 'stale' || fleetDue) {
        fleetDue = false;
        await Promise.all([adoptFile(fleetEvents.splice(0)), loadSearch()]);
        if (checks.some((k) => k.need === 'status')) await refreshStatus();
      } else render();
      stepReadback();
      followMove(r);
    }

    // Discard changes of the top bar: every field back at its value in force, the refused values cleared.
    function discard() {
      if (applying) return;
      Object.keys(applyLines).forEach((k) => delete applyLines[k]);
      cams().forEach((cam) => { if (isObj(loaded[cam]) && !rb.busy(cam)) params[cam] = clone(loaded[cam]); });
      draft.entries().filter((e) => !rb.busy(e.scope === 'node' ? SEARCH : e.camera))
        .forEach((e) => draft.drop(e.scope, e.camera, e.path));
      clientErrs = {};
      serverErrors = [];
      Object.keys(camMarks).forEach((k) => delete camMarks[k]);
      search.clearMarks();
      rb.clearIdle();
      syncErrors();
      render();
      drawSearch();
    }

    // Fields back at their values in force; refusals and readback lines cleared.
    function discardCard(name) {
      if (applying || cardBusy(name)) return;
      delete applyLines[name];
      discardCamera(name);
      serverErrors = serverErrors.filter((e) => errorCamera(params || {}, e.path) !== name);
      Object.keys(camMarks).forEach((k) => { if (k.indexOf(name + '.') === 0) delete camMarks[k]; });
      rb.clear(name);
      syncErrors();
      render();
    }

    // Discard changes of the Camera search card.
    function discardSearch() {
      if (applying || cardBusy(SEARCH)) return;
      delete applyLines[SEARCH];
      draft.entries().filter((e) => e.scope === 'node').forEach((e) => draft.drop('node', '', e.path));
      search.clearMarks();
      rb.clear(SEARCH);
      drawSearch();
      renderList();
    }

    // Kept as by Reset to defaults; where the model has a link choice, the control port resets with the link.
    const RESET_KEPT = ['name', 'ip', 'port', 'profile', 'video.streams', 'gimbal.mount', 'ai.install_angle_deg',
      'ai.local_port'];
    const RESET_KEPT_UNDER = ['mavlink.', 'identity.', 'settings.'];

    // Every other key back to its model default as a waiting change; a key already at its default waits for nothing.
    function resetAll(name) {
      const block = isObj(params && params[name]) ? params[name] : null;
      if (!block || !schema || applying || cardBusy(name)) return;
      const entry = entryOf(block.profile);
      const set = capsOf(schema, block.profile);
      const model = isObj(defaults[name]) && isObj(defaults[name].block) ? defaults[name].block : null;
      const put = (path, v) => {
        const inForce = getPath(loaded[name], path);
        if (inForce === undefined) deletePruned(block, path);
        else if (stableText(storedForm(path, v)) === stableText(storedForm(path, inForce))) setPath(block, path, clone(inForce));
        else if (v === undefined) deletePruned(block, path);
        else setPath(block, path, clone(v));
      };
      schema.sections.forEach((sec) => sec.keys.forEach((raw) => {
        const spec = specFor(raw, entry);
        if (!keyOffered(spec, set) || spec.fixed || spec.type === 'calibration' || streamSub(spec) === 'calibration') return;
        const kept = RESET_KEPT.indexOf(spec.path) >= 0 && !(spec.path === 'port' && linkChoiceOf(entry));
        if (kept || RESET_KEPT_UNDER.some((p) => spec.path.indexOf(p) === 0)) return;
        if (writesCamera(spec, set)) return;
        if (spec.type === 'names') {
          const w = getPath(loaded[name], ['ros', 'names']);
          if (isObj(w)) setPath(block, ['ros', 'names'], Object.keys(w).length ? {} : clone(w));
          else deletePruned(block, ['ros', 'names']);
          return;
        }
        const paths = streamSub(spec)
          ? streamsFor(spec, entry, block).map((s) => 'video.streams.' + s + '.' + streamSub(spec)) : [spec.path];
        paths.forEach((path) => {
          if (model) {
            put(path, clone(getPath(model, path)));
            return;
          }
          const d = keyDefault(Object.assign({}, spec, { path: path }), block.profile, entry ? entry.model : '');
          if (d) put(path, d.value);
        });
      }));
      dropClient(name + '.');
      markDirty();
      render();
    }

    // Reset all of the Camera search card: every search key back to its default, as changes waiting for Apply.
    function resetSearch() {
      if (applying || cardBusy(SEARCH)) return;
      search.resetAll([CAMERAS_AREA]);
    }

    // The changes of one camera leave the draft: a rebuild, a removal or a saved profile replaced its file.
    function discardCamera(name) {
      if (isObj(loaded[name]) && isObj(params[name])) params[name] = clone(loaded[name]);
      draft.dropCamera(name);
      dropClient(name + '.');
    }

    // The sentence a rebuild, removal or profile load of a camera with changes waiting adds to its confirm.
    function discardText(name) {
      return camWaits(name) ? ' Changes not applied are discarded.' : '';
    }

    // Reads the camera files again and merges them with the changes waiting.
    async function adoptFile(evs) {
      const seq = ++reqSeq;
      const r = await Sky.api('GET', ROUTES.config);
      if (!r.ok || !mergeConfig(r, evs)) return false;
      noteFiles(r, seq);
      const paths = changedPaths();
      serverErrors = serverErrors.filter((e) => paths.some((p) => matches(p, e.path)));
      syncErrors();
      render();
      return true;
    }

    // Each named camera restarts from its written block, in turn; a refusal ends the run.
    async function restart() {
      const names = waiting.slice();
      for (const name of names) {
        const r = await Sky.api('POST', ROUTES.action(name, 'restart'), {});
        const errs = errorList(r);
        if (errs.length) showErrors(errs);
        if (!r.ok || r.message) log(name + ' restart', r);
        takeWaiting(r);
        if (!r.ok) break;
      }
      renderRestart();
    }

    // Takes the files after the bridge created, rebuilt or renamed a camera file, then shows that camera.
    async function created(name) {
      await adoptFile();
      if (name && cams().indexOf(name) >= 0) select(name);
    }

    // The listed camera configured at an address; '' while none is.
    function heldBy(ip) {
      return cams().find((n) => isObj(params[n]) && params[n].ip === ip) || '';
    }

    // From the model defaults or a listed camera's values; a listed camera's address starts the held-address setup.
    async function addCamera() {
      if (!params) return;
      const ip = ui.addIp.value.trim();
      if (!ip) {
        log('add camera', { ok: false, message: 'refused - address empty. Enter the camera address.' });
        return;
      }
      if (!IPV4_RE.test(ip)) {
        log('add camera', { ok: false, message: 'refused - ' + ip + ' is not an IPv4 address. Enter the camera address.' });
        return;
      }
      const profile = ui.addProfile.value;
      const source = ui.addCopyFrom.value;
      const model = entryOf(profile) ? entryOf(profile).model : profile;
      const name = ui.addName.value.trim() || modelName(params, model);
      const err = nameError(params, name);
      if (err) {
        log('add camera', { ok: false, message: 'refused - ' + err });
        return;
      }
      const holder = heldBy(ip);
      if (holder) {
        ui.addRow.classList.add('hidden');
        openOnboard({ ip: ip, profile: profile, model: model, name: name, holder: holder, proposed: '' });
        return;
      }
      const body = { name: name, profile: profile, ip: ip };
      if (source) body.copy_from = source;
      const r = await Sky.api('POST', ROUTES.cameras, body);
      if (!r.ok || r.message) log('add camera', r);
      if (!r.ok) return;
      ui.addName.value = '';
      ui.addIp.value = '';
      ui.addCopyFrom.value = '';
      ui.addRow.classList.add('hidden');
      await created(name);
    }

    async function removeCamera() {
      const name = selected;
      if (!params || !name) return;
      if (!root.confirm('Remove camera ' + titleOf(name) + '?' + discardText(name))) return;
      const r = await Sky.api('DELETE', ROUTES.camera(name), { confirm: true });
      if (!r.ok || r.message) log('remove camera', r);
      if (!r.ok) return;
      discardCamera(name);
      delete applyLines[name];
      selected = '';
      await adoptFile();
    }

    // The reply of Change model, Reset to defaults and Load preset: the bridge rebuilt the camera file.
    async function rebuilt(name, subject, r) {
      const dropped = r.ok ? droppedKeys(r.body) : [];
      const profile = isObj(params[name]) ? params[name].profile : '';
      if (!r.ok || r.message) log(subject, r);
      if (dropped.length) log(subject, { ok: true, message: 'dropped ' + dropped.map((p) => fieldName(p, schema, profile)).join(', ') });
      errorList(r).forEach((e) => log(subject, errorLine(e)));
      takeWaiting(r);
      if (!r.ok) {
        render();
        return;
      }
      discardCamera(name);
      await adoptFile();
    }

    // The camera model select rebuilds the camera file from the new model's defaults after one confirm.
    function changeModel(name) {
      return async (v) => {
        const block = params[name];
        if (v === undefined || !isObj(block) || v === block.profile) return;
        const model = entryOf(v) && entryOf(v).model ? entryOf(v).model : v;
        if (!root.confirm('Change ' + titleOf(name) + ' to ' + model + '? Settings reset to ' + model +
          ' defaults; name and address kept.' + discardText(name))) {
          render();
          return;
        }
        const r = await Sky.api('POST', ROUTES.cameraModel(name), { profile: v, confirm: true });
        await rebuilt(name, name + ' camera model', r);
      };
    }

    // Reset to defaults rebuilds the camera file from its own model's defaults after one confirm.
    async function resetCamera(name) {
      const block = isObj(params[name]) ? params[name] : {};
      const entry = entryOf(block.profile);
      const model = entry && entry.model ? entry.model : String(block.profile || '');
      if (!root.confirm('Reset ' + titleOf(name) + ' to ' + model + ' defaults? Name and address kept.' +
        discardText(name))) return;
      const r = await Sky.api('POST', ROUTES.cameraReset(name), { confirm: true });
      await rebuilt(name, name + ' reset to defaults', r);
    }

    // The camera answers at another address; following it renames its camera file.
    async function follow(name, ip) {
      const r = await Sky.api('POST', ROUTES.cameraFollow(name), { ip: ip, confirm: true });
      if (!r.ok || r.message) log(name + ' follow', r);
      if (r.ok) await adoptFile();
    }

    // The camera moves to its pinned address after one confirm; the bridge then writes the address to its file.
    async function writePinned(name) {
      const cam = statusCam(name);
      const pin = pinOf(cam);
      if (!pin || !root.confirm('Give ' + titleOf(name) + ' at ' + (cam.ip || '-') + ' the pinned address ' + pin + '?')) return;
      const r = await Sky.api('POST', ROUTES.action(name, 'network'), { ip: pin, confirm: true });
      if (!r.ok || r.message) log(titleOf(name) + ' write pinned address', r);
      if (r.ok) await adoptFile();
    }

    function foundRows(body) {
      let list = body;
      if (isObj(list)) list = list.found || list.cameras || [];
      if (!Array.isArray(list)) return [];
      const byIp = {};
      cams().forEach((n) => { if (isObj(params[n]) && params[n].ip) byIp[params[n].ip] = n; });
      return list.filter((c) => isObj(c) && c.ip).map((c) => ({
        ip: String(c.ip), model: c.model ? String(c.model) : '', profile: c.profile ? String(c.profile) : '',
        // The server's verdict takes precedence: null marks another unit on a listed camera's address.
        listedAs: 'configured_as' in c ? (c.configured_as ? String(c.configured_as) : '') : (byIp[c.ip] || ''),
        // A listed camera's unit answering at another address.
        knownAs: typeof c.known_as === 'string' && cams().indexOf(c.known_as) >= 0 ? c.known_as : '',
        holder: byIp[c.ip] || '',
        name: c.suggested_name ? String(c.suggested_name) : 'cam_' + String(c.ip).split('.').pop(),
        // A camera found on a factory or shared address of a model that takes an address write.
        proposed: c.address_write !== false && typeof c.proposed_ip === 'string' && IPV4_RE.test(c.proposed_ip) ? c.proposed_ip : '',
      })).map((c) => (c.listedAs || c.knownAs ? Object.assign(c, { proposed: '' }) : c));
    }

    // Opens the Add camera row filled with a found camera: its suggested name, model and address, copying nothing.
    function openAdd(c) {
      ui.addRow.classList.remove('hidden');
      if (!c) return;
      ui.addName.value = c.name || '';
      if (c.profile && Array.from(ui.addProfile.options || []).some((o) => o.value === c.profile)) ui.addProfile.value = c.profile;
      ui.addIp.value = c.ip || '';
      ui.addCopyFrom.value = '';
      if (typeof ui.addName.focus === 'function') ui.addName.focus();
    }

    // Listed: the chip; its unit elsewhere: the follow offer; a factory or shared address: setup on the next free one.
    function drawFound() {
      ui.found.textContent = '';
      ui.found.classList.toggle('hidden', !found.length);
      found.forEach((c) => {
        const model = c.model || (entryOf(c.profile) ? entryOf(c.profile).model : c.profile);
        const item = el('li', { class: 'row', 'data-ip': c.ip }, [el('span', { class: 'readout', text: c.ip + (model ? '  ' + model : '') })]);
        if (c.listedAs) {
          item.appendChild(el('span', { class: 'badge', text: 'listed as ' + titleOf(c.listedAs) }));
        } else if (c.knownAs) {
          item.appendChild(el('span', { class: 'badge warn', text: titleOf(c.knownAs) + ' found at ' + c.ip }));
          item.appendChild(el('button', { type: 'button', text: 'Follow', onclick: () => follow(c.knownAs, c.ip) }));
        } else if (c.proposed) {
          item.appendChild(el('button', {
            type: 'button', text: 'Add with address ' + c.proposed, title: pageHelp('found-address') || null,
            onclick: () => openOnboard({ ip: c.ip, profile: c.profile, model: model, name: c.name, holder: c.holder, proposed: c.proposed }),
          }));
        } else {
          item.appendChild(el('button', {
            type: 'button', text: 'Add this camera', title: pageHelp('found-add') || null, onclick: () => openAdd(c),
          }));
        }
        ui.found.appendChild(item);
      });
    }

    // ---- A camera on a held or factory address ------------------------------------------------------------------

    // Steps: ask to power off the others, read the one left with their link paused, write once and check.
    function openOnboard(o) {
      onboard = Object.assign({ step: 'ask', move: '' }, o);
      drawOnboard();
    }

    async function onboardPost(step, body) {
      const r = await Sky.api('POST', ROUTES.onboard(step), body || {});
      if (!r.ok || r.message) log('add camera ' + step, r);
      return r;
    }

    async function onboardStart() {
      const r = await onboardPost('start', { ip: onboard.ip, profile: onboard.profile });
      if (!onboard || !r.ok) return;
      onboard.step = 'read';
      if (typeof r.proposed_ip === 'string' && IPV4_RE.test(r.proposed_ip)) onboard.proposed = r.proposed_ip;
      drawOnboard();
    }

    async function onboardRead() {
      const r = await onboardPost('probe', { ip: onboard.ip });
      if (!onboard || !r.ok) return;
      onboard.step = 'write';
      if (r.model) onboard.model = String(r.model);
      if (r.profile) onboard.profile = String(r.profile);
      drawOnboard();
    }

    async function onboardWrite(nameIn, ipIn, moveIn) {
      const move = moveIn ? moveIn.value : '';
      const name = move || nameIn.value.trim() || modelName(params, onboard.model);
      const to = ipIn.value.trim();
      if (!IPV4_RE.test(to)) {
        log('add camera', { ok: false, message: 'refused - ' + (to ? to + ' is not an IPv4 address' : 'address empty') + '. Enter the new address.' });
        return;
      }
      if (!move) {
        const err = nameError(params, name);
        if (err) {
          log('add camera', { ok: false, message: 'refused - ' + err });
          return;
        }
      }
      const who = move ? titleOf(move) : 'the ' + (onboard.model ? onboard.model + ' ' : 'camera ');
      if (!root.confirm('Give ' + who + (move ? ' ' : '') + 'at ' + onboard.ip + ' the address ' + to + '?')) return;
      const r = await onboardPost('commit', { ip: onboard.ip, new_ip: to, name: name, profile: onboard.profile, move: move, confirm: true });
      if (!r.ok) return;
      onboard = null;
      drawOnboard();
      await created(typeof r.name === 'string' && r.name ? r.name : name);
    }

    async function onboardCancel() {
      const started = onboard && onboard.step !== 'ask';
      onboard = null;
      drawOnboard();
      if (started) await onboardPost('cancel', {});
    }

    function drawOnboard() {
      const box = ui.onboard;
      box.textContent = '';
      box.classList.toggle('hidden', !onboard);
      if (!onboard) return;
      const o = onboard;
      const what = (o.model ? o.model + ' ' : 'camera ') + 'at ' + o.ip;
      const lines = ['Set up the ' + what + ' on a new address.',
        'Power off every other camera at ' + o.ip + '.'];
      lines.forEach((t) => box.appendChild(el('p', { text: t })));
      const actions = [];
      if (o.step === 'ask') actions.push(el('button', { type: 'button', class: 'primary', text: 'Continue', onclick: onboardStart }));
      if (o.step === 'read') actions.push(el('button', { type: 'button', class: 'primary', text: 'Read the camera', onclick: onboardRead }));
      if (o.step === 'write') {
        const nameIn = el('input', { type: 'text', 'aria-label': 'Name of the new camera' });
        nameIn.value = o.name || '';
        typed(nameIn, { type: 'str', example: pageExample('add-name') });
        const ipIn = el('input', { type: 'text', 'aria-label': 'New address of the camera' });
        ipIn.value = o.proposed || '';
        typed(ipIn, { type: 'ip', example: (specOf(schema, 'ip') || {}).example });
        let moveIn = null;
        const fields = [];
        if (o.holder) {
          moveIn = el('select', { 'aria-label': 'Camera to move' });
          SkyUI.fillSelect(moveIn, [{ value: '', text: 'the new camera' }, { value: o.holder, text: titleOf(o.holder) }], o.move || '');
          fields.push(el('label', { class: 'inline' }, ['Camera to move', moveIn]));
        }
        fields.push(el('label', { class: 'inline' }, ['Name', nameIn]), el('label', { class: 'inline' }, ['New address', ipIn]));
        box.appendChild(el('div', { class: 'row' }, fields));
        actions.push(el('button', { type: 'button', class: 'primary', text: 'Write the address', onclick: () => onboardWrite(nameIn, ipIn, moveIn) }));
      }
      actions.push(el('button', { type: 'button', text: 'Cancel', onclick: onboardCancel }));
      box.appendChild(el('div', { class: 'row' }, actions));
    }

    async function discover() {
      ui.found.textContent = '';
      ui.found.classList.add('hidden');
      const r = await Sky.api('POST', ROUTES.discover, {});
      if (!r.ok || r.message) log('discover', r);
      if (!r.ok) {
        ui.found.textContent = '';
        ui.found.classList.add('hidden');
        return;
      }
      found = foundRows(r.body);
      drawFound();
    }

    function download(url) {
      const a = el('a', { href: url, download: '' });
      document.body.appendChild(a);
      a.click();
      a.remove();
    }

    // A refusal of a reply as one log line: the field it names, then its message.
    function errorLine(e) {
      return { ok: false, message: (e.path ? shownPath(e.path) + '  ' : '') + e.message };
    }

    function logReply(subject, r) {
      log(subject, r);
      errorList(r).forEach((e) => log(subject, errorLine(e)));
    }

    // The Profiles part, last in the Cameras area: a saved profile contains a camera's block under a name.
    function drawPresets() {
      const box = ui.presetBox;
      box.textContent = '';
      // Saved profiles dropped here are stored, several at once.
      const drop = el('div', { class: 'fw-drop', id: 'profiles-drop', text: pageLabel('profiles-drop', 'Drop saved profiles here'), title: pageHelp('profiles-drop') || null });
      dropTarget(drop, importFiles);
      box.appendChild(drop);
      const nameIn = el('input', { type: 'text', 'aria-label': 'Name of the new saved profile', title: pageHelp('profile-name') || null });
      typed(nameIn, { type: 'str', example: pageExample('profile-name') });
      const addr = el('input', { type: 'checkbox', 'aria-label': 'Include address' });
      box.appendChild(el('div', { class: 'row preset-save' }, [
        el('label', { class: 'inline', title: pageHelp('profile-name') || null }, ['Name', nameIn]),
        el('label', { class: 'inline', title: pageHelp('include_address') || null }, [addr, 'Include address']),
        el('button', { type: 'button', text: 'Save as', title: pageHelp('save-as') || null, disabled: !selected, onclick: () => savePreset(nameIn, addr) }),
      ]));
      Array.from(picks).forEach((n) => { if (!presets.some((p) => p.name === n)) picks.delete(n); });
      if (!presets.length) return;
      box.appendChild(el('ul', { class: 'preset-list' }, presets.map((p) => {
        const pick = el('input', { type: 'checkbox', checked: picks.has(p.name), 'aria-label': 'Select ' + p.name + ' for download' });
        pick.addEventListener('change', () => {
          if (pick.checked) picks.add(p.name);
          else picks.delete(p.name);
        });
        return el('li', { class: 'row', 'data-preset': p.name }, [
          pick,
          el('span', { class: 'readout', text: presetText(p) }),
          el('button', { type: 'button', text: 'Load', 'aria-label': 'Load ' + p.name + ' into ' + selected, onclick: () => loadPreset(p.name, false) }),
          el('button', { type: 'button', text: 'Load with address', 'aria-label': 'Load ' + p.name + ' with its address into ' + selected, onclick: () => loadPreset(p.name, true) }),
          el('button', { type: 'button', text: 'Download', 'aria-label': 'Download ' + p.name, onclick: () => download(ROUTES.presetFile(p.name)) }),
          el('button', { type: 'button', text: 'Delete', class: 'danger', 'aria-label': 'Delete ' + p.name, onclick: () => deletePreset(p.name) }),
        ]);
      })));
      box.appendChild(el('div', { class: 'row' }, [
        el('button', { type: 'button', text: 'Download all', onclick: () => download(ROUTES.presetsZip) }),
        el('button', { type: 'button', text: 'Download selected', onclick: downloadPicked }),
      ]));
    }

    async function listPresets() {
      const r = await Sky.api('GET', ROUTES.presets);
      if (!r.ok) log('profiles', r);
      presets = r.ok ? presetRows(r.body) : [];
      drawPresets();
    }

    function downloadPicked() {
      const names = presets.map((p) => p.name).filter((n) => picks.has(n));
      if (!names.length) {
        log('download', { ok: false, message: 'refused - no saved profile selected. Tick one or more.' });
        return;
      }
      download(ROUTES.presetsZip + '?names=' + names.map(encodeURIComponent).join(','));
    }

    async function savePreset(nameIn, addr) {
      const name = nameIn.value.trim();
      if (!params || !selected) return;
      if (!name) {
        log('save profile', { ok: false, message: 'refused - name empty. Type a profile name.' });
        return;
      }
      if (refusedInForm('save profile')) return;
      const body = { name: name, camera: selected, block: presetBlock(params[selected]), include_address: !!addr.checked };
      let r = await Sky.api('POST', ROUTES.presets, body);
      if (!r.ok && (r.status === 409 || (r.body && r.body.exists))) {
        if (!root.confirm('Saved profile ' + name + ' exists. Replace it?')) return;
        r = await Sky.api('POST', ROUTES.presets, Object.assign({ overwrite: true }, body));
      }
      if (!r.ok || r.message) logReply('save profile ' + name, r);
      if (!r.ok) return;
      nameIn.value = '';
      await listPresets();
    }

    // Load preset copies the saved profile into the camera file; the bridge fits it to the camera's model.
    async function loadPreset(name, include) {
      if (!params || !selected) return;
      const cam = selected;
      if (camWaits(cam) && !root.confirm('Load saved profile ' + name + ' into ' + titleOf(cam) + '?' + discardText(cam))) return;
      const r = await Sky.api('POST', ROUTES.cameraPreset(cam), { preset: name, include_address: include });
      const subject = 'load ' + name + ' into ' + cam;
      const dropped = r.ok ? droppedKeys(r.body) : [];
      const errs = errorList(r);
      if (!r.ok) {
        logReply(subject, r);
        return;
      }
      const profile = isObj(params[cam]) ? params[cam].profile : '';
      if (dropped.length) log(subject, { ok: true, message: 'dropped ' + dropped.map((p) => fieldName(p, schema, profile)).join(', ') });
      errs.forEach((e) => log(subject, errorLine(e)));
      takeWaiting(r);
      discardCamera(cam);
      await adoptFile();
      serverErrors = serverErrors.filter((e) => errorCamera(params, e.path) !== cam).concat(errs);
      syncErrors();
    }

    async function deletePreset(name) {
      if (!root.confirm('Delete saved profile ' + name + '?')) return;
      const r = await Sky.api('DELETE', ROUTES.preset(name), { confirm: true });
      if (!r.ok || r.message) log('delete profile ' + name, r);
      if (r.ok) await listPresets();
    }

    function base64(buf) {
      const bytes = new Uint8Array(buf);
      let s = '';
      for (let i = 0; i < bytes.length; i += 0x8000) s += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000));
      return root.btoa(s);
    }

    // The {files: [{name, ...}]} form carries the file name, which names a profile that contains none of its own.
    async function importBody(f, type) {
      const entry = { name: f.name };
      if (type === IMPORT_TYPES.zip) entry.base64 = base64(await f.arrayBuffer());
      else entry.text = await f.text();
      return { files: [entry] };
    }

    async function importFiles(picked) {
      let stored = 0;
      let cameras = 0;
      for (const f of picked) {
        const type = importType(f.name);
        if (!type) {
          log('import ' + f.name, { ok: false, message: 'refused - not .yaml, .yml, .json or .zip' });
          continue;
        }
        let r;
        try {
          r = await Sky.api('POST', ROUTES.presetsImport, await importBody(f, type));
        } catch (e) {
          r = { ok: false, message: 'refused - unreadable: ' + (e && e.message ? e.message : e) + '. Drop the file again.' };
        }
        const out = importOutcome(r, shownPath);
        out.lines.filter((l) => !l.ok || l.message).forEach((l) => log('import ' + f.name + (l.part ? ' ' + l.part : ''), l));
        stored += out.stored;
        cameras += out.cameras.length;
      }
      if (stored) await listPresets();
      if (cameras) await adoptFile();
    }

    // Firmware of the selected camera sits at the end of the page; its state resets on every camera change.
    const FIRMWARE_POLL_MS = 1000;
    let fw = null;

    function fwLog(subject, reply, camera) {
      const msg = reply && reply.message ? Sky.withoutSubject(reply.message, camera) : '';
      log(subject, Object.assign({}, reply, { message: msg }));
    }

    // The section shows for a selected camera, each card only where the model has that image.
    function showFirmware() {
      const block = selected && params && isObj(params[selected]) ? params[selected] : null;
      const set = block && schema ? capsOf(schema, block.profile) : null;
      const holds = (expr) => !set || Sky.hasCap(set, expr);
      const camera = !!block && holds('tag:VER');
      const gimbal = !!block && holds(GIMBAL_FIRMWARE_CAP);
      ui.fwCardCamera.classList.toggle('hidden', !camera);
      ui.fwCardGimbal.classList.toggle('hidden', !gimbal);
      ui.firmwareSection.classList.toggle('hidden', !(camera || gimbal));
      if (!fw || fw.camera !== selected) {
        if (fw && fw.timer !== null) clearInterval(fw.timer);
        fw = selected ? { camera: selected, view: null, busy: false, loading: false, checking: false, timer: null,
          picked: {} } : null;
        if (fw && ui.firmwareSection.open && (camera || gimbal)) loadFirmware();
      }
      renderFirmware();
    }

    function firmwareResult(ok, text) {
      ui.firmwareResult.className = 'readout ' + (ok ? 'ok' : 'refusal');
      ui.firmwareResult.textContent = text;
    }

    // The row selected in a card: the selection while it is still listed, else the default of the card.
    function fwPick(f, part) {
      const own = f.picked[part.kind];
      if (own && part.versions.some((r) => r.id === own)) return own;
      return fwDefaultPick(part);
    }

    function renderFirmware() {
      const f = fw;
      FIRMWARE_KINDS.forEach(([kind]) => {
        const card = ui.fwCards[kind];
        card.versions.textContent = '';
        card.hint.textContent = '';
        if (!f || !f.view) {
          card.installed.textContent = '';
          card.latest.textContent = '';
          card.flash.disabled = true;
          return;
        }
        const part = f.view.parts.find((x) => x.kind === kind);
        const lines = fmtFirmwarePart(part, f.view, f.checking);
        card.installed.textContent = lines.installed;
        card.latest.textContent = lines.latest;
        const pick = fwPick(f, part);
        part.versions.forEach((row) => {
          const radio = el('input', { type: 'radio', name: 'fw-version-' + kind, value: row.id, checked: row.id === pick,
            'aria-label': 'Version ' + fmtFirmwareVersion(row) });
          radio.addEventListener('change', () => {
            if (!radio.checked) return;
            f.picked[kind] = row.id;
            renderFirmware();
          });
          card.versions.appendChild(el('li', { class: row.installed ? 'installed' : '' },
            [el('label', { class: 'inline' }, [radio, fmtFirmwareVersion(row)])]));
        });
        card.hint.textContent = fmtFirmwareHint(part);
        card.flash.disabled = !!f.busy || !pick;
      });
      ui.firmwareUpload.disabled = !!(f && f.busy);
    }

    // Reads the status; false when the reply failed or the camera changed meanwhile.
    async function readFirmwareStatus(f) {
      const reply = await Sky.api('GET', FIRMWARE_ROUTES.status(f.camera));
      if (f !== fw) return false;
      if (!reply.ok) {
        fwLog(titleOf(f.camera) + ' firmware', reply, f.camera);
        firmwareResult(false, reply.message || 'firmware status failed. Reopen this section.');
        return false;
      }
      f.view = firmwareView(reply);
      return true;
    }

    // The server is read again after the status, so Latest shows the last check; never while a flash runs.
    async function checkFirmware(f) {
      if (f.busy || f.checking) return;
      f.checking = true;
      renderFirmware();
      const reply = await Sky.api('POST', FIRMWARE_ROUTES.check(f.camera), {});
      if (f !== fw) return;
      f.checking = false;
      if (reply.ok) f.view = firmwareView(reply);
      else fwLog(titleOf(f.camera) + ' firmware check', reply, f.camera);
      renderFirmware();
    }

    async function loadFirmware() {
      const f = fw;
      if (!f || f.loading) return;
      f.loading = true;
      renderFirmware();
      const read = await readFirmwareStatus(f);
      if (f !== fw) return;
      f.loading = false;
      if (read && f.view.busy && !f.busy) showFirmwareProgress(f, { running: true, value: 0, text: '' });
      renderFirmware();
      if (!read) return;
      const prog = await Sky.api('GET', FIRMWARE_ROUTES.progress(f.camera));
      if (f !== fw) return;
      const p = prog.ok ? firmwareProgress(prog) : null;
      // A finished job seen on load is the result of an earlier flash, not of a flash from this page.
      if (p && !p.running && !f.timer && p.text) firmwareResult(p.ok, p.text);
      if (p && p.running) showFirmwareProgress(f, p);
      checkFirmware(f);
    }

    function showFirmwareProgress(f, p) {
      if (p.running) {
        f.busy = true;
        ui.firmwareProgress.classList.remove('hidden');
        ui.firmwareProgress.value = String(p.value);
        firmwareResult(true, p.text);
        if (f.timer === null) f.timer = setInterval(() => pollFirmware(f), FIRMWARE_POLL_MS);
        renderFirmware();
        return;
      }
      const finished = f.busy;
      f.busy = false;
      if (f.timer !== null) {
        clearInterval(f.timer);
        f.timer = null;
      }
      ui.firmwareProgress.value = String(p.value);
      ui.firmwareProgress.classList.toggle('hidden', !(p.ok && p.value === 100));
      if (finished || p.text) firmwareResult(p.ok, p.text || (p.ok ? '' : 'flash failed'));
      renderFirmware();
      // The camera is read again after a flash so the section shows the version it now reports.
      if (finished) loadFirmware();
    }

    async function pollFirmware(f) {
      if (f !== fw) return;
      const reply = await Sky.api('GET', FIRMWARE_ROUTES.progress(f.camera));
      if (f !== fw || !reply.ok) return;
      showFirmwareProgress(f, firmwareProgress(reply));
    }

    // A bridge refusal is read again before it refuses: the vehicle may have disarmed since the status.
    async function firmwareRefusal(f) {
      const local = firmwarePushRefusal(statusCam(f.camera), f.busy, '');
      if (local) return local;
      if (f.view && f.view.pushRefusal) {
        if (!(await readFirmwareStatus(f))) return f === fw ? ui.firmwareResult.textContent : 'camera changed';
        renderFirmware();
      }
      return firmwarePushRefusal(statusCam(f.camera), f.busy || (f.view && f.view.busy), f.view ? f.view.pushRefusal : '');
    }

    // Installs the version selected in a card, older, newer or the same, after one confirmation naming the direction.
    async function flashFirmware(kind) {
      const f = fw;
      if (!f) return;
      const part = f.view ? f.view.parts.find((p) => p.kind === kind) : null;
      if (!part || !part.installed) {
        firmwareResult(false, 'flash refused - installed version not read. Reopen this section.');
        return;
      }
      const row = part.versions.find((r) => r.id === fwPick(f, part));
      if (!row) {
        firmwareResult(false, 'flash refused - no version selected. Select a version.');
        return;
      }
      const refusal = await firmwareRefusal(f);
      if (f !== fw) return;
      if (refusal) {
        firmwareResult(false, refusal);
        return;
      }
      const cam = statusCam(f.camera);
      const model = (cam && cam.model) || (f.view && f.view.model) || '';
      const profile = (cam && cam.profile) || (isObj(params[f.camera]) ? params[f.camera].profile : '');
      if (!root.confirm(firmwareConfirm(f.camera, model, row, part.installed, profile))) return;
      f.busy = true;
      renderFirmware();
      const reply = await Sky.api('POST', FIRMWARE_ROUTES.flash(f.camera), { image: row.id,
        confirm: { name: row.name, version: row.version } });
      if (!reply.ok || reply.message) fwLog(titleOf(f.camera) + ' firmware flash', reply, f.camera);
      if (f !== fw) return;
      if (!reply.ok) {
        f.busy = false;
        ui.firmwareProgress.classList.add('hidden');
        firmwareResult(false, reply.message || 'flash refused. Reopen this section, then flash again.');
        renderFirmware();
        return;
      }
      const p = firmwareProgress(reply);
      showFirmwareProgress(f, p.running ? p : { running: true, value: 0, text: '' });
    }

    // An upload stores the file and installs nothing: the card that lists it selects it for Flash.
    async function uploadFirmware(dropped) {
      const f = fw;
      if (!f) return;
      const file = dropped || (ui.firmwareFile.files && ui.firmwareFile.files[0]);
      if (!file) {
        firmwareResult(false, 'upload refused - no file chosen. Choose a firmware file.');
        return;
      }
      const max = f.view && f.view.uploadMax;
      if (max && file.size > max) {
        firmwareResult(false, 'upload refused - ' + file.name + ' is ' + Sky.fmtBytes(file.size) + ', limit ' + Sky.fmtBytes(max) + '. Choose a firmware file.');
        return;
      }
      if (f.busy) {
        firmwareResult(false, 'upload refused - flash in progress. Wait for the result line.');
        return;
      }
      const reply = await Sky.api('POST', FIRMWARE_ROUTES.upload(f.camera), file, 'application/octet-stream', { 'X-Filename': encodeURIComponent(file.name) });
      if (!reply.ok || reply.message) fwLog(titleOf(f.camera) + ' firmware upload', reply, f.camera);
      if (f !== fw) return;
      const row = reply.image;
      if (!reply.ok || !row || !row.id || !FIRMWARE_KINDS.some(([k]) => k === row.kind)) {
        firmwareResult(false, reply.message || 'upload failed. Choose the file again, then upload.');
        return;
      }
      const what = row.kind + ' firmware ' + String(row.version || '');
      if (await readFirmwareStatus(f)) {
        const part = f.view.parts.find((p) => p.kind === row.kind);
        const listed = part.versions.find((r) => r.id === String(row.id) || r.version === String(row.version || ''));
        if (listed) {
          f.picked[row.kind] = listed.id;
          firmwareResult(true, '');
        } else {
          firmwareResult(true, what + ' stored, not listed for this camera');
        }
      }
      renderFirmware();
    }

    function bindFirmware() {
      ui.fwCards = {};
      FIRMWARE_KINDS.forEach(([kind]) => {
        ui.fwCards[kind] = { installed: $('fw-' + kind + '-installed'), latest: $('fw-' + kind + '-latest'),
          versions: $('fw-' + kind + '-versions'), hint: $('fw-' + kind + '-hint'), flash: $('firmware-flash-' + kind) };
        ui.fwCards[kind].flash.addEventListener('click', () => flashFirmware(kind));
      });
      // Opening the section reads the installed versions, then the server.
      ui.firmwareSection.addEventListener('toggle', () => {
        if (ui.firmwareSection.open && fw && !fw.busy) loadFirmware();
      });
      ui.firmwareUpload.addEventListener('click', () => uploadFirmware(null));
      dropTarget(ui.firmwareDrop, (files) => uploadFirmware(files[0]));
      renderFirmware();
    }

    function boot() {
      ['cameras', 'errors', 'errors-panel', 'found', 'onboard', 'add-row', 'add-name', 'add-profile', 'add-ip',
        'add-copy-from', 'log', 'camera-list', 'search-section', 'search-body', 'search-readback',
        'firmware-section', 'firmware-drop', 'firmware-file', 'fw-card-camera', 'fw-card-gimbal',
        'firmware-upload', 'firmware-progress', 'firmware-result'].forEach((id) => {
        ui[id.replace(/-([a-z])/g, (m, ch) => ch.toUpperCase())] = $(id);
      });
      ui.presetBox = $('profiles-body');
      ui.restart = $('btn-restart');
      ui.discard = $('btn-discard');
      ui.applySearch = $('btn-apply-search');
      ui.discardSearch = $('btn-discard-search');
      ui.resetAllSearch = $('btn-reset-all-search');
      ui.remove = $('btn-remove');
      log = Sky.makeLog(ui.log);
      search = nodeEditor(log, () => {
        drawSearch();
        renderList();
      }, draft, null, () => cardBusy(SEARCH));
      SkyUI.bindSections(document, 'config');
      $('btn-add-open').addEventListener('click', () => openAdd(null));
      $('btn-add-cancel').addEventListener('click', () => ui.addRow.classList.add('hidden'));
      $('btn-add').addEventListener('click', addCamera);
      ui.remove.addEventListener('click', removeCamera);
      $('btn-discover').addEventListener('click', discover);
      ui.restart.addEventListener('click', restart);
      ui.discard.addEventListener('click', discard);
      ui.applySearch.addEventListener('click', () => apply(SEARCH));
      ui.discardSearch.addEventListener('click', discardSearch);
      ui.resetAllSearch.addEventListener('click', resetSearch);
      bindLeave(ui.log, hasDraft);
      bindFirmware();
      load();
      loadSearch();
      refreshStatus();
      root.setInterval(refreshStatus, STATUS_PERIOD_MS);
      onFleetChange(takeFleetChange);
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', boot);
    else boot();
  }

  if (document.getElementById('node-root')) nodePage();
  else if (document.getElementById('config-root')) configPage();
})(typeof window !== 'undefined' ? window : globalThis);
