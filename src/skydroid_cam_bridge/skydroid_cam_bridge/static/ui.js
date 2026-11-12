(function (root) {
  'use strict';

  const PREFIX = 'skydroid.';

  function storage() {
    try {
      return root.localStorage || null;
    } catch (e) {
      return null;
    }
  }

  function load(key, fallback) {
    try {
      const s = storage();
      const v = s ? s.getItem(PREFIX + key) : null;
      return v === null || v === undefined ? fallback : JSON.parse(v);
    } catch (e) {
      return fallback;
    }
  }

  function save(key, value) {
    try {
      const s = storage();
      if (s) s.setItem(PREFIX + key, JSON.stringify(value));
    } catch (e) {
      /* private windows and blocked storage throw; the page works without stored settings */
    }
  }

  function el(tag, attrs, children) {
    return root.Sky.el(tag, attrs, children);
  }

  function section(opts) {
    const key = 'open.' + opts.page + '.' + opts.id;
    const title = el('span', { class: 'section-title', text: opts.title, title: opts.help || null });
    const body = el('div', { class: 'section-body' }, opts.children || []);
    const node = el('details', {
      class: 'section' + (opts.cls ? ' ' + opts.cls : ''), 'data-section': opts.id,
      open: !!load(key, !!opts.open),
    }, [el('summary', null, [title]), body]);
    node.addEventListener('toggle', () => save(key, !!node.open));
    return {
      node: node,
      body: body,
      setTitle: (text) => { title.textContent = text; },
      open: (on) => {
        node.open = !!on;
        save(key, !!on);
      },
    };
  }

  function bindSections(scope, page) {
    scope.querySelectorAll('details[data-section]').forEach((d) => {
      const key = 'open.' + page + '.' + d.getAttribute('data-section');
      d.open = !!load(key, !!d.open);
      d.addEventListener('toggle', () => save(key, !!d.open));
    });
  }

  function fillSelect(select, items, value) {
    const keep = value !== undefined ? value : select.value;
    const key = JSON.stringify(items);
    // Rebuilding the options of an open drop-down closes it, and status arrives twice a second.
    if (select.dataset.items !== key) {
      select.textContent = '';
      items.forEach((it) => select.appendChild(el('option', { value: it.value, text: it.text !== undefined ? it.text : it.value })));
      select.dataset.items = key;
    }
    if (items.some((it) => it.value === keep)) select.value = keep;
    else if (items.length) select.value = items[0].value;
    return select;
  }

  function has(obj, key) {
    return Object.prototype.hasOwnProperty.call(obj, key);
  }

  // 'warm_fluorescent' reads 'Warm fluorescent'; '2k' and '720p' are unchanged.
  function plainText(value) {
    const s = String(value).replace(/[_.]+/g, ' ').trim();
    return s.charAt(0).toUpperCase() + s.slice(1);
  }

  // Display text of one value: the name the schema or the bridge gives it, never a bare code.
  function valueText(value, labels) {
    if (labels && typeof labels === 'object' && has(labels, String(value))) return String(labels[String(value)]);
    return plainText(value);
  }

  // Characters each input kind takes; a minus sign only where the field takes negative values.
  const KIND_CHARS = { whole: '0-9', decimal: '0-9.', ip: '0-9.' };
  const KINDS = ['whole', 'decimal', 'ip', 'text'];

  function kindPattern(kind, signed) {
    const chars = KIND_CHARS[kind];
    return chars ? new RegExp('^[' + chars + (signed ? '\\-' : '') + ']*$') : null;
  }

  // Whether text typed or pasted into an input of the kind is accepted; text accepts anything.
  function accepts(kind, text, signed) {
    const re = kindPattern(kind, !!signed);
    return !re || re.test(String(text));
  }

  // A keystroke or a paste outside the kind is refused before it reaches the field.
  function acceptOnly(input, kind, opts) {
    const signed = !!(opts && opts.signed);
    input.dataset.accepts = KINDS.indexOf(kind) >= 0 ? kind : 'text';
    if (signed) input.dataset.signed = '1';
    const re = kindPattern(kind, signed);
    if (!re) return input;
    if (!signed) input.setAttribute('inputmode', kind === 'whole' ? 'numeric' : 'decimal');
    input.addEventListener('beforeinput', (ev) => {
      const pasted = ev.dataTransfer && typeof ev.dataTransfer.getData === 'function' ? ev.dataTransfer.getData('text/plain') : '';
      const text = typeof ev.data === 'string' ? ev.data : pasted;
      if (text && !re.test(text)) ev.preventDefault();
    });
    return input;
  }

  // An example entry shows greyed above the field while it has focus.
  function example(input, text) {
    const shown = text === undefined || text === null ? '' : String(text);
    input.dataset.example = shown;
    if (input.dataset.exampleBound) return input;
    input.dataset.exampleBound = '1';
    let tip = null;
    input.addEventListener('focus', () => {
      if (!input.dataset.example || !input.parentNode) return;
      if (!tip) tip = el('span', { class: 'example', 'aria-hidden': 'true' });
      tip.textContent = 'Example ' + input.dataset.example;
      if (tip.parentNode !== input.parentNode) input.parentNode.insertBefore(tip, input);
      tip.classList.remove('hidden');
    });
    input.addEventListener('blur', () => {
      if (tip) tip.classList.add('hidden');
    });
    return input;
  }

  // An on and off checkbox drawn as a switch: the switch role and its checked state stay in step with the box.
  function toggle(input) {
    input.setAttribute('role', 'switch');
    input.classList.add('toggle');
    setToggle(input, input.indeterminate ? null : !!input.checked);
    if (!input.dataset.toggleBound) {
      input.dataset.toggleBound = '1';
      input.addEventListener('change', () => setToggle(input, !!input.checked));
    }
    return input;
  }

  // Sets a switch on, off, or mixed (null) while its state is not known.
  function setToggle(input, on) {
    const mixed = on === null || on === undefined;
    input.indeterminate = mixed;
    if (!mixed) input.checked = !!on;
    input.setAttribute('aria-checked', mixed ? 'mixed' : on ? 'true' : 'false');
    return input;
  }

  // 'C12' for a camera without a name of its own (none, or the model or profile id in any case), else 'Nose (C12)'.
  function cameraLabel(name, model, profile) {
    const n = String(name || '').trim();
    const m = String(model || '').trim();
    const same = (x) => !!x && String(x).trim().toLowerCase() === n.toLowerCase();
    if (!m) return n;
    if (!n || same(m) || same(profile)) return m;
    return n + ' (' + m + ')';
  }

  // The browser never reopens a stream the server closed, as on a 503, and a dead link reports no error.
  const EVENTS_RETRY_MS = 3000;
  const EVENTS_SILENCE_MS = 5000;
  const EVENTS_WATCH_MS = 1000;

  // handlers.status and .cfg take event data; .lost runs once on an error or silence, .restored on the next event.
  function events(url, handlers, opts) {
    if (typeof root.EventSource === 'undefined') return;
    const h = handlers || {};
    const reopenMs = opts && opts.reopenMs > 0 ? opts.reopenMs : EVENTS_SILENCE_MS;
    let es = null;
    let lastAt = 0;
    let lost = false;
    const lose = () => {
      if (lost) return;
      lost = true;
      if (h.lost) h.lost();
    };
    const take = (name, data) => {
      lastAt = Date.now();
      if (lost) {
        lost = false;
        if (h.restored) h.restored();
      }
      if (h[name]) h[name](data);
    };
    const open = () => {
      if (es && typeof es.close === 'function') es.close();
      const source = new root.EventSource(url);
      es = source;
      lastAt = Date.now();
      ['status', 'cfg'].forEach((name) => source.addEventListener(name, (ev) => {
        if (source === es) take(name, ev.data);
      }));
      source.addEventListener('error', () => {
        if (source !== es) return;
        lose();
        // readyState 2 is CLOSED.
        if (source.readyState === 2 && typeof root.setTimeout === 'function') {
          root.setTimeout(() => {
            if (source === es) open();
          }, EVENTS_RETRY_MS);
        }
      });
    };
    const watch = () => {
      if (Date.now() - lastAt < reopenMs) return;
      lose();
      open();
    };
    open();
    if (typeof root.setInterval === 'function') root.setInterval(watch, EVENTS_WATCH_MS);
  }

  // Mobile Safari sets no :active on a touch hold; the pressed class marks every pointer hold.
  function pressHighlight(doc) {
    let held = null;
    const release = () => {
      if (held) held.classList.remove('pressed');
      held = null;
    };
    doc.addEventListener('pointerdown', (ev) => {
      release();
      const b = ev.target && ev.target.closest ? ev.target.closest('button') : null;
      if (!b || b.disabled) return;
      held = b;
      b.classList.add('pressed');
    }, true);
    ['pointerup', 'pointercancel'].forEach((t) => doc.addEventListener(t, release, true));
    return doc;
  }

  const UI = { load, save, section, bindSections, fillSelect, plainText, valueText,
    accepts, acceptOnly, example, toggle, setToggle, pressHighlight, cameraLabel, events, EVENTS_RETRY_MS };

  if (root.document && typeof root.document.addEventListener === 'function') pressHighlight(root.document);
  if (typeof module !== 'undefined' && module.exports) module.exports = UI;
  root.SkyUI = UI;
})(typeof window !== 'undefined' ? window : globalThis);
