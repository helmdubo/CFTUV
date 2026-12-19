(() => {
  'use strict';
  const data = JSON.parse(document.getElementById('snapshot').textContent);
  const strands = new Map(data.lattice.edges.map(e => [e.id, e]));
  const nodes = new Map(data.nodes.map(n => [n.id, n]));
  const incoming = new Map(), outgoing = new Map();
  for (const e of data.edges) {
    if (!incoming.has(e.target)) incoming.set(e.target, []);
    if (!outgoing.has(e.source)) outgoing.set(e.source, []);
    incoming.get(e.target).push({id: e.source, role: e.role});
    outgoing.get(e.source).push({id: e.target, role: e.role});
  }
  const icons = {
    logo: 'M3 7 12 2l9 5v10l-9 5-9-5Z M3 7l9 5 9-5M12 12v10M7.5 4.5l9 5v5L12 17l-4.5-2.5v-5l9-5',
    mesh: 'M3 6l11-3 7 8-4 10-12-3Z M3 6l8 6 10-1M11 12l6 9M14 3l-3 9-6 6',
    search: 'M17 10a7 7 0 1 0-14 0 7 7 0 1 0 14 0M15 15l6 6',
    quilt: 'M12 2l10 5-10 5L2 7ZM2 12l10 5 10-5M2 17l10 5 10-5',
    back: 'M19 12H5m6-6-6 6 6 6', forward: 'M5 12h14m-6-6 6 6-6 6',
    close: 'M6 6l12 12M6 18 18 6', plus: 'M5 12h14M12 5v14', minus: 'M5 12h14',
    fit: 'M3 9V4h5m8 0h5v5m0 6v5h-5m-8 0H3v-5M8 9h8v6H8Z',
    locate: 'M12 2v5m0 10v5M2 12h5m10 0h5M20 12a8 8 0 1 1-16 0 8 8 0 1 1 16 0',
    context: 'M10 14a5 5 0 0 0 7 0l3-3a5 5 0 0 0-7-7l-2 2m3 4a5 5 0 0 0-7 0l-3 3a5 5 0 0 0 7 7l2-2',
    attempts: 'M3 4v6h6M3 10a9 9 0 1 1 2 8M12 7v6l3 2',
    save: 'M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5',
    left: 'M3 4h18v16H3ZM9 4v16', right: 'M3 4h18v16H3ZM15 4v16',
    inspect: 'M4 6h6m4 0h6M4 12h10m4 0h2M4 18h3m4 0h9M10 4v4h4V4ZM14 10v4h4v-4ZM7 16v4h4v-4Z',
  };
  function add(parent, tag, cls = '', text) {
    const item = document.createElement(tag);
    if (cls) item.className = cls;
    if (text !== undefined) item.textContent = text;
    parent.append(item);
    return item;
  }
  function svg(parent, tag, attrs, text) {
    const item = document.createElementNS('http://www.w3.org/2000/svg', tag);
    for (const [key, value] of Object.entries(attrs)) item.setAttribute(key, value);
    if (text !== undefined) item.textContent = text;
    parent.append(item);
    return item;
  }
  function icon(parent, name) {
    const box = svg(parent, 'svg', {class: 'icon', viewBox: '0 0 24 24', 'aria-hidden': true});
    svg(box, 'path', {d: icons[name]});
  }
  function button(parent, name, title, action, label) {
    const b = add(parent, 'button');
    b.title = title;
    b.setAttribute('aria-label', title);
    if (name) icon(b, name);
    if (label) add(b, 'span', 'truncate', label);
    b.onclick = action;
    return b;
  }
  const readable = s => String(s ?? '').replaceAll('_', ' ');
  function tone(n) {
    const state = strands.get(n.id)?.state;
    if (state) return state === 'CUT' ? 'amber' : state === 'JOIN' ? 'blue' : 'quiet';
    if (['CUT', 'REJECTED'].includes(n.state)) return 'amber';
    if (n.kind === 'pChain') return 'blue';
    if (['Relation', 'Opening', 'Spine', 'Compound'].includes(n.kind)) return 'purple';
    return 'teal';
  }
  const label = n => strands.get(n.id)?.label || n.label;
  const summary = n => [n.kind, label(n), n.detail, strands.get(n.id)?.state || n.state].filter(Boolean).join(' · ');
  const app = document.getElementById('app');
  const header = add(app, 'header');
  const brand = add(header, 'strong', 'brand');
  icon(brand, 'logo');
  add(brand, 'span', '', 'CFTUV');
  add(brand, 'span', 'product', 'UV Graph');
  const mesh = add(header, 'div', 'mesh');
  icon(mesh, 'mesh');
  add(mesh, 'span', 'truncate', data.mesh).title = data.mesh;
  const meta = data.meta || {};
  const attempts = meta.attempts || [];
  add(header, 'span', 'mode truncate', readable(data.mode)).title = data.mode;
  if (meta.outcome) add(header, 'span', 'outcome truncate', readable(meta.outcome)).title = meta.outcome;
  const dialog = add(app, 'dialog');
  dialog.setAttribute('aria-label', 'Solve attempts');
  const dialogHead = add(dialog, 'div', 'row');
  add(dialogHead, 'strong', '', 'Solve attempts');
  button(dialogHead, 'close', 'Close', () => dialog.close());
  if (meta.summary) add(add(dialog, 'section'), 'p', '', meta.summary);
  for (const {name, status, reason, ...fields} of attempts) {
    const section = add(dialog, 'section');
    add(section, 'strong', '', readable(name));
    add(section, 'span', 'status', readable(status));
    if (reason) add(section, 'p', '', reason);
    properties(section, fields);
  }
  function diagnostics(name, rows) {
    if (!rows?.length) return;
    const details = add(dialog, 'details');
    add(details, 'summary', '', name + ' · ' + rows.length);
    for (const row of rows) add(details, 'p', '', typeof row === 'string' ? row : JSON.stringify(row));
  }
  diagnostics('Warnings', meta.warnings);
  if (meta.layout) {
    const {diagnostics: messages, ...fields} = meta.layout;
    const details = add(dialog, 'details');
    add(details, 'summary', '', 'Layout');
    properties(details, fields);
    diagnostics('Layout diagnostics', messages);
  }
  diagnostics('Diagnostics', meta.diagnostics);
  diagnostics('Notes', meta.notes);
  if (dialog.childElementCount > 1) {
    button(header, 'attempts', 'Solve attempts', () => dialog.showModal(), attempts.length ? 'Attempts · ' + attempts.length : 'Details');
  }
  button(header, 'save', 'Save JSON', () => {
    const blob = new Blob([document.getElementById('snapshot').textContent], {type: 'application/json'});
    const link = document.createElement('a');
    link.href = URL.createObjectURL(blob);
    link.download = 'CFTUV-' + String(data.mesh).replace(/[^a-z0-9._-]/gi, '_') + '.json';
    link.click();
    setTimeout(() => URL.revokeObjectURL(link.href), 1000);
  });
  const left = add(app, 'nav');
  left.setAttribute('aria-label', 'Graph navigation');
  const main = add(app, 'main');
  const right = add(app, 'aside');
  right.setAttribute('aria-label', 'Node inspector');
  function panel(side, label) {
    const toggle = button(header, side, 'Toggle ' + label, () => {
      const hidden = app.classList.toggle('hide-' + side);
      toggle.setAttribute('aria-pressed', !hidden);
    }, side === 'left' ? 'Browse' : '');
    toggle.setAttribute('aria-pressed', true);
    if (window.innerWidth < (side === 'left' ? 1450 : 710)) toggle.click();
  }
  panel('left', 'navigation');
  panel('right', 'inspector');

  let selected, quilt = null;
  const defaults = {spine: true, rib: true, only: false, isolate: null};
  const filters = {...defaults};
  const past = [], future = [];
  const search = add(left, 'div', 'search');
  icon(search, 'search');
  const query = add(search, 'input');
  query.placeholder = 'Find 3P16C, e55…';
  query.setAttribute('aria-label', 'Search all nodes and mesh edges');
  query.spellcheck = false;
  const shortcut = add(search, 'kbd', '', '/');
  const clear = button(search, 'close', 'Clear search', () => { query.value = ''; listNodes(); query.focus(); });
  const quiltHead = add(left, 'h2', '', 'Quilts');
  add(quiltHead, 'span', 'count', data.quilts.length);
  const quilts = add(left, 'div', 'quilts scroll');
  const byQuilt = new Map(data.quilts.map(q => [q.id, []]));
  for (const n of data.nodes) for (const id of n.quilts) byQuilt.get(id)?.push(n);
  byQuilt.set(null, data.nodes);
  const quiltRows = new Map();
  for (const q of [{id: null, label: 'All mesh'}, ...data.quilts]) {
    const members = byQuilt.get(q.id).filter(n => strands.has(n.id));
    const b = button(quilts, q.id === null ? 'mesh' : 'quilt', q.label, () => {
      query.value = '';
      kind.value = 'pChain';
      filters.isolate = null;
      fitScope(q.id);
    }, q.label);
    b.disabled = !members.length;
    add(b, 'span', 'count', members.length);
    quiltRows.set(q.id, b);
  }
  const listHead = add(left, 'h2');
  const kind = add(left, 'select');
  kind.setAttribute('aria-label', 'Filter by node kind');
  add(kind, 'option', '', 'All kinds').value = '';
  for (const value of new Set(data.nodes.map(n => n.kind))) add(kind, 'option', '', value);
  kind.value = 'pChain';
  kind.onchange = listNodes;
  const list = add(left, 'div', 'list scroll');
  const keywords = new Map(data.nodes.map(n => [n.id, [n.id, n.label, summary(n), JSON.stringify(n.attrs)].join(' ').toLowerCase()]));
  let listed;
  function listNodes() {
    const term = query.value.trim().toLowerCase();
    const key = JSON.stringify([term, kind.value, term ? null : quilt]);
    if (listed === key) {
      for (const b of list.querySelectorAll('[data-id]')) b.setAttribute('aria-current', b.dataset.id === selected);
      return;
    }
    listed = key;
    clear.hidden = !term;
    shortcut.hidden = !!term;
    const members = byQuilt.get(quilt) || data.nodes;
    const exact = /^(?:[ep]\d+|\d+p\d+c)$/.test(term) ? new RegExp('\\b' + term + '\\b') : null;
    const results = (term ? data.nodes : members).filter(n => {
      if (kind.value && kind.value !== n.kind) return false;
      if (exact && strands.has(n.id)) {
        return n.id === term || label(n).toLowerCase() === term || n.attrs.source_edge_ids.includes(term);
      }
      if (exact) return exact.test(keywords.get(n.id));
      return keywords.get(n.id).includes(term);
    });
    if (term) results.sort((a, b) => (b.id === term) - (a.id === term));
    listHead.textContent = term ? 'Matches' : kind.value === 'pChain' ? 'Edges' : 'Records';
    add(listHead, 'span', 'count', results.length);
    list.replaceChildren();
    if (!results.length) add(list, 'p', 'empty', 'No nodes found. Try a mesh edge ID or a pChain label.');
    function page(start) {
      for (const n of results.slice(start, start + 80)) {
        const b = button(list, null, summary(n), () => select(n.id));
        b.dataset.id = n.id;
        add(b, 'i', 'dot ' + tone(n));
        add(b, 'span', 'truncate', label(n));
        add(b, 'small', 'truncate', strands.has(n.id) ? n.attrs.source_edge_ids.join(' · ') : n.kind);
        if (n.id === selected) b.setAttribute('aria-current', true);
      }
      if (start + 80 < results.length) {
        const more = button(list, null, 'Show more nodes', () => { more.remove(); page(start + 80); }, 'Show more');
      }
    }
    page(0);
    list.scrollTop = 0;
  }
  query.oninput = listNodes;
  query.onkeydown = event => {
    if (event.key === 'Escape') { clear.click(); query.blur(); }
    if (event.key === 'Enter') list.querySelector('button')?.click();
    if (event.key === 'ArrowDown') { event.preventDefault(); list.querySelector('button')?.focus(); }
  };

  function properties(parent, attrs) {
    const grid = add(parent, 'dl');
    for (const [key, value] of Object.entries(attrs)) {
      add(grid, 'dt', '', readable(key));
      const text = Array.isArray(value) && value.every(v => typeof v !== 'object') ? value.join(', ') :
        typeof value === 'object' ? JSON.stringify(value, null, 1) : String(value);
      add(grid, 'dd', '', value == null || text === '' ? '—' : text);
    }
  }
  function links(title, rows, glyph) {
    if (!rows?.length) return;
    const group = add(right, 'section', 'links');
    const heading = add(group, 'h2', '', title);
    add(heading, 'span', 'count', rows.length);
    let target = group;
    for (const [i, ref] of rows.entries()) {
      if (i === 5 && rows.length > 6) {
        target = add(group, 'details');
        add(target, 'summary', '', 'Show ' + (rows.length - i) + ' more');
      }
      const n = nodes.get(ref.id);
      const b = button(target, glyph, ref.role + ' · ' + summary(n), () => select(n.id));
      const info = add(b, 'span');
      add(info, 'span', 'truncate', label(n));
      add(info, 'small', '', readable(ref.role));
      add(b, 'small', 'kind ' + tone(n), n.kind);
    }
  }
  function inspect(n) {
    right.replaceChildren();
    const head = add(right, 'div', 'inspector');
    icon(head, 'inspect');
    add(head, 'strong', '', 'Inspector');
    add(head, 'code', 'truncate', n.id).title = n.id;
    const overview = add(right, 'section', 'overview ' + tone(n));
    const row = add(overview, 'div', 'row');
    add(row, 'strong', 'kind', n.kind);
    const edge = strands.get(n.id);
    add(row, 'span', 'state', edge?.state || n.state);
    const isolate = button(row, 'locate', 'Isolate', () => {
      Object.assign(filters, defaults, {isolate: selected});
      fitScope(null);
    }, 'Isolate');
    isolate.className = 'isolate';
    add(overview, 'h1', '', label(n));
    if (edge) add(overview, 'p', 'edge-ids', n.attrs.source_edge_ids.join(' · '));
    if (n.detail) add(overview, 'p', '', n.detail);
    const {structure_roles, structure_intervals, constraint_status, run_coverage, boundary_spans, ...details} = n.attrs;
    if (edge && structure_roles) {
      if (structure_roles.length || !structure_intervals) {
        add(overview, 'p', '', 'Structure · ' + (structure_roles.join(' + ') || 'No Spine or Rib'));
      }
      for (const part of structure_intervals || []) {
        const [a,b] = [part.segments[0], part.segments[part.segments.length - 1]].map(i => details.source_edge_ids[i]);
        add(overview, 'p', '', part.role + ' · ' + (a === b ? a : a + ' → ' + b));
      }
      if (details.patch_traits?.length) add(overview, 'p', '', 'Patch · ' + details.patch_traits.map(readable).join(' · '));
      if (details.opening_loops?.length) add(overview, 'p', '', 'Enclosed contours · ' + details.opening_loops.length);
      if (details.enclosure_role === 'RETURNING_SLIT') add(overview, 'p', '', 'Both sides of a slit · excluded from contour measurements');
      if (boundary_spans) {
        const list = add(overview, 'details');
        list.open = true;
        add(list, 'summary', '', 'Boundary spans · ' + boundary_spans.length);
        boundary_spans.forEach(({segments, kind, turn_after, applied, station_support}, i) => {
          const ends = [segments[0], segments[segments.length - 1]].map(j => details.source_edge_ids[j]);
          const range = segments.length === 1 ? ends[0] : ends.join(' → ');
          add(list, 'div', '', [label(n) + '.' + (i + 1), readable(kind), range].join(' · '));
          const support = station_support && 'Station support ' + readable(station_support);
          const runs = 'Run coverage ' + applied + '/' + segments.length;
          add(list, 'small', '', [turn_after && readable(turn_after), support, runs].filter(Boolean).join(' · '));
        });
      }
      if (run_coverage) {
        const {applied, total, spans} = run_coverage;
        add(overview, 'p', '', 'Segments in applied runs · ' + applied + '/' + total);
        const list = add(overview, 'details');
        list.open = spans.length <= 4;
        add(list, 'summary', '', 'Local relations and transfers');
        for (const span of spans) {
          const ids = span.segments.map(i => details.source_edge_ids[i]);
          const line = add(list, 'div');
          add(line, 'div', 'edge-ids', ids.join(' · '));
          if (span.relations.length) add(line, 'div', '', 'G3 · ' + span.relations.map(readable).join(' · '));
          add(line, 'small', '', [span.frame, span.kind, span.status].filter(Boolean).map(readable).join(' · '));
          if (span.endpoints_only) add(line, 'div', '', 'Only the endpoints are constrained by this run.');
        }
      }
      const stages = {PLAN: 'Plan', FEATURE: 'Feature', RUN: 'Run transfer', ROW: 'Row'};
      for (const {scope, kind, status} of constraint_status) {
        if (run_coverage && scope === 'RUN') continue;
        add(overview, 'p', '', [stages[scope], readable(kind), readable(status)].join(' · '));
      }
      if (constraint_status.some(c => c.status === 'APPLIED')) {
        add(overview, 'small', '', 'APPLIED refers to this stage only. Final UV pins may differ.');
      }
    }
    if (n.quilts.length) {
      const tags = add(overview, 'div', 'tags');
      for (const id of n.quilts) add(tags, 'span', '', quiltRows.get(id).title);
      if (edge) add(tags, 'span', '', edge.from + ' → ' + edge.to);
    }
    links('Context', n.refs, 'context');
    links('Inputs', incoming.get(n.id), 'back');
    links('Outputs', outgoing.get(n.id), 'forward');
    const attrs = add(right, 'section');
    add(attrs, 'h2', '', 'Properties');
    properties(attrs, details);
    right.scrollTop = 0;
  }

  const bar = add(main, 'div', 'bar');
  function travel(from, to) {
    if (!from.length) return;
    to.push(selected);
    select(from.pop(), false);
  }
  const back = button(bar, 'back', 'Previous selection', () => travel(past, future));
  const forward = button(bar, 'forward', 'Next selection', () => travel(future, past));
  const breadcrumb = add(bar, 'strong', 'truncate');
  const stats = add(bar, 'span', 'truncate');
  stats.setAttribute('aria-live', 'polite');
  const controls = add(bar, 'div', 'filters');
  const structures = add(controls, 'select', 'structures');
  structures.setAttribute('aria-label', 'Select structure');
  add(structures, 'option', '', 'Structure…').value = '';
  for (const category of ['Compound', 'Opening', 'Spine', 'Section', 'Loop']) {
    const records = data.nodes.filter(n => category === 'Section' ?
      n.kind === 'Relation' && n.refs.some(r => r.role === 'Spine') : n.kind === category);
    if (!records.length) continue;
    const group = add(structures, 'optgroup');
    group.label = category === 'Loop' ? 'Boundary loops · context' : category;
    for (const n of records) add(group, 'option', '', n.label + ' · ' + n.detail).value = n.id;
  }
  structures.disabled = structures.options.length < 2;
  structures.onchange = () => {
    if (!structures.value) return;
    if (app.classList.contains('hide-right')) header.querySelector('[aria-label="Toggle inspector"]').click();
    select(structures.value);
  };
  const toggles = new Map();
  for (const [key, name] of [['spine', 'Spine'], ['rib', 'Rib'], ['only', 'Structures only']]) {
    const toggle = button(controls, null, name, () => {
      stopDrag();
      filters[key] = !filters[key];
      paint();
    }, name);
    if (key === 'only') toggle.title = 'Keep structures including belts, rows and through openings';
    toggle.className = key;
    toggles.set(key, toggle);
  }
  const reset = button(controls, null, 'Show all', () => {
    Object.assign(filters, defaults);
    fitScope(null);
  }, 'Show all');
  const legend = add(main, 'div', 'legend');
  for (const [name, color] of [['Joined', 'blue'], ['Cut', 'amber'], ['Boundary', 'quiet'], ['Drag junctions to move', 'white']]) {
    const entry = add(legend, 'span', color, name);
    entry.title = name;
  }
  const canvas = add(main, 'div', 'canvas');
  const stage = svg(canvas, 'svg', {class: 'stage', 'aria-label': 'Directed pChain edges', role: 'group'});
  const world = svg(stage, 'g', {});
  const scene = window.UVGraphLayout(data, world);
  const message = add(main, 'div', 'message');
  message.setAttribute('role', 'status');
  const tools = add(main, 'div', 'controls');
  button(tools, 'minus', 'Zoom out (−)', () => zoom(scale / 1.2));
  const percentage = button(tools, null, 'Actual size (1)', () => zoom(1), '100%');
  button(tools, 'plus', 'Zoom in (+)', () => zoom(scale * 1.2));
  const locate = button(tools, 'locate', 'Locate selection (L)', () => {
    const box = scene.fitBox(null, selected, filters);
    if (box) {
      if (quilt && !scene.fitBox(quilt, selected, filters)) fitScope(null);
      fit(box);
    }
    else message.textContent = 'No visible pChains in this selection';
  });
  button(tools, 'fit', 'Fit all (F)', () => fitScope(null));
  let tx = 0, ty = 0, scale = 1;
  function paint() {
    const visible = scene.paint(selected, scale, quilt, filters);
    stats.textContent = visible.vertices + ' junctions · ' + visible.edges + ' pChains';
    stats.title = stats.textContent;
    for (const [key, b] of toggles) b.setAttribute('aria-pressed', filters[key]);
    reset.hidden = Object.keys(defaults).every(key => filters[key] === defaults[key]);
    const isolated = nodes.get(filters.isolate);
    breadcrumb.textContent = isolated ? 'Only ' + label(isolated) : quiltRows.get(quilt).title;
    breadcrumb.title = breadcrumb.textContent;
    const empty = filters.only ? 'No matching structures. Boundary loops alone do not count.' :
      'No pChains match these filters.';
    message.textContent = visible.edges ? '' : empty + ' Choose Show all to reset.';
  }
  function transform(repaint = true) {
    world.setAttribute('transform', `translate(${tx} ${ty}) scale(${scale})`);
    if (!repaint) return;
    percentage.textContent = (scale * 100).toFixed(scale < .1 ? 1 : 0) + '%';
    paint();
  }
  function zoom(value, x = canvas.clientWidth / 2, y = canvas.clientHeight / 2) {
    const next = Math.max(Math.min(.01, scale), Math.min(16, value));
    tx = x - (x - tx) * next / scale;
    ty = y - (y - ty) * next / scale;
    scale = next;
    transform();
  }
  function fit(box) {
    stopDrag();
    if (!box) { paint(); return; }
    const width = canvas.clientWidth, height = canvas.clientHeight - 48;
    if (width <= 52 || height <= 52) return;
    scale = Math.min((width - 52) / Math.max(1, box.width), (height - 52) / Math.max(1, box.height), 4);
    tx = width / 2 - (box.x + box.width / 2) * scale;
    ty = height / 2 - (box.y + box.height / 2) * scale;
    transform();
  }
  function fitScope(scope) {
    quilt = scope;
    quiltRows.forEach((b, key) => b.setAttribute('aria-current', key === quilt));
    const current = quiltRows.get(quilt);
    current.scrollIntoView({block: 'nearest'});
    listNodes();
    fit(scene.fitBox(quilt, filters.isolate, filters));
  }
  canvas.addEventListener('wheel', e => {
    e.preventDefault();
    const bounds = stage.getBoundingClientRect();
    zoom(scale * Math.exp(-Math.sign(e.deltaY) * .13), e.clientX - bounds.left, e.clientY - bounds.top);
  }, {passive: false});
  let drag;
  function worldPoint(e) {
    return new DOMPoint(e.clientX, e.clientY).matrixTransform(world.getScreenCTM().inverse());
  }
  function stopDrag(e) {
    if (!drag || (e && e.pointerId !== drag.id)) return;
    const {id, grabbed} = drag;
    drag = null;
    if (grabbed) scene.release();
    stage.classList.remove('moving');
    if (stage.hasPointerCapture(id)) stage.releasePointerCapture(id);
  }
  stage.onpointerdown = e => {
    if (e.button > 1 || drag) return;
    drag = {id: e.pointerId, x: e.clientX, y: e.clientY, tx, ty, edge: e.target.closest('.strand[data-id]')};
    stage.setPointerCapture(e.pointerId);
    const junction = e.button === 0 && e.target.closest('[data-junction]');
    if (junction) {
      const {x, y} = worldPoint(e);
      drag.grabbed = scene.grab(junction.dataset.junction, x, y);
      if (drag.grabbed) stage.classList.add('moving');
    }
  };
  stage.onpointermove = e => {
    if (e.pointerId !== drag?.id) return;
    if (drag.grabbed) {
      const {x, y} = worldPoint(e);
      scene.move(x, y);
      return;
    }
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (!drag.moved && Math.hypot(dx, dy) < 4) return;
    drag.moved = true;
    stage.classList.add('moving');
    tx = drag.tx + dx;
    ty = drag.ty + dy;
    transform(false);
  };
  stage.onpointerup = e => {
    if (drag?.id !== e.pointerId) return;
    const click = !drag.grabbed && !drag.moved && e.button === 0 && drag.edge;
    stopDrag(e);
    if (click) select(click.dataset.id);
  };
  stage.onpointercancel = stage.onlostpointercapture = stopDrag;
  stage.onkeydown = e => {
    const edge = e.target.closest('.strand[data-id]');
    if (edge && (e.key === 'Enter' || e.key === ' ')) {
      e.preventDefault();
      select(edge.dataset.id);
    }
  };
  function select(id, remember = true) {
    const n = nodes.get(id);
    if (!n) return;
    if (remember && selected !== undefined && id !== selected) {
      past.push(selected);
      future.length = 0;
    }
    selected = id;
    structures.value = id;
    if (structures.selectedIndex < 0) structures.selectedIndex = 0;
    back.disabled = !past.length;
    forward.disabled = !future.length;
    inspect(n);
    listNodes();
    paint();
  }
  document.addEventListener('keydown', e => {
    if (e.target === query || e.target.tagName === 'SELECT' || e.ctrlKey || e.metaKey || e.altKey || dialog.open) return;
    if (e.key === '/') {
      e.preventDefault();
      if (app.classList.contains('hide-left')) header.querySelector('[aria-label="Toggle navigation"]').click();
      query.focus();
      query.select();
    }
    if (e.key.toLowerCase() === 'f') fitScope(null);
    if (e.key.toLowerCase() === 'l') locate.click();
    if (e.key === '1') zoom(1);
    if (e.key === '+' || e.key === '=') zoom(scale * 1.2);
    if (e.key === '-') zoom(scale / 1.2);
  });
  function initialEdge() {
    const pending = new Set([data.focus]);
    for (const id of pending) {
      if (strands.has(id)) return id;
      for (const ref of incoming.get(id) || []) pending.add(ref.id);
    }
    return data.lattice.edges.find(e => e.state === 'CUT')?.id || data.lattice.edges[0]?.id;
  }
  select(initialEdge());
  fitScope(null);
  new ResizeObserver(() => fit(scene.fitBox(quilt, filters.isolate, filters))).observe(canvas);
})();
