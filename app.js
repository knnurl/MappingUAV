// filepath: src/operator_gui/operator_gui/static/app.js
// The operator page: updates from /events, the map when it changed, pictures while they are shown, or a recorded
// flight. Commands go to /api/command. The 3D view is in scene.js.
'use strict';

const $ = (id) => document.getElementById(id);
// Files on a web host, made by `web.py --page`: recordings only, no server behind them.
const ALONE = 'recordings' in document.documentElement.dataset;
const LOST_S = 2;           // no update for this long: everything shown is old
const RECONNECT_S = 6;
const APART_LIMIT = 0.5, BATTERY_LOW = 25;      // as in monitor.py
// a history row, in the order of monitor.row()
const T = 0, X = 1, Y = 2, Z = 3, SPEED = 4, APART = 5, BATTERY = 6, MODE = 7;

const live = { frame: null, rows: [], alerts: [], map: null, cells: null, hello: null };
let rec = null;             // a loaded recording, with the same fields, or null
let shown = live;           // what the page draws
let play = { t: 0, on: false };
let isLost = false, received = 0, lag = 0, offset = Infinity, stream = null, liveServer = true, lostSince = null;
let view = { mode: 'fit', x: 0, y: 0, z: 0, k: 20, az: -0.4, el: 0.75 };    // the last two only in 3D
let solid = false, cutAt = null;        // 3D; hide what is higher than this, null: nothing (from above: what is just under the ceiling limit and higher)
let mapping = 'smart', scale = null;    // how the colours are spread over the heights, and the result: see heights()
let windowS = 600, cursor = null, css = {};

// small helpers ---------------------------------------------------------
const setText = (el, text) => { if (el.textContent !== text) el.textContent = text; };
const num = (v, digits = 1) => (v === null || v === undefined ? '–' : v.toFixed(digits));
const two = (n) => String(n).padStart(2, '0');
const span = (s) => `${Math.floor(s / 60)}:${two(Math.floor(s % 60))}`;
const clockTime = (t) => { const d = new Date(t * 1000); return `${two(d.getHours())}:${two(d.getMinutes())}:${two(d.getSeconds())}`; };
const getJson = async (path) => { const r = await fetch(path); if (!r.ok) throw new Error(`${path}: ${r.status}`); return r.json(); };
/** What the browser remembers; nothing where it refuses to. */
const storage = (name) => { try { window[name].getItem(''); return window[name]; } catch { return { getItem: () => null, setItem: () => {} }; } };
const kept = storage('localStorage'), ofTab = storage('sessionStorage');
const rowOf = (f) => [f.t, ...(f.pos || [null, null, null]), f.speed, f.apart, f.battery ? f.battery[0] : null, f.armed ? f.mode : null];

function icon(level) {
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('class', 'icon');
  const use = document.createElementNS('http://www.w3.org/2000/svg', 'use');
  use.setAttribute('href', `#i-${level}`);
  svg.append(use);
  return svg;
}

// live data -------------------------------------------------------------
function connect() {
  if (ALONE) return openNewest();
  if (stream) stream.close();
  if (document.hidden) return;              // a browser allows six connections: hidden pages must leave them to Stop
  stream = new EventSource('events');
  stream.addEventListener('hello', async (e) => {
    live.hello = JSON.parse(e.data);
    liveServer = live.hello.live;
    offset = Infinity;                      // the clock on the drone may have been set meanwhile
    PARTS.map.have = PARTS.cells.have = -1;
    if (!liveServer) return openNewest();
    buildSystems();
    try {
      const [rows, alerts] = await Promise.all([getJson('api/history'), getJson('api/alerts')]);
      if (rows.length) {                    // the server's rows, and what this page has before and after them
        const first = rows[0][T], last = rows[rows.length - 1][T];
        live.rows = [...live.rows.filter((r) => r[T] < first), ...rows, ...live.rows.filter((r) => r[T] > last)];
      }
      live.alerts = alerts;
    } catch { /* the link went again; the next connection asks again */ }
    draw();
  });
  stream.onmessage = (e) => onFrame(JSON.parse(e.data));
}

function onFrame(frame) {
  const now = performance.now() / 1000;
  offset = Math.min(offset, now - frame.t);
  lag = now - frame.t - offset;             // updates that were stuck on the way
  received = performance.now();
  const before = live.frame;
  live.frame = frame;
  const rows = live.rows;
  if (!rows.length || frame.t - rows[rows.length - 1][T] >= 0.5) rows.push(rowOf(frame));
  if (rows.length > 7200) rows.shift();
  fetchPart('map');
  if (solid || cutAt !== null) fetchPart('cells');
  if (before && before.alerts_n !== frame.alerts_n) getJson('api/alerts').then((a) => { live.alerts = a; draw(); }).catch(() => {});
  if (before && before.armed && !frame.armed) setTimeout(listFlights, 12000);
  if (!rec) draw();
}

// The map from above, and its cells for 3D: fetched when there is a new version, the second only while it is shown.
const PARTS = { map: { version: 'map_v', decode: decodeMap }, cells: { version: 'cells_v', decode: decodeCells } };
async function fetchPart(name) {
  const part = PARTS[name], version = live.frame?.[part.version];
  if (part.busy || version === undefined || part.have === version) return;
  part.busy = true;
  try { live[name] = await part.decode(await getJson(`api/${name}`)); part.have = version; draw(); } catch { /* the next update asks again */ }
  part.busy = false;
}

async function inflate(text) {
  const packed = Uint8Array.from(atob(text), (c) => c.charCodeAt(0));
  return new Uint8Array(await new Response(new Blob([packed]).stream().pipeThrough(new DecompressionStream('deflate'))).arrayBuffer());
}

async function decodeCells(volume) {
  if (!volume) return null;
  const faces = facesOf({ ...volume, bits: await inflate(volume.cells) }), counts = new Uint32Array(volume.nz);
  for (let i = 0; i < faces.length; i += 4) if (faces[i + 3] < 7) counts[faces[i + 2]]++;
  return { ...volume, faces, counts };
}

async function decodeMap(map) {
  if (!map) return null;
  const cells = await inflate(map.cells);
  // Where 98 % of the cells are: single returns through a door must not shrink the view.
  const cols = new Uint32Array(map.w), lines = new Uint32Array(map.h), counts = new Uint32Array(127);
  let total = 0;
  for (let i = 0; i < cells.length; i++) if (cells[i]) { cols[i % map.w]++; lines[(i / map.w) | 0]++; counts[(cells[i] & 127) - 1]++; total++; }
  const range = (counts) => {
    let sum = 0, low = 0, high = counts.length - 1;
    while (low < high && (sum += counts[low]) < total * 0.01) low++;
    sum = 0;
    while (high > low && (sum += counts[high]) < total * 0.01) high--;
    return [low, high + 1];
  };
  const [x0, x1] = range(cols), [y0, y1] = range(lines);
  return { ...map, cells, counts, box: [map.x0 + x0 * map.res, map.y0 + y0 * map.res, map.x0 + x1 * map.res, map.y0 + y1 * map.res] };
}

const age = () => (performance.now() - received) / 1000 + lag;

document.addEventListener('visibilitychange', () => { if (liveServer) connect(); });
setInterval(() => {
  if (!liveServer || document.hidden) return;
  // A new connection also ends a queue of old updates on a slow link.
  if (age() <= LOST_S) lostSince = null;
  else if (lostSince === null) lostSince = performance.now();
  else if (performance.now() - lostSince > RECONNECT_S * 1000) { lostSince = null; connect(); }
  if (!rec) drawStatus();
}, 500);

// recordings ------------------------------------------------------------
const flightName = (name) => {
  const [, y, m, d, h, min] = name.match(/_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)/);
  return `${+d} ${'Jan Feb Mar Apr May Jun Jul Aug Sep Oct Nov Dec'.split(' ')[m - 1]} ${y}, ${h}:${min}`;
};

async function listFlights() {
  const select = $('source');
  let flights;
  try { flights = await getJson(ALONE ? 'flights.json' : 'api/flights'); } catch { return; }
  const options = liveServer ? [new Option('Live', '')] : [new Option('Choose a flight', '')];
  const group = document.createElement('optgroup');
  group.label = flights.length ? 'Recorded flights' : 'No recorded flights yet';
  group.append(...flights.map((f) => new Option(flightName(f.name), f.name)));
  const chosen = select.value;             // now, not before the answer: a flight may have been opened meanwhile
  select.replaceChildren(...options, group);
  select.value = chosen;
}

/** Without a drone: the newest recording. */
async function openNewest() {
  liveServer = false;
  await listFlights();
  await openFlight($('source').options[1]?.value || '');
}

async function openFlight(name) {
  $('source').value = name;
  play.on = false;
  if (!name) {
    rec = null;
  } else {
    setText($('link'), 'Loading');
    if (!rec) draw();
    const response = await fetch(`${ALONE ? '' : 'api/'}flights/${name}`);
    if ($('source').value !== name) return;             // another one was chosen meanwhile
    const next = { name, hello: live.hello, frames: [], rows: [], parts: { map: [], cells: [] }, source: {}, allAlerts: [], map: null, cells: null };
    let t = 0;
    for (const line of (await response.text()).split('\n')) {
      let kind, value;
      try { [kind, value] = JSON.parse(line); } catch { continue; }     // the last line of a cut-off file
      if (kind === 'hello') next.hello = value;
      else if (kind === 'frame') { t = value.t; next.frames.push(value); next.rows.push(rowOf(value)); }
      else if (kind === 'map' || kind === 'cells') next.parts[kind].push([t, value]);
      else if (kind === 'alert') next.allAlerts.push(value);
    }
    if (!next.frames.length) { setText($('link'), 'This recording is empty'); return; }
    rec = next;
    const start = rec.rows[0][T];
    $('seek').max = rec.rows[rec.rows.length - 1][T] - start;
    play.t = start + 3;                                 // by then there is a map
  }
  shown = rec || live;
  $('player').hidden = !rec;
  setWindow(rec ? 0 : 600);
  view.mode = 'fit';
  cursor = null;
  buildSystems();
  seek(play.t);
}

function seek(t) {
  if (rec) {
    const rows = rec.rows, start = rows[0][T], end = rows[rows.length - 1][T];
    play.t = Math.min(end, Math.max(start, t));
    if (play.t >= end) play.on = false;
    const i = rowAt(rows, play.t);
    rec.frame = rec.frames[i];
    rec.alerts = rec.allAlerts.filter((a) => a[0] <= play.t);
    for (const [name, versions] of Object.entries(rec.parts)) {
      const newest = versions.filter(([since]) => since <= play.t).pop()?.[1] ?? null, target = rec;
      if (newest === (rec.source[name] ?? null)) continue;
      rec.source[name] = newest;
      PARTS[name].decode(newest).then((value) => { if (target.source[name] === newest) { target[name] = value; draw(); } });
    }
    $('seek').value = play.t - start;
    setText($('clock'), `${span(play.t - start)} / ${span(end - start)}`);
    setText($('play'), play.on ? 'Pause' : 'Play');
  }
  draw();
}

let lastTick = 0;
function tick(now) {
  if (!rec || !play.on) return;
  seek(play.t + Math.min(0.2, (now - lastTick) / 1000) * $('rate').value);
  lastTick = now;
  requestAnimationFrame(tick);
}

/** Index of the last row at or before t. */
function rowAt(rows, t) {
  let low = 0, high = rows.length - 1;
  while (low < high) { const mid = (low + high + 1) >> 1; if (rows[mid][T] <= t) low = mid; else high = mid - 1; }
  return low;
}

// text parts ------------------------------------------------------------
const systemRows = {};
function buildSystems() {
  const card = $('systems');
  card.replaceChildren(card.firstElementChild);
  let group = null;
  for (const [key, [title, name]] of Object.entries((shown.hello || live.hello)?.systems || {})) {
    if (title !== group) { const h = document.createElement('h4'); h.textContent = group = title; card.append(h); }
    const row = document.createElement('div'), label = document.createElement('span'), value = document.createElement('span');
    row.className = 'row';
    label.textContent = name;
    row.append(icon('off'), label, value);
    card.append(row);
    systemRows[key] = row;
  }
}

function setLevel(el, level) {
  if (el.dataset.level === level) return;
  el.dataset.level = level;
  el.querySelector('use')?.setAttribute('href', `#i-${level === 'lost' ? 'warn' : level}`);
}

function drawStatus() {
  const f = shown.frame, link = $('link'), waited = age();
  const lost = !rec && liveServer && waited > LOST_S;
  if (lost !== isLost) { isLost = lost; draw(); }
  document.body.classList.toggle('lost', lost);
  if (rec) { link.dataset.level = 'rec'; setText(link, 'Recording, not live'); }
  else if (lost) { link.dataset.level = 'bad'; setText(link, `No data for ${waited.toFixed(0)} s`); }
  else if (f) { link.dataset.level = 'ok'; setText(link, 'Live'); }
  let [level, title, detail, action] = f ? f.verdict : ['off', liveServer ? 'Connecting' : $('source').value ? 'Loading the flight' : 'No recording open', '', ''];
  if (lost) {
    level = 'lost';
    title = f ? `No connection for ${waited.toFixed(0)} s: everything here is old` : 'No connection to the drone\'s computer';
    // CLOSED means the server answered and refused; a broken link is tried again by the browser.
    [action, detail] = stream?.readyState === EventSource.CLOSED
      ? ['Open the link with the key again.', 'The server refused: another key, or too many viewers.']
      : ['Look at the drone.', 'The RC works without this page.'];
  } else if (!rec && f?.armed) {
    const k = controlOf(f);
    commanded = commanded || k?.client === 'ready';
    // A client that ended before this flight (10 s for the arming) says nothing about a flight by hand.
    const died = k?.client === 'died' && k.died > f.m - f.flight_s - 10;
    const wrong = k?.deaf ? ['The drone\'s software does not react', 'Stop and Land may have no effect.']
      : k && (died || k.client === 'gone' || (commanded && k.client === 'off')) ? ['Commands no longer reach the drone', 'It holds, or goes on to its goal.'] : null;
    if (wrong && level === 'bad') detail = `${detail ? `${detail}. ` : ''}${wrong[0]}.`;      // beside what is wrong already
    else if (wrong) [level, title, action, detail] = ['bad', wrong[0], 'Pilot: take over with the RC.', wrong[1]];
  } else if (!rec && f) commanded = false;
  const box = $('verdict');
  setLevel(box, level);
  setText(box.querySelector('h2'), title);
  setText(box.querySelector('b'), action || '');
  setText(box.querySelector('p span'), detail);
  document.title = `${level === 'bad' ? '⚠ ' : ''}${title} · Drone`;
}

function drawText() {
  const f = shown.frame;
  if (!f) return;
  setText($('t-mode'), f.mode || '–');
  setText($('s-mode'), f.mode ? (f.armed ? 'Armed' : 'Disarmed') : '');
  setText($('t-height'), f.pos ? `${num(f.pos[2])} m` : '–');
  setText($('s-height'), f.floor === null ? 'Above start' : `${num(f.floor)} m to floor`);
  setText($('t-speed'), f.speed === null ? '–' : `${num(f.speed)} m/s`);
  setText($('t-battery'), f.battery && f.battery[0] !== null ? `${num(f.battery[0], 0)} %` : '–');
  setText($('s-battery'), f.battery ? `${num(f.battery[1])} V` : 'No data');
  setText($('t-time'), f.flight_s === null ? '–' : span(f.flight_s));
  setText($('s-time'), f.flight_s === null ? 'Not armed' : 'Since arming');
  for (const [key, level, text] of f.systems) {
    const row = systemRows[key];
    if (row) { setLevel(row, level); setText(row.lastElementChild, text); }
  }
  for (const li of document.querySelectorAll('#legend [data-if]')) {
    li.hidden = !{ map: solid ? shown.cells : shown.map, faint: !solid && shown.map, goal: f.goal, fence: shown.hello.fence, land: f.pad || f.spot }[li.dataset.if];
  }
}

let drawnAlerts = null;
function drawAlerts() {
  const list = shown.alerts || [], key = `${shown === live}:${list.length}:${list.length && list[list.length - 1][0]}`;
  if (key === drawnAlerts) return;
  drawnAlerts = key;
  const names = { commander: 'Control', geofence: 'Fence', lio_health: 'LiDAR', go_to_with_avoidance: 'Planner', frontier_explorer: 'Explorer', landing: 'Landing' };
  const items = list.slice(-100).reverse().map(([t, source, text]) => {
    const li = document.createElement('li'), time = document.createElement('time'), body = document.createElement('div'), who = document.createElement('b');
    time.textContent = clockTime(t);
    who.textContent = names[source] || source;
    body.append(who, ` ${text}`);
    li.append(time, body);
    return li;
  });
  if (!items.length) { const li = document.createElement('li'); li.className = 'none'; li.textContent = 'No messages'; items.push(li); }
  $('alerts').replaceChildren(...items);
}

// control ---------------------------------------------------------------
// missions/commander.py on the drone's computer has the last word on every command; the page shows what it would refuse.
const me = ofTab.getItem('page') || Array.from(crypto.getRandomValues(new Uint8Array(8)), (b) => b.toString(16)).join('');
ofTab.setItem('page', me);
let target = null;          // the place chosen on the map
let sure = null;            // the button that waits for its second press
let commanded = false;      // in this flight the commands had a way to the drone
let lastControl = null;     // of a commander that stops answering in flight: Stop must not disappear with it
let shownFailure = null, typedHeight = false;
const BY_HAND = ['Manual', 'Altitude', 'Position', 'Acro', 'Stabilized'];
const DOING = { takeoff: 'Taking off', fly: 'Flying to the goal', explore: 'Exploring', land: 'Landing' };
const UNIT_LEVEL = { running: 'ok', starting: 'note', stopping: 'note', terminal: 'ok', failed: 'bad' };

function answer(text, level) {
  const box = $('c-answer');
  box.dataset.level = level;
  setText(box, text);
  clearTimeout(answer.timer);
  answer.timer = setTimeout(() => setText(box, ''), level === 'ok' ? 4000 : 12000);
}

function controlOf(f) {
  if (f.control || !f.armed) lastControl = f.control;
  return f.control || (lastControl && { ...lastControl, client: 'gone', running: null, job: null, deaf: false });
}

async function command(request) {
  let said;
  try {
    const response = await fetch('api/command', {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, signal: AbortSignal.timeout(5000),
      body: JSON.stringify({ who: me, m: live.frame?.m, ...request }),
    });
    said = response.ok ? await response.json() : { ok: false, text: `Refused by the drone's computer (${response.status})` };
  } catch { said = { ok: false, text: 'No answer from the drone. The RC works without this page.' }; }
  answer(said.text, said.ok ? 'ok' : 'warn');
  return said.ok;
}

/** For what must not happen by one slip: the first press asks, a second one within 4 s does it. A double click or a held key
 *  is one slip: presses closer than 0.7 s to the one before do not count. */
function twice(button, question, act) {
  let last = -Infinity;
  button.addEventListener('click', (e) => {
    const quick = e.timeStamp - last < 700;
    last = e.timeStamp;
    if (quick) return;
    if (sure === button) { sure = null; act(); } else {
      sure = button;
      setText(button, question());
      setTimeout(() => { if (sure === button) { sure = null; draw(); } }, 4000);
    }
    draw();
  });
}

const canChoose = () => { const f = live.frame; return !rec && f?.control?.holder === me && f.armed && f.systems.some(([key, level]) => key === 'planner' && level !== 'off'); };
const inFence = (x, y, z) => { const fence = live.hello?.fence; return !fence || (x >= fence.x[0] && x <= fence.x[1] && y >= fence.y[0] && y <= fence.y[1] && z > 0 && z <= fence.z[1]); };

function drawControl() {
  const f = live.frame, k = !rec && f ? controlOf(f) : null;
  $('control').hidden = !k;
  $('viewonly').hidden = Boolean(k);
  // PX4 says armed only some seconds after Take off was pressed.
  const air = Boolean(k && (f.armed || k.running));
  document.body.classList.toggle('flying', air);
  document.body.classList.toggle('commands', Boolean(k));       // the side column needs more room
  if (!k) { target = null; return; }
  const mine = k.holder === me, computer = f.mode === 'Offboard', ready = k.client === 'ready', free = mine && !k.job && !isLost;
  const reach = ready || k.client === 'gone';                 // worth a try
  if (k.failed && k.failed[0] !== shownFailure) {
    if (shownFailure !== null || air) answer(`Did not work: ${k.failed[1].replace(/^\w+: FAILED, /, '').replace('type: land force', 'press "Land here anyway"')}`, 'warn');
    shownFailure = k.failed[0];
  } else shownFailure = shownFailure ?? 0;
  setText($('c-who'), mine ? 'This page has it' : k.holder ? 'Another page has it' : 'Nobody has it');
  setText($('c-take'), mine ? 'Give up' : 'Take control');
  $('c-take').classList.toggle('primary', !mine && !air);
  $('c-air').hidden = !air;
  $('c-ground').hidden = air;
  let hint;
  if (air) {
    if (!canChoose()) target = null;
    const stuck = f.systems.some(([key, level]) => key === 'as2' && level === 'bad');       // its emergency state, or silent
    const flies = free && ready && computer && !stuck, z = +$('c-z').value, inside = target && inFence(...target, z);
    $('c-stop').disabled = !reach;                          // on every page
    $('c-land').disabled = !(mine && reach && computer);
    $('c-force').hidden = !(mine && reach && computer && f.zone === 2);
    $('c-fly').disabled = !(flies && !k.running && inside);
    $('c-explore').disabled = !(flies && !k.running) || f.systems.some(([key, level]) => key === 'explorer' && level === 'off');
    if (sure !== $('c-force')) setText($('c-force'), 'Land here anyway');
    hint = k.deaf ? 'No reaction from the drone\'s software. Pilot: take over with the RC.' : isLost ? 'The data is old: only Stop and Land are sent.' : !ready ? (k.client === 'terminal' ? 'An operator client in a terminal commands it.' : 'No operator client here. The pilot has the RC.')
      : !computer && f.armed ? (BY_HAND.includes(f.mode) ? 'The pilot has it: RC8 is not in Offboard.' : f.mode === 'Land' ? 'PX4 lands it. Only the pilot can stop that, with the RC.' : `PX4 flies by itself: ${f.mode}.`)
      : stuck && !k.running ? 'Aerostack2 takes no goals: only Land is left.'
      : k.running ? `${DOING[k.running.split(' ')[0]] || k.running}.` : !mine ? '' : target
        ? (inside ? `To x ${target[0].toFixed(1)}, y ${target[1].toFixed(1)}, height ${z.toFixed(1)} m, around obstacles.` : 'That place is outside the fence.')
        : canChoose() ? 'Click a place on the map to fly there.' : 'Holding position. The planner is not running.';
  } else {
    target = null;
    typedHeight = false;
    $('c-restart').disabled = !free || computer;
    $('c-restart').classList.toggle('primary', free && !k.checked);
    $('c-check').disabled = !free || k.latched;
    $('c-takeoff').disabled = !(free && ready && k.checked && computer && !f.unfit);
    $('c-takeoff').classList.toggle('primary', !$('c-takeoff').disabled);
    if (sure !== $('c-takeoff')) setText($('c-takeoff'), 'Take off');
    hint = k.job ? `${k.job.step} …` : k.running ? `${DOING[k.running.split(' ')[0]] || k.running}.` : k.latched ? `Aerostack2 needs a restart before the next flight.${computer ? ' Pilot: switch RC8 off first.' : ''}`
      : !k.checked ? (computer ? 'Pilot: switch RC8 off, then run the check.' : 'Run the check before every takeoff.')
        : f.unfit ? `Not ready any more. ${f.unfit}` : computer ? 'Ready for takeoff.' : 'Checked. Pilot: switch RC8 to Offboard.';
  }
  setText($('c-hint'), hint);
  drawResult(air || k.job ? null : k.result);
  drawSoftware(k, free && !air);
}

let drawnResult = null;
function drawResult(result) {
  $('c-result').hidden = !result;
  if (!result || drawnResult === result.t) return;
  drawnResult = result.t;
  setLevel($('c-result').firstElementChild, result.ok ? 'ok' : 'bad');
  setText($('c-result').querySelector('b'), result.text);
  const item = ([ok, name, detail]) => { const li = document.createElement('li'); li.dataset.level = ok ? 'ok' : 'bad'; const text = document.createElement('span'); text.textContent = detail ? `${name}: ${detail}` : name; li.append(icon(ok ? 'ok' : 'bad'), text); return li; };
  $('c-failed').replaceChildren(...result.rows.filter(([ok]) => !ok).map(item));
  $('c-rows').replaceChildren(...result.rows.map(item));
  $('c-result').querySelector('details').hidden = !result.rows.length;
}

const unitRows = {};
function drawSoftware(k, allowed) {
  const box = $('c-software').lastElementChild;
  for (const [key, name, state] of k.units) {
    if (!unitRows[key]) {
      const row = document.createElement('div'), label = document.createElement('span'), value = document.createElement('span'), button = document.createElement('button');
      row.className = 'row';
      label.textContent = name;
      if (key === 'perception') row.title = 'Start it with the drone on the start mark, and leave it still for 60 s';
      button.type = 'button';
      button.addEventListener('click', () => command({ do: button.dataset.do, unit: key }));
      row.append(icon('off'), label, value, button);
      box.append(row);
      unitRows[key] = row;
    }
    const row = unitRows[key], button = row.lastElementChild, on = state === 'running' || state === 'starting';
    setLevel(row, UNIT_LEVEL[state] || 'off');
    setText(row.children[2], { terminal: 'in a terminal', missing: 'not installed' }[state] || state);
    button.dataset.do = on ? 'stop' : 'start';
    setText(button, on ? 'Stop' : 'Start');
    button.disabled = !allowed || state === 'terminal' || state === 'missing' || state === 'stopping';
  }
  const up = k.units.filter(([, , state]) => state === 'running' || state === 'terminal').length;
  setText($('c-software').firstElementChild, `Software: ${up} of ${k.units.length} running`);
}

$('c-take').addEventListener('click', () => command({ do: live.frame.control.holder === me ? 'release' : 'control' }));
for (const name of ['restart', 'check', 'land', 'explore']) $(`c-${name}`).addEventListener('click', () => command({ do: name }));
$('c-stop').addEventListener('click', () => command({ do: 'cancel' }));
$('c-fly').addEventListener('click', async () => { if (await command({ do: 'fly', x: target[0], y: target[1], z: +$('c-z').value })) { target = null; typedHeight = false; draw(); } });
twice($('c-takeoff'), () => `Press again: ${(+$('c-height').value).toFixed(1)} m`, () => command({ do: 'takeoff', height: +$('c-height').value }));
twice($('c-force'), () => 'Press again: it lands on the obstacle', () => command({ do: 'land', force: true }));
for (const id of ['c-z', 'c-height']) $(id).addEventListener('input', () => { typedHeight = typedHeight || id === 'c-z'; draw(); });

// canvases --------------------------------------------------------------
function readColours() {
  const style = getComputedStyle(document.documentElement);
  for (const name of ['surface', 'ink', 'ink-2', 'line', 'axis', 'series-1', 'series-2', 'raised']) css[name] = style.getPropertyValue(`--${name}`).trim();
}

/** The 2D context in CSS pixels, cleared; null while the canvas is not visible. */
function begin(canvas) {
  const w = canvas.clientWidth, h = canvas.clientHeight, dpr = window.devicePixelRatio || 1;
  if (!w || !h) return null;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) { canvas.width = Math.round(w * dpr); canvas.height = Math.round(h * dpr); }
  const c = canvas.getContext('2d');
  c.setTransform(dpr, 0, 0, dpr, 0, 0);
  c.clearRect(0, 0, w, h);
  c.font = '12px system-ui, "Segoe UI", Roboto, sans-serif';
  c.lineJoin = c.lineCap = 'round';
  return { c, w, h };
}

const steps = [0.1, 0.2, 0.5, 1, 2, 5, 10, 20, 50, 100];
const niceStep = (least) => steps.find((s) => s >= least) || 200;

/** Position now; between two recorded updates in a recording. */
function present() {
  const f = shown.frame;
  if (!f?.pos) return null;
  if (!rec) return f.pos;
  const i = rowAt(rec.rows, play.t), a = rec.rows[i], b = rec.rows[i + 1];
  if (!b || b[X] === null || a[X] === null) return f.pos;
  const s = Math.min(1, (play.t - a[T]) / (b[T] - a[T]));
  return [X, Y, Z].map((k) => a[k] + s * (b[k] - a[k]));
}

/** Fence, path and goal, and the obstacles up to NEARBY_M around them. */
const NEARBY_M = 8;
function fitBox() {
  const boxes = [], f = shown.frame, fence = shown.hello?.fence;
  if (fence) boxes.push([fence.x[0], fence.y[0], fence.x[1], fence.y[1]]);
  if (f?.goal) boxes.push([f.goal[0], f.goal[1], f.goal[0], f.goal[1]]);
  boxes.push([-1.5, -1.5, 1.5, 1.5]);
  for (const r of shown.rows) if (r[X] !== null) boxes.push([r[X], r[Y], r[X], r[Y]]);
  const [x0, y0, x1, y1] = boxes.reduce((a, b) => [Math.min(a[0], b[0]), Math.min(a[1], b[1]), Math.max(a[2], b[2]), Math.max(a[3], b[3])]);
  if (!shown.map) return [x0, y0, x1, y1];
  const [a0, b0, a1, b1] = shown.map.box, clamp = (v, low, high) => Math.min(high, Math.max(low, v));
  return [clamp(a0, x0 - NEARBY_M, x0), clamp(b0, y0 - NEARBY_M, y0), clamp(a1, x1, x1 + NEARBY_M), clamp(b1, y1, y1 + NEARBY_M)];
}

/** The map from above. As it was sent, it ends just under the ceiling limit; for another height it is made from the cells of 3D. */
function flatMap() {
  const v = shown.cells;
  if (cutAt === null || !v) return shown.map;
  const low = (shown.hello?.floor_z ?? 0) + 0.3, z = present()?.[2] ?? 1, key = `${cutAt} ${z.toFixed(1)}`;
  if (v.flat?.key === key) return v.flat;
  const first = Math.ceil((low - v.z0) / v.res - 0.5), cells = new Uint8Array(v.nx * v.ny), counts = new Uint32Array(127);
  for (let i = 0; i < v.faces.length; i += 4) {
    if (v.faces[i + 3] !== 4 && v.faces[i + 3] !== 6) continue;            // each cell has one of these two
    const k = v.faces[i + 2], middle = v.z0 + (k + 0.5) * v.res, n = v.faces[i + 1] * v.nx + v.faces[i];
    if (k < first || middle > cutAt) continue;
    cells[n] = Math.max(cells[n] & 127, Math.min(k - first, 126) + 1) | (cells[n] & 128) | (Math.abs(middle - z) <= 0.4 ? 128 : 0);
  }
  for (const cell of cells) if (cell) counts[(cell & 127) - 1]++;
  return (v.flat = { key, x0: v.x0, y0: v.y0, z0: v.z0 + first * v.res, top: cutAt, res: v.res, w: v.nx, h: v.ny, cells, counts });
}

function mapImage(map) {
  const pixel = (rgb) => new Uint32Array(new Uint8Array(rgb.concat(255)).buffer)[0], surface = rgbOf(css.surface), colour = [0];
  for (let level = 0; level < 127; level++) {
    const full = scale.at(map.z0 + (level + 0.5) * map.res);
    colour[level + 1] = pixel(full.map((v, i) => surface[i] + 0.4 * (v - surface[i])));      // faint: not at the drone's height
    colour[level + 129] = pixel(full);
  }
  const look = colour.join();
  if (map.look === look) return map.image;
  map.look = look;
  const canvas = document.createElement('canvas');
  canvas.width = map.w; canvas.height = map.h;
  const c = canvas.getContext('2d'), image = c.createImageData(map.w, map.h);
  const pixels = new Uint32Array(image.data.buffer);
  for (let y = 0, i = 0; y < map.h; y++) {
    for (let x = 0, to = (map.h - 1 - y) * map.w; x < map.w; x++) pixels[to++] = colour[map.cells[i++]];     // y points up
  }
  c.putImageData(image, 0, 0);
  return (map.image = canvas);
}

const NEAR_DRONE_M = 1, OBSTACLES = 0.6;         // OBSTACLES: their part of the colours in the smart mapping, the rest for the path
/** The one scale of map, height column, legend and timeline: at(z) is the colour of a height, red at `low`, purple at `high`.
 *  Also what the height column shows, `base` to `top`, and the cut. */
function heights() {
  const floor = shown.hello?.floor_z ?? 0, fence = shown.hello?.fence, z = present()?.[2] ?? 1, from = solid ? shown.cells : flatMap();
  let flown = 0;
  for (const r of shown.rows) if (r[Z] > flown) flown = r[Z];
  const cut = cutAt ?? Infinity;
  const highest = !from ? -Infinity : solid ? from.z0 + from.nz * from.res : Math.max(from.top, shown.map?.top ?? 0);      // of all obstacles
  const base = Math.floor(floor * 5) / 5, least = Math.max(fence ? Math.max(fence.z[1] * 1.08, flown) : Math.max(2, flown * 1.1), solid ? highest : 0);
  const top = base + Math.ceil((least - base) * 5 - 0.01) / 5;
  flown = Math.max(flown, floor + 1);
  const seen = Math.max(floor + 0.4, Math.min(cut, from ? highest : flown));  // of those that are shown

  // Smart: the colours go to the heights where something is to be seen, obstacles above the floor or the path.
  const sums = [0];
  if (from) from.counts.forEach((n, i) => { const middle = from.z0 + (i + 0.5) * from.res; sums.push(sums[i] + (middle > floor + 0.3 && middle <= cut ? n : 0)); });
  const total = sums[sums.length - 1], linear = (low, high) => ({ low, high, share: (v) => Math.min(1, Math.max(0, (v - low) / (high - low))) });
  const path = linear(floor, flown).share, below = (v) => {
    const s = Math.min(sums.length - 1, Math.max(0, (v - from.z0) / from.res)), i = Math.min(sums.length - 2, Math.floor(s));
    return (sums[i] + (s - i) * (sums[i + 1] - sums[i])) / total;
  };
  const near = Math.round(z * 5) / 5;
  const { low, high, share } = {
    smart: { low: floor, high: Math.max(seen, flown), share: (v) => (total ? OBSTACLES * below(v) + (1 - OBSTACLES) * path(v) : path(v)) },
    cut: linear(floor, seen),
    full: linear(floor, Math.max(highest, flown)),
    drone: linear(near - NEAR_DRONE_M, near + NEAR_DRONE_M),
  }[mapping];
  return { floor, base, top, cut, open: cut >= highest, low, high, at: (v) => rainbow(share(v)) };
}

/** The scale as a gradient between two heights; place(z) is where on the canvas. */
function gradient(c, place, low, high) {
  const g = c.createLinearGradient(0, place(low), 0, place(high));
  for (let i = 0; i <= 100; i++) g.addColorStop(i / 100, cssOf(scale.at(low + (i / 100) * (high - low))));
  return g;
}
const cssOf = (rgb) => `rgb(${rgb.map(Math.round)})`;

const DRONE_PX = 44;        // in 3D: its real size, but never smaller than this
function drawMap() {
  const on = begin($('map'));
  if (!on) return;
  const { c, w, h } = on, f = shown.frame, here = present(), { floor, cut, low, high } = scale;
  setText($('scale-low'), `${low.toFixed(1)} m`); setText($('scale-high'), `${high.toFixed(1)} m`);
  const strip = `linear-gradient(90deg, ${Array.from({ length: 25 }, (_, i) => cssOf(scale.at(low + (i / 24) * (high - low))))})`, ramp = document.querySelector('#legend .ramp');
  if (ramp.dataset.look !== strip) ramp.dataset.look = ramp.style.background = strip;
  if (view.mode === 'follow' && here) Object.assign(view, { x: here[0], y: here[1], z: here[2] });
  if (view.mode === 'fit') (solid ? fitSolid : fitFlat)(w, h, floor);
  const cam = solid ? camera(view, w, h) : null;
  /** Where (x, y, z) is on the canvas; null behind the camera. */
  const at = solid ? (x, y, z) => cam.at([x, y, z]) : (x, y) => [(x - view.x) * view.k + w / 2, h / 2 - (y - view.y) * view.k];
  const label = (text, x, y) => { c.lineWidth = 3; c.strokeStyle = css.surface; c.strokeText(text, x, y); c.fillStyle = css.ink; c.fillText(text, x, y); };
  const line = (from, to) => { const ends = solid ? cam.line(from, to) : [at(...from), at(...to)]; if (ends) { c.beginPath(); c.moveTo(...ends[0]); c.lineTo(...ends[1]); c.stroke(); } };
  const fence = shown.hello?.fence;

  if (solid) {
    const [x0, y0, x1, y1] = fitBox(), v = shown.cells, area = [x0 - 6, y0 - 6, x1 + 6, y1 + 6];
    if (v) [v.x0, v.y0, v.x0 + v.nx * v.res, v.y0 + v.ny * v.res].forEach((edge, i) => { area[i] = i < 2 ? Math.min(area[i], edge) : Math.max(area[i], edge); });      // under the whole map
    scene.draw(cam, v, { cut, scale, floorZ: floor, area, css });
    if (fence) {
      const corners = [[0, 0], [1, 0], [1, 1], [0, 1]].map(([i, j]) => [fence.x[i], fence.y[j]]);
      c.strokeStyle = css['ink-2']; c.lineWidth = 1; c.setLineDash([6, 4]);
      corners.forEach((p, i) => { const q = corners[(i + 1) % 4]; for (const z of [floor, fence.z[1]]) line([...p, z], [...q, z]); line([...p, floor], [...p, fence.z[1]]); });
      c.setLineDash([]);
    }
  } else {
    const step = niceStep(56 / view.k), [left, top] = [view.x - w / 2 / view.k, view.y + h / 2 / view.k];
    c.strokeStyle = css.line; c.lineWidth = 1; c.beginPath();
    for (let x = Math.ceil(left / step) * step; at(x, 0)[0] < w; x += step) { const px = Math.round(at(x, 0)[0]) + 0.5; c.moveTo(px, 0); c.lineTo(px, h); }
    for (let y = Math.floor(top / step) * step; at(0, y)[1] < h; y -= step) { const py = Math.round(at(0, y)[1]) + 0.5; c.moveTo(0, py); c.lineTo(w, py); }
    c.stroke();
    const m = flatMap();
    if (m) {
      c.imageSmoothingEnabled = false;
      c.drawImage(mapImage(m), ...at(m.x0, m.y0 + m.h * m.res), m.w * m.res * view.k, m.h * m.res * view.k);
    }
    if (fence) {
      const rect = (inset) => [...at(fence.x[0] + inset, fence.y[1] - inset), (fence.x[1] - fence.x[0] - 2 * inset) * view.k, (fence.y[1] - fence.y[0] - 2 * inset) * view.k];
      c.strokeStyle = css['ink-2']; c.lineWidth = 1.5; c.setLineDash([6, 4]); c.strokeRect(...rect(0));
      c.lineWidth = 1; c.setLineDash([]); c.strokeStyle = css.axis; c.strokeRect(...rect(fence.soft));
    }
    c.strokeStyle = css.ink; c.lineWidth = 2; c.beginPath(); c.moveTo(48, h - 12); c.lineTo(48 + step * view.k, h - 12); c.stroke();
    label(`${step} m`, 48, h - 19);
  }

  const part = solid ? 'cells' : 'map';
  if (rec && !rec.source[part]) { c.textAlign = 'center'; label(rec.parts[part].some(([, value]) => value) ? 'No obstacle map yet' : 'No obstacle map in this recording', w / 2, h - 14); c.textAlign = 'left'; }
  if (solid) drawPath(c, (x, y) => at(x, y, floor), 0.3);         // its shadow on the floor
  drawPath(c, at, 1);
  c.strokeStyle = css.ink; c.lineWidth = 1.5;
  line([-0.12, 0, floor], [0.12, 0, floor]); line([0, -0.12, floor], [0, 0.12, floor]);
  const start = at(0, 0, floor);
  if (start) { c.textAlign = 'right'; label('Start', start[0] - 7, start[1] + 15); c.textAlign = 'left'; }

  const middle = here && at(...here), yaw = f?.yaw || 0;
  if (middle && solid) {                // before the points, so that it does not hide their names
    c.strokeStyle = css.ink; c.lineWidth = 1.5; line(here, [here[0], here[1], floor]);
    const perMetre = view.k * cam.dist / cam.depth(here);
    drawDrone(c, cam, here, yaw, Math.max(1, DRONE_PX / (DRONE_M * perMetre)), f.armed, css);
  }

  /** A point with its name; in 3D with a line down to the floor. Marks are in ink: every other colour is a height. */
  const dot = ([x, y, z = floor], name, r = 6, colour = css.ink) => {
    const p = at(x, y, z);
    if (!p) return;
    if (solid && z > floor) { c.strokeStyle = colour; c.lineWidth = 1; line([x, y, z], [x, y, floor]); }
    c.beginPath(); c.arc(...p, r, 0, 7); c.fillStyle = colour; c.strokeStyle = css.surface; c.lineWidth = 2; c.fill(); c.stroke();
    if (name === 'Goal') { c.beginPath(); c.arc(...p, r - 3, 0, 7); c.fillStyle = css.surface; c.fill(); }
    if (name) { c.textAlign = 'center'; label(name, p[0], p[1] - r - 6); c.textAlign = 'left'; }
  };
  if (f?.goal && here) {
    c.strokeStyle = css.ink; c.lineWidth = 1.5; c.setLineDash([3, 5]); line(here, f.goal); c.setLineDash([]);
    dot(f.goal, 'Goal', 7);
  }
  if (f?.pad) dot(f.pad.slice(0, 2), 'Pad');
  if (f?.spot) dot(f.spot, 'Free place');
  if (target) dot([...target, +$('c-z').value], 'Fly here?');
  if (f?.lidar && f.apart > 0.2) dot(f.lidar, 'LiDAR position', 5, css['ink-2']);
  if (cursor) { const r = shown.rows[rowAt(shown.rows, cursor)]; if (r && r[X] !== null) dot([r[X], r[Y], r[Z]], clockTime(r[T]), 4); }

  if (middle && !solid) {
    c.beginPath();
    for (const [a, b] of [[13, 0], [-9, 8.5], [-5, 0], [-9, -8.5]]) c.lineTo(middle[0] + a * Math.cos(yaw) - b * Math.sin(yaw), middle[1] - a * Math.sin(yaw) - b * Math.cos(yaw));
    c.closePath(); c.strokeStyle = css.surface; c.lineWidth = 4; c.stroke(); c.fillStyle = css.ink; c.fill();
  }
}

function fitFlat(w, h) {
  const [x0, y0, x1, y1] = fitBox();
  Object.assign(view, { x: (x0 + x1) / 2, y: (y0 + y1) / 2, k: Math.min(200, (w - 48) / (x1 - x0), (h - 48) / (y1 - y0)) });
}

/** The box and what stands in it up to 1.6 m, seen from the present direction. */
function fitSolid(w, h, floor) {
  const [x0, y0, x1, y1] = fitBox(), k = view.k;
  Object.assign(view, { x: (x0 + x1) / 2, y: (y0 + y1) / 2, z: floor + 0.6, k: 5 });
  for (let i = 0; i < 4; i++) {
    const cam = camera(view, w, h);
    let share = 0;
    for (const x of [x0, x1]) for (const y of [y0, y1]) for (const z of [floor, floor + 1.6]) {
      const p = cam.at([x, y, z]);
      share = p ? Math.max(share, Math.abs(p[0] - w / 2) / (w / 2 - 20), Math.abs(p[1] - h / 2) / (h / 2 - 20)) : 9;
    }
    view.k = Math.min(200, view.k / share);
  }
  if (!Number.isFinite(view.k)) view.k = k;
}

/** The last minute strong, what is older pale. */
function drawPath(c, at, strength) {
  const rows = shown.rows, now = rec ? play.t : (rows.length ? rows[rows.length - 1][T] : 0);
  for (const old of [true, false]) {
    let last = null;
    c.beginPath();
    for (const r of rows) {
      if (r[T] > now) break;
      if (old ? r[T] > now - 60 : r[T] < now - 60.6) continue;
      const p = r[X] === null ? null : at(r[X], r[Y], r[Z]);
      if (!p) { last = null; continue; }
      if (!last) c.moveTo(...p);
      else if (Math.abs(p[0] - last[0]) + Math.abs(p[1] - last[1]) < 1.5) continue;
      else c.lineTo(...p);
      last = p;
    }
    c.globalAlpha = strength * (old ? 0.5 : 1);
    c.strokeStyle = css.surface; c.lineWidth = 5; c.stroke();
    c.strokeStyle = css.ink; c.lineWidth = 2; c.stroke();
  }
  c.globalAlpha = 1;
}

function drawHeight() {
  const on = begin($('height'));
  if (!on) return;
  const { c, w, h } = on, f = shown.frame, here = present(), fence = shown.hello?.fence;
  const { floor, base, top, cut, open } = scale;
  const sy = (z) => h - 14 - ((z - base) / (top - base)) * (h - 40), left = 34;       // style.css puts the slider #cut on it
  c.fillStyle = css['ink-2']; c.fillText('Height', 0, 11);
  c.strokeStyle = css.line; c.lineWidth = 1; c.textAlign = 'right';
  const step = niceStep((top - floor) / 7);
  for (let z = Math.ceil(floor / step) * step; z <= top; z += step) {
    const y = Math.round(sy(z)) + 0.5;
    c.beginPath(); c.moveTo(left, y); c.lineTo(w, y); c.stroke();
    c.fillText(`${+z.toFixed(1)}`, left - 6, y + 4);
  }
  c.textAlign = 'left';
  const shownTop = sy(Math.min(cut, top));
  c.fillStyle = gradient(c, sy, floor, top); c.fillRect(left, shownTop, 8, sy(floor) - shownTop);
  c.globalAlpha = 0.25; c.fillRect(left, sy(top), 8, shownTop - sy(top)); c.globalAlpha = 1;
  c.strokeStyle = css.axis; c.lineWidth = 3; c.beginPath(); c.moveTo(left, sy(floor)); c.lineTo(w, sy(floor)); c.stroke();
  if (fence) { c.strokeStyle = css['ink-2']; c.lineWidth = 1.5; c.setLineDash([6, 4]); c.beginPath(); c.moveTo(left, sy(fence.z[1])); c.lineTo(w, sy(fence.z[1])); c.stroke(); c.setLineDash([]); }
  const height = Math.min(solid ? cut : cutAt ?? shown.map?.top ?? top, top), slider = $(solid ? 'cut' : 'level');
  const text = !solid ? `Up to ${height.toFixed(1)} m` : open ? 'No cut' : `Cut ${height.toFixed(1)} m`;
  slider.min = base; slider.max = top; slider.value = height;
  slider.setAttribute('aria-valuetext', text);
  $('slice').hidden = solid || !shown.map;
  $('slice').className = cutAt === null ? '' : 'set';
  setText(document.querySelector('#slice span'), text);
  document.querySelector('#slice span').style.top = `${sy(height) - 19}px`;
  if (solid || cutAt !== null) {
    const y = Math.round(shownTop) + 0.5;
    c.strokeStyle = css.ink; c.lineWidth = 1; c.beginPath(); c.moveTo(left, y); c.lineTo(w, y); c.stroke();
    if (solid) { c.textAlign = 'right'; c.lineWidth = 3; c.strokeStyle = css.surface; c.strokeText(text, w, y - 5); c.fillStyle = css.ink; c.fillText(text, w, y - 5); c.textAlign = 'left'; }
  }
  if (f?.goal) { c.strokeStyle = css.ink; c.lineWidth = 2; c.beginPath(); c.arc(w - 8, sy(f.goal[2]), 4, 0, 7); c.stroke(); }
  if (here) {
    const y = sy(here[2]), x = w - 28;
    c.strokeStyle = css.ink; c.lineWidth = 1.5; c.beginPath(); c.moveTo(x, y); c.lineTo(x, sy(floor)); c.stroke();
    c.beginPath(); c.arc(x, y, 6, 0, 7); c.fillStyle = css.ink; c.strokeStyle = css.surface; c.lineWidth = 2; c.fill(); c.stroke();
  }
}

// timeline --------------------------------------------------------------
const TRACKS = [
  { key: Z, name: 'Height', unit: 'm', digits: 1, least: 1 },
  { key: SPEED, name: 'Speed', unit: 'm/s', digits: 1, least: 0.5 },
  { key: APART, name: 'LiDAR to PX4', unit: 'm', digits: 2, least: 0.6, limit: APART_LIMIT },
  { key: BATTERY, name: 'Battery', unit: '%', digits: 0, least: 100, limit: BATTERY_LOW },
];
const pilotOf = (mode) => (mode === null ? null : BY_HAND.includes(mode) ? 'By hand' : mode === 'Offboard' ? 'Computer' : `PX4 ${mode}`);
let axis = null;            // {t0, t1, x0, x1} of the last chart, for the pointer
let hover = null, held = false;         // where the pointer is over the chart, and whether it is down
let chartEnd = 0;           // in a recording: the right end of the time shown

function drawChart() {
  const on = $('chartbox').hidden ? null : begin($('chart'));
  if (!on) return;
  const { c, w, h } = on, all = shown.rows, left = w < 520 ? 88 : 128, right = w - 34;
  if (!all.length) { c.fillStyle = css['ink-2']; c.fillText('No data yet', left, h / 2); return; }
  const first = all[0][T], last = all[all.length - 1][T];
  let end = last;
  if (rec && windowS && last - first > windowS) {
    // It moves along with the moment played, which stays between 10 and 80 % of the width; not while somebody drags in it.
    if (!held) chartEnd = Math.min(play.t + 0.9 * windowS, Math.max(play.t + 0.2 * windowS, chartEnd));
    end = chartEnd = Math.min(last, Math.max(first + windowS, chartEnd));
  }
  const t0 = windowS ? Math.max(end - windowS, Math.min(first, end - 30)) : first, t1 = Math.max(end, t0 + 1);
  const rows = all.slice(rowAt(all, t0), rowAt(all, t1) + 1);
  const sx = (t) => left + ((t - t0) / (t1 - t0)) * (right - left);
  axis = { t0, t1, x0: left, x1: right };
  if (hover !== null && Math.abs(timeAt(hover) - cursor) > 0.01) point(timeAt(hover));       // the time under a resting pointer
  const at = shown.rows[rowAt(all, cursor ?? (rec ? play.t : last))];

  // who is flying
  c.fillStyle = css['ink-2']; c.fillText('Flown by', 0, 13);
  for (let i = 0; i < rows.length;) {
    const who = pilotOf(rows[i][MODE]);
    let j = i;
    while (j < rows.length && pilotOf(rows[j][MODE]) === who) j++;
    const a = Math.max(left, sx(rows[i][T])), b = sx(rows[Math.min(j, rows.length - 1)][T]);
    if (who) {
      c.fillStyle = who === 'Computer' ? css['series-1'] : who === 'By hand' ? css.axis : css['series-2'];
      c.fillRect(a, 2, Math.max(1, b - a - 2), 4);
      if (c.measureText(who).width < b - a - 8) { c.fillStyle = css.ink; c.fillText(who, a, 19); }
    }
    i = j;
  }

  const trackTop = 30, trackH = (h - trackTop - 20) / TRACKS.length;
  TRACKS.forEach((track, n) => {
    const y0 = trackTop + n * trackH, y1 = y0 + trackH - 9;
    let max = track.least;
    if (track.key !== BATTERY) { for (const r of rec ? all : rows) if (r[track.key] > max) max = r[track.key]; }     // a recording keeps its scale
    if (max > track.least) max = niceStep(max / 5) * Math.ceil(max / niceStep(max / 5));
    const sy = (v) => y1 - (Math.max(0, v) / max) * (y1 - y0);
    c.strokeStyle = css.line; c.lineWidth = 1; c.beginPath(); c.moveTo(left, Math.round(y1) + 0.5); c.lineTo(right, Math.round(y1) + 0.5); c.stroke();
    c.fillStyle = css['ink-2']; c.fillText(track.name, 0, y0 + 9);
    const limitY = track.limit ? sy(track.limit) + 4 : Infinity;     // where both do not fit, the limit is the more useful
    if (limitY > y0 + 20) c.fillText(`${+max.toFixed(1)}`, right + 5, y0 + 8);
    c.fillStyle = css.ink; c.font = c.font.replace('12px', '600 13px');
    c.fillText(at[track.key] === null ? '–' : `${num(at[track.key], track.digits)} ${track.unit}`, 0, y0 + 25);
    c.font = c.font.replace('600 13px', '12px');
    if (rows.every((r) => r[track.key] === null)) { c.fillStyle = css['ink-2']; c.fillText('No data', left + 6, (y0 + y1) / 2 + 4); return; }
    if (track.limit) { c.strokeStyle = css['ink-2']; c.setLineDash([6, 4]); c.beginPath(); c.moveTo(left, sy(track.limit)); c.lineTo(right, sy(track.limit)); c.stroke(); c.setLineDash([]); c.fillStyle = css['ink-2']; c.fillText(track.limit, right + 5, limitY); }
    line(c, rows, track.key, sx, sy, rec ? play.t : Infinity, track.key === Z ? gradient(c, sy, 0, max) : css['series-1']);
  });

  // time axis
  const stepT = [5, 10, 30, 60, 120, 300, 600, 1200, 3600].find((s) => (s / (t1 - t0)) * (right - left) > 64) || 7200;
  c.fillStyle = css['ink-2']; c.textAlign = 'center';
  const zone = new Date(t1 * 1000).getTimezoneOffset() * 60;           // round clock times
  for (let t = Math.ceil((t0 - zone) / stepT) * stepT + zone; t <= t1; t += stepT) {
    if (sx(t) > left + 16 && sx(t) < right - 16) c.fillText(stepT < 60 ? clockTime(t) : clockTime(t).slice(0, 5), sx(t), h - 4);
  }
  c.textAlign = 'left';
  const mark = (t, colour) => { const x = Math.round(sx(t)) + 0.5; c.strokeStyle = colour; c.lineWidth = 1; c.beginPath(); c.moveTo(x, 0); c.lineTo(x, h - 18); c.stroke(); };
  if (rec) mark(play.t, css.ink);
  if (cursor >= t0 && cursor <= t1) mark(cursor, css['ink-2']);
}

/** One series; per pixel column its lowest and highest value, so no peak is lost. After `now` pale. */
function line(c, rows, key, sx, sy, now, colour) {
  c.strokeStyle = colour; c.lineWidth = 2;
  for (const future of [false, true]) {
    let column = null, low = 0, high = 0, pen = false;
    const flush = () => { if (column === null) return; if (pen) c.lineTo(column, sy(low)); else c.moveTo(column, sy(low)); if (high !== low) c.lineTo(column, sy(high)); pen = true; };
    c.beginPath();
    for (const r of rows) {
      if (future ? r[T] < now : r[T] > now) continue;
      const v = r[key];
      if (v === null) { flush(); column = null; pen = false; continue; }
      const x = Math.round(sx(r[T]) * 2) / 2;
      if (x === column) { low = Math.min(low, v); high = Math.max(high, v); } else { flush(); column = x; low = high = v; }
    }
    flush();
    c.globalAlpha = future ? 0.45 : 1; c.stroke();
  }
  c.globalAlpha = 1;
}

let tableKey = null;
function drawTable() {
  if ($('tablebox').hidden) return;
  const now = rec ? play.t : Infinity, rows = [];
  let next = Infinity;
  for (let i = shown.rows.length - 1; i >= 0 && rows.length < 200; i--) {
    const r = shown.rows[i];
    if (r[T] <= now && r[T] <= next) { rows.push(r); next = r[T] - 1; }
  }
  const key = rows.length && Math.floor(rows[0][T]);
  if (key === tableKey) return;
  tableKey = key;
  document.querySelector('#tablebox tbody').replaceChildren(...rows.map((r) => {
    const tr = document.createElement('tr');
    for (const text of [clockTime(r[T]), r[MODE] || 'Disarmed', num(r[X], 2), num(r[Y], 2), num(r[Z], 2), num(r[SPEED], 2), num(r[APART], 2), num(r[BATTERY], 0)]) tr.insertCell().textContent = text;
    return tr;
  }));
}

let scheduled = false;
/** Draws once per screen refresh, however many things changed; nothing while the page is hidden. */
function draw() {
  if (scheduled) return;
  scheduled = true;
  requestAnimationFrame(() => { scheduled = false; scale = heights(); drawStatus(); drawText(); drawControl(); drawAlerts(); drawMap(); drawHeight(); drawChart(); drawTable(); });
}

// cameras ---------------------------------------------------------------
// One request at a time per camera, so a slow link gets fewer pictures, not older ones. Asked for only while shown.
const CAMERAS = { front: 'Front camera', down: 'Down camera' };
const cameras = Object.keys(CAMERAS).map((name) => {
  const box = $(`camera-${name}`), button = document.querySelector(`[data-camera="${name}"]`);
  return { name, box, button, image: box.querySelector('img'), note: box.querySelector('p'), on: false, asking: false, number: 0, t: 0 };
});

async function watch(cam) {
  if (cam.asking) return;
  cam.asking = true;
  while (cam.on && !rec && !document.hidden) {
    try {
      const response = await fetch(`api/camera/${cam.name}?after=${cam.number}`, { signal: AbortSignal.timeout(6000) });
      if (response.status === 200) {
        const url = URL.createObjectURL(await response.blob());
        cam.number = +response.headers.get('X-Number');
        cam.image.src = url;
        await cam.image.decode().catch(() => {});
        URL.revokeObjectURL(url);
        cam.t = performance.now();
      } else if (response.status !== 204) await new Promise((done) => { setTimeout(done, 2000); });
    } catch { await new Promise((done) => { setTimeout(done, 1000); }); }
  }
  cam.asking = false;
}

function showCamera(cam, on) {
  cam.on = on;
  kept.setItem(`camera-${cam.name}`, on ? '1' : '');
  cam.button.setAttribute('aria-pressed', String(on));
  if (!on) { cam.t = 0; cam.box.classList.remove('big'); }
  drawCameras();
  watch(cam);
}

function drawCameras() {
  $('cameras').hidden = Boolean(rec) || !liveServer;        // recordings have no pictures
  for (const cam of cameras) {
    cam.box.hidden = !cam.on || Boolean(rec) || !liveServer;
    const waited = (performance.now() - cam.t) / 1000;
    cam.box.classList.toggle('old', !cam.t || waited > 2.5);
    setText(cam.note, !cam.t ? `${CAMERAS[cam.name]}: no picture. Is it running?` : waited > 2.5 ? `Picture is ${waited.toFixed(0)} s old` : '');
    if (cam.on && !cam.asking) watch(cam);
  }
}
setInterval(drawCameras, 500);

// controls --------------------------------------------------------------
const press = (buttons, chosen) => buttons.forEach((b) => b.setAttribute('aria-pressed', String(b === chosen)));
const viewButtons = [...document.querySelectorAll('[data-view]')], windowButtons = [...document.querySelectorAll('[data-window]')], formButtons = [...document.querySelectorAll('[data-form]')], formViews = [$('flat'), $('solid')];
const scene = new Scene($('gl'));
if (!scene.gl) { $('solid').disabled = true; $('solid').title = 'This browser has no WebGL 2'; }

function setSolid(on) {
  solid = on && Boolean(scene.gl);
  kept.setItem('solid', solid ? '1' : '');
  press(formViews, formViews[+solid]);
  $('gl').hidden = $('cut').hidden = !solid;
  cutAt = null;
  if (solid) fetchPart('cells');
  draw();
}

function setView(mode) {
  if (mode === 'follow' && view.mode === 'fit') view.k = Math.max(view.k, 40);
  view.mode = mode;
  press(viewButtons, viewButtons.find((b) => b.dataset.view === mode));
  draw();
}
function setWindow(seconds) { windowS = seconds; press(windowButtons, windowButtons.find((b) => +b.dataset.window === seconds)); draw(); }
viewButtons.forEach((b) => b.addEventListener('click', () => setView(b.dataset.view)));
formViews.forEach((b, i) => b.addEventListener('click', () => setSolid(Boolean(i))));
for (const slider of [$('cut'), $('level')]) {
  slider.addEventListener('input', ({ target: { value, max } }) => { cutAt = solid && +value >= +max ? null : +value; fetchPart('cells'); draw(); });
  slider.addEventListener('dblclick', () => { cutAt = null; draw(); });
}
$('mapping').addEventListener('change', (e) => { mapping = e.target.value; kept.setItem('mapping', mapping); draw(); });
for (const cam of cameras) {
  cam.button.addEventListener('click', () => showCamera(cam, !cam.on));
  cam.box.addEventListener('click', () => { for (const other of cameras) other.box.classList.toggle('big', other === cam && !cam.box.classList.contains('big')); });
}
windowButtons.forEach((b) => b.addEventListener('click', () => setWindow(+b.dataset.window)));
formButtons.forEach((b) => b.addEventListener('click', () => {
  press(formButtons, b);
  $('chartbox').hidden = b.dataset.form !== 'chart';
  $('tablebox').hidden = b.dataset.form === 'chart';
  tableKey = null;
  draw();
}));

/** Zoom that keeps the world point under (px, py) where it is. */
function zoom(factor, px, py) {
  const w = $('map').clientWidth, h = $('map').clientHeight, k = Math.min(400, Math.max(2, view.k * factor));
  if (view.mode !== 'follow' && !solid) {
    view.x += (px - w / 2) * (1 / view.k - 1 / k);
    view.y -= (py - h / 2) * (1 / view.k - 1 / k);
  }
  view.k = k;
  if (view.mode === 'fit') setView('free'); else draw();
}
document.querySelectorAll('[data-zoom]').forEach((b) => b.addEventListener('click', () => zoom(+b.dataset.zoom, $('map').clientWidth / 2, $('map').clientHeight / 2)));

const map = $('map'), pointers = new Map();
/** The place under a pixel; in 3D the one at height z. */
const pointed = (px, py, z) => (solid ? camera(view, map.clientWidth, map.clientHeight).ground(px, py, z)
  : [view.x + (px - map.clientWidth / 2) / view.k, view.y - (py - map.clientHeight / 2) / view.k]);
let press0 = null;          // where the pointer went down, while it may still be a click
map.addEventListener('wheel', (e) => { e.preventDefault(); zoom(Math.exp(-e.deltaY * 0.0015), e.offsetX, e.offsetY); }, { passive: false });
map.addEventListener('pointerdown', (e) => { press0 = pointers.size ? null : [e.offsetX, e.offsetY]; pointers.set(e.pointerId, [e.offsetX, e.offsetY]); map.setPointerCapture(e.pointerId); });
map.addEventListener('pointerup', (e) => {
  if (!press0 || Math.hypot(e.offsetX - press0[0], e.offsetY - press0[1]) > 6 || !canChoose()) return;
  if (!target && !typedHeight) $('c-z').value = Math.max(0.5, present()?.[2] ?? 1).toFixed(1);
  target = pointed(e.offsetX, e.offsetY, +$('c-z').value) || target;
  draw();
});
for (const type of ['pointerup', 'pointercancel']) map.addEventListener(type, (e) => pointers.delete(e.pointerId));
map.addEventListener('pointerleave', () => setText($('where'), ''));
map.addEventListener('pointermove', (e) => {
  const now = [e.offsetX, e.offsetY], before = pointers.get(e.pointerId);
  if (!before) {
    if (solid) { setText($('where'), 'Drag: turn, up to a view from below. With Shift: move. With Ctrl: up and down. Wheel: closer'); return; }
    const [x, y] = pointed(...now), here = present();
    setText($('where'), `x ${x.toFixed(1)}  y ${y.toFixed(1)} m${here ? `, ${Math.hypot(x - here[0], y - here[1]).toFixed(1)} m from the drone` : ''}`);
    return;
  }
  // One finger scrolls the page on a phone, and turns the 3D view sideways; two move or turn, and zoom.
  if (e.pointerType === 'touch' && pointers.size < 2 && !solid) return;
  const other = [...pointers].find(([id]) => id !== e.pointerId)?.[1], share = other ? 0.5 : 1;
  pointers.set(e.pointerId, now);
  const dx = (now[0] - before[0]) * share, dy = (now[1] - before[1]) * share;
  if (solid && (e.ctrlKey || e.metaKey)) {
    if (view.mode !== 'free') setView('free');
    view.z += dy / view.k / Math.max(0.3, Math.cos(view.el));
  } else if (solid && !e.shiftKey && !(e.buttons & 6)) {
    view.az += dx * 0.008;
    view.el = Math.min(1.55, Math.max(-1.55, view.el + dy * 0.006));      // below 0: from under the floor
  } else {
    if (view.mode !== 'free') setView('free');
    const tilt = Math.sin(view.el), ahead = solid ? dy / (tilt < 0 ? Math.min(-0.2, tilt) : Math.max(0.2, tilt)) : dy, turn = solid ? view.az : 0;
    view.x -= (dx * Math.cos(turn) - ahead * Math.sin(turn)) / view.k;
    view.y += (dx * Math.sin(turn) + ahead * Math.cos(turn)) / view.k;
  }
  if (other) zoom(Math.hypot(now[0] - other[0], now[1] - other[1]) / Math.max(20, Math.hypot(before[0] - other[0], before[1] - other[1])), (now[0] + other[0]) / 2, (now[1] + other[1]) / 2);
  draw();
});

map.addEventListener('contextmenu', (e) => { if (solid) e.preventDefault(); });

const chart = $('chart'), tip = $('tip');
function point(t) {
  cursor = t;
  tip.hidden = t === null;
  if (t !== null) {
    const r = shown.rows[rowAt(shown.rows, t)], lines = [[clockTime(r[T]), pilotOf(r[MODE]) || 'Disarmed']];
    for (const k of TRACKS) lines.push([k.name, r[k.key] === null ? '–' : `${num(r[k.key], k.digits)} ${k.unit}${k.limit ? ` (limit ${k.limit})` : ''}`]);
    tip.replaceChildren(...lines.map(([name, value]) => { const d = document.createElement('div'), s = document.createElement('span'), b = document.createElement('b'); s.textContent = name; b.textContent = value; d.append(s, b); return d; }));
    const x = chart.offsetLeft + axis.x0 + ((t - axis.t0) / (axis.t1 - axis.t0)) * (axis.x1 - axis.x0);
    tip.style.left = `${x + 14 + tip.offsetWidth > $('timeline').clientWidth ? x - 14 - tip.offsetWidth : x + 14}px`;
    tip.style.top = `${chart.offsetTop + 28}px`;
  }
  draw();
}
const timeAt = (x) => Math.min(axis.t1, Math.max(axis.t0, axis.t0 + ((x - axis.x0) / (axis.x1 - axis.x0)) * (axis.t1 - axis.t0)));
function follow(e) {
  hover = axis && e.offsetX >= axis.x0 - 4 ? e.offsetX : null;
  point(hover === null ? null : timeAt(hover));
  if (rec && held && hover !== null) seek(cursor);
}
chart.addEventListener('pointermove', follow);
chart.addEventListener('pointerdown', (e) => { held = true; chart.setPointerCapture(e.pointerId); follow(e); });
chart.addEventListener('lostpointercapture', () => { held = false; draw(); });
for (const type of ['pointerleave', 'blur']) chart.addEventListener(type, () => { hover = null; point(null); });
chart.addEventListener('keydown', (e) => {
  const step = { ArrowLeft: -1, ArrowRight: 1 }[e.key];
  if (!step || !axis) return;
  e.preventDefault();
  hover = null;
  point(Math.min(axis.t1, Math.max(axis.t0, (cursor ?? (rec ? play.t : axis.t1)) + (step * (axis.t1 - axis.t0)) / 100)));
});

function togglePlay() {
  if (!rec) return;
  const rows = rec.rows;
  if (!play.on && play.t >= rows[rows.length - 1][T]) play.t = rows[0][T];
  play.on = !play.on;
  lastTick = performance.now();
  seek(play.t);
  requestAnimationFrame(tick);
}
$('play').addEventListener('click', togglePlay);
$('seek').addEventListener('input', (e) => seek(rec.rows[0][T] + +e.target.value));
$('source').addEventListener('change', (e) => openFlight(e.target.value));
document.addEventListener('keydown', (e) => { if (e.key === ' ' && rec && !e.target.closest('button, select, input')) { e.preventDefault(); togglePlay(); } });

$('csv').addEventListener('click', () => {
  const lines = ['time,x_m,y_m,height_m,speed_m_s,lidar_to_px4_m,battery_pct,mode', ...shown.rows.map((r) => [new Date(r[T] * 1000).toISOString(), ...r.slice(1).map((v) => v ?? '')].join(','))];
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([lines.join('\n') + '\n'], { type: 'text/csv' }));
  a.download = rec ? rec.name.replace('.jsonl', '.csv') : `live_${new Date().toISOString().slice(0, 19).replace(/[-:]/g, '')}.csv`;
  a.click();
  URL.revokeObjectURL(a.href);
});

function setTheme(theme) {
  document.documentElement.dataset.theme = theme;
  setText($('theme'), theme === 'dark' ? 'Light' : 'Dark');
  readColours();
  draw();
}
$('theme').addEventListener('click', () => {
  const theme = document.documentElement.dataset.theme === 'dark' ? 'light' : 'dark';
  kept.setItem('theme', theme);
  setTheme(theme);
});

setTheme(kept.getItem('theme') || 'dark');
const saved = kept.getItem('mapping');
if ([...$('mapping').options].some((o) => o.value === saved)) mapping = $('mapping').value = saved;
setSolid(Boolean(kept.getItem('solid') ?? ALONE));
for (const cam of cameras) if (kept.getItem(`camera-${cam.name}`)) showCamera(cam, true);
new ResizeObserver(draw).observe(document.querySelector('main'));
listFlights();
connect();
