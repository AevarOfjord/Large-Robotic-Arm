import { createView } from './arm3d.js';

const $ = (id) => document.getElementById(id);
const TINTS = ['#e0702f', '#2f6f9f', '#4f93bf', '#c99a1c', '#7a5ea8'];
const el = (tag, props = {}, ...kids) => {
  const n = Object.assign(document.createElement(tag), props);
  n.append(...kids);
  return n;
};

// ---- talking to the server ----
async function get(path) {
  const r = await fetch(`/api/${path}`);
  if (!r.ok) throw new Error((await r.json()).error);
  return r.json();
}
async function post(action, data = {}) {
  try {
    const r = await fetch(`/api/${action}`, {
      method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(data),
    });
    if (r.ok) return true;
    toast((await r.json()).error);
  } catch {
    toast('The control app is not running. Start it again with "armctl run".');
  }
  return false;
}
let toastTimer;
function toast(text) {
  $('toast').textContent = text;
  $('toast').hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { $('toast').hidden = true; }, 6000);
}
const speed = () => $('speed').value / 100;

// ---- hold-to-move buttons ----
let letGo = null;
function holdButton(button, action, data) {
  const press = () => {
    if (button.disabled || letGo) return;
    button.classList.add('held');
    const started = post(action, { ...data, speed: speed() });
    const renew = setInterval(() => post('hold'), 150);
    letGo = async () => {
      letGo = null;
      clearInterval(renew);
      button.classList.remove('held');
      await started;              // so the release cannot overtake the start
      post('release');
    };
  };
  button.addEventListener('pointerdown', (e) => {
    if (e.button !== 0) return;
    button.setPointerCapture(e.pointerId);
    press();
  });
  for (const t of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur']) button.addEventListener(t, () => letGo?.());
  button.addEventListener('keydown', (e) => {
    if (e.key !== ' ' && e.key !== 'Enter') return;
    e.preventDefault();
    if (!e.repeat) press();
  });
  button.addEventListener('keyup', () => letGo?.());
  button.addEventListener('contextmenu', (e) => e.preventDefault());
}
addEventListener('blur', () => letGo?.());
document.addEventListener('visibilitychange', () => { if (document.hidden) letGo?.(); });

// ---- page ----
const config = await get('config');
const view = createView($('view'), config, TINTS);
const movers = [];      // everything that needs a ready arm

const rows = config.joints.map((j, i) => {
  const angle = el('span', { className: 'angle' });
  const mark = el('i');
  const minus = el('button', { textContent: '−', ariaLabel: `${j.name}, negative direction` });
  const plus = el('button', { textContent: '+', ariaLabel: `${j.name}, positive direction` });
  holdButton(minus, 'jog_joint', { joint: i, direction: -1 });
  holdButton(plus, 'jog_joint', { joint: i, direction: 1 });
  movers.push(minus, plus);
  const row = el('div', { className: 'joint' }, minus,
    el('div', {}, el('div', { className: 'top' }, el('span', { textContent: j.name }), angle),
      el('div', { className: 'travel', title: `${j.min}° to ${j.max}°` }, mark)), plus);
  row.style.setProperty('--tint', TINTS[i]);
  row.addEventListener('pointerenter', () => view.highlight(i));
  row.addEventListener('pointerleave', () => view.highlight(-1));
  $('joints').append(row);
  return { angle, mark, ...j };
});

const reading = el('p', { className: 'reading' });
$('tip').append(reading);
for (const [text, axis, direction] of [
  ['Forward', 'x', 1], ['Left', 'y', 1], ['Up', 'z', 1], ['Tilt up', 'tilt', -1],
  ['Back', 'x', -1], ['Right', 'y', -1], ['Down', 'z', -1], ['Tilt down', 'tilt', 1]]) {
  const b = el('button', { textContent: text });
  holdButton(b, 'jog_line', { axis, direction });
  movers.push(b);
  $('tip').append(b);
}

$('speed').addEventListener('input', () => { $('speedOut').textContent = `${$('speed').value} %`; });
$('grip').addEventListener('input', () => { $('gripOut').textContent = `${$('grip').value} % open`; });
$('grip').addEventListener('change', () => post('grip', { value: +$('grip').value }));
$('stop').addEventListener('click', () => post('stop'));
$('park').addEventListener('click', () => post('park'));
addEventListener('keydown', (e) => {
  if (e.key === 'Escape' && !$('homeDialog').open) { e.preventDefault(); post('stop'); }
});
$('homeDialog').addEventListener('close', () => {
  if ($('homeDialog').returnValue === 'home') post('home', { rested: true });
});
let fix = null;
$('fix').addEventListener('click', () => fix?.());
movers.push($('park'), $('grip'));

// ---- program ----
let steps = [];
try { steps = JSON.parse(localStorage.getItem('program')) ?? []; } catch { /* start empty */ }
let state = null, ready = false;

function draw() {
  localStorage.setItem('program', JSON.stringify(steps));
  $('empty').hidden = steps.length > 0;
  $('steps').replaceChildren(...steps.map((s, i) => {
    const what = el('span', { className: 'what' });
    if (s.kind === 'grip' || s.kind === 'wait') {
      const input = el('input', { type: 'number', min: 0, max: s.kind === 'grip' ? 100 : 3600, step: s.kind === 'grip' ? 5 : 0.5, value: s.value,
        ariaLabel: s.kind === 'grip' ? 'Jaw opening in percent' : 'Seconds to wait' });
      input.addEventListener('change', () => {
        s.value = Math.min(Math.max(+input.value || 0, 0), +input.max);
        draw();
      });
      what.append(s.kind === 'grip' ? 'Jaws to ' : 'Wait ', input, s.kind === 'grip' ? ' % open' : ' s');
    } else {
      const how = el('select', { ariaLabel: 'How to move there' },
        el('option', { value: 'move', textContent: 'Move' }), el('option', { value: 'line', textContent: 'Line' }));
      how.value = s.kind;
      how.addEventListener('change', () => { s.kind = how.value; draw(); });
      const go = el('button', { textContent: 'Go', title: s.joints.map((a, k) => `${config.joints[k].name} ${a.toFixed(1)}°`).join('\n') });
      go.disabled = !ready;
      go.className = 'go';
      go.addEventListener('click', () => post('move', { joints: s.joints, speed: speed() }));
      what.append(how, ` to position ${steps.slice(0, i + 1).filter((t) => t.joints).length} `, go);
    }
    const up = el('button', { textContent: '↑', ariaLabel: `Move step ${i + 1} up`, disabled: i === 0 });
    up.addEventListener('click', () => { steps.splice(i - 1, 0, steps.splice(i, 1)[0]); draw(); });
    const cut = el('button', { textContent: '×', ariaLabel: `Remove step ${i + 1}` });
    cut.addEventListener('click', () => { steps.splice(i, 1); draw(); });
    return el('li', {}, what, up, cut);
  }));
  $('play').disabled = !ready || !steps.length;
  $('save').disabled = !steps.length;
}
const append = (s) => { steps.push(s); draw(); $('steps').lastElementChild.scrollIntoView({ block: 'nearest' }); };
$('addMove').addEventListener('click', () => append({ kind: 'move', joints: state.joints.map((a) => +a.toFixed(3)) }));
$('addGrip').addEventListener('click', () => append({ kind: 'grip', value: +$('grip').value }));
$('addWait').addEventListener('click', () => append({ kind: 'wait', value: 1 }));
$('play').addEventListener('click', () => post('play', { steps, loops: $('loop').checked ? 0 : 1, speed: speed() }));

async function listPrograms(selected = '') {
  const names = await get('programs');
  $('open').replaceChildren(el('option', { value: '', textContent: names.length ? 'Open' : 'None saved' }),
    ...names.map((n) => el('option', { value: n, textContent: n })));
  $('open').value = selected;
}
$('save').addEventListener('click', async () => {
  const name = $('name').value.trim();
  if (!name) { $('name').focus(); return toast('Type a name for the program first.'); }
  if (await post('save', { name, steps })) { toast(`Saved ${name}.`); listPrograms(name); }
});
$('open').addEventListener('change', async () => {
  const name = $('open').value;
  if (!name) return;
  try {
    steps = await get(`programs/${encodeURIComponent(name)}`);
    $('name').value = name;
    draw();
  } catch (e) { toast(e.message); }
});
$('remove').addEventListener('click', async () => {
  const name = $('open').value;
  if (!name) return toast('Pick a saved program to delete.');
  if (confirm(`Delete the saved program ${name}?`) && await post('delete', { name })) listPrograms();
});

// ---- live state ----
const LOOK = {
  offline: (s) => ['Arm not connected', s.reason, 'Connect again', () => post('reconnect')],
  needs_home: (s) => ['Needs homing', s.reason ? `The arm stopped because ${s.reason}.` : 'The arm does not know its position yet.',
    'Home the arm', () => $('homeDialog').showModal()],
  stop_button: () => ['Red button pressed', 'The motors are on and hold the arm. Release the button, then continue.', 'Continue', () => post('resume')],
  homing: () => ['Homing', 'Keep clear of the arm.'],
  waiting: () => ['Busy', ''],
};
let lastMessage = null;
function show(s) {
  state = s;
  view.update(s.status === 'needs_home' ? config.home : s.joints, s.grip);
  const [title, detail, label, act] = LOOK[s.status]?.(s) ?? [
    s.activity ?? (s.status === 'moving' ? 'Moving' : 'Ready'),
    s.activity === 'Playing' && s.step != null ? `Step ${s.step + 1}` : config.simulated ? 'Simulated arm. Nothing real will move.' : ''];
  $('status').textContent = title;
  $('detail').textContent = detail ?? '';
  $('fix').hidden = !label || !!s.activity;
  $('fix').textContent = label ?? '';
  $('fix').className = 'primary';
  fix = act;

  const known = s.status !== 'needs_home' && s.status !== 'homing';
  rows.forEach((r, i) => {
    r.angle.textContent = known ? `${s.joints[i].toFixed(1)}°` : 'unknown';
    r.mark.hidden = !known;
    r.mark.style.left = `${Math.min(Math.max((s.joints[i] - r.min) / (r.max - r.min), 0), 1) * 100}%`;
  });
  reading.textContent = known
    ? `${s.tip.x.toFixed(0)} mm forward, ${Math.abs(s.tip.y).toFixed(0)} ${s.tip.y < 0 ? 'right' : 'left'}, ${s.tip.z.toFixed(0)} up` : 'Position unknown';
  if (s.grip != null && document.activeElement !== $('grip')) {
    $('grip').value = s.grip;
    $('gripOut').textContent = `${s.grip} % open`;
  }
  const now = s.status === 'ready' && !s.activity;
  if (now !== ready) {
    ready = now;
    for (const b of movers) b.disabled = !ready && !b.classList.contains('held');
    for (const b of document.querySelectorAll('.go')) b.disabled = !ready;
    $('play').disabled = !ready || !steps.length;
    $('addMove').disabled = !ready;
  }
  [...$('steps').children].forEach((li, i) => li.classList.toggle('now', i === s.step));
  if (lastMessage !== null && s.message.id !== lastMessage) toast(s.message.text);
  lastMessage = s.message.id;
}

for (const b of [...movers, $('addMove')]) b.disabled = true;
draw();
listPrograms();
(async function poll() {
  try { show(await get('state')); } catch {
    $('status').textContent = 'Control app closed';
    $('detail').textContent = 'Start it again with "armctl run", then reload this page.';
    $('fix').hidden = true;
  }
  setTimeout(poll, 100);
}());
