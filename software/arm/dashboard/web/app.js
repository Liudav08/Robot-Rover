import { createView } from './arm3d.js';
import { cameraStatus, setUpCamera } from './camera.js';

const $ = (id) => document.getElementById(id);
const JOINTS = {
  shoulder_pan: 'Base', shoulder_lift: 'Shoulder', elbow_flex: 'Elbow',
  wrist_flex: 'Wrist flex', wrist_roll: 'Wrist roll', gripper: 'Gripper',
};
const STATES = {
  off: ['Not connected', 'Connect the arms, or try practice mode without them.'],
  limp: ['Ready', 'Motors are off. Move the arms by hand to check the picture follows.'],
  matching: ['Catching up with the leader', 'Moving slowly until the arms match. Press space to stop.'],
  following: ['Following the leader', 'Press space to stop.'],
  returning: ['Going to rest', 'Keep clear of the arms. Press space to stop.'],
  holding: ['Holding still', 'Motors are on and holding this pose.'],
  stalled: ['Not responding', 'Stop may not work. Hold the follower, then unplug its 12 V power.'],
};
const MOVING = ['matching', 'following', 'returning'];
const HISTORY = 8;                 // seconds shown in the small graphs
const WIDE_GAP = 10;               // a difference worth pointing out while following

let now = null;                    // latest update from the program
let history = [];                  // {time, leader, follower}
let view = null;
let hover = null;                  // seconds ago, while pointing at a graph
let lost = false;                  // has the connection to the program failed?
let stalled = false;               // the program runs, but the part that moves the arms doesn't

const units = (name, value) => name === 'gripper' ? `${Math.round(value)}%` : `${value.toFixed(1)}°`;
const isMoving = () => now && MOVING.includes(now.state);

// Connection to the program

let socket;
let nextId = 1;
const waiting = new Map();

function openSocket() {
  socket = new WebSocket(`ws://${location.host}/live`);
  socket.onmessage = ({ data }) => {
    const message = JSON.parse(data);
    if (message.update) return update(message.update, message.stalled);
    const promise = waiting.get(message.reply);
    waiting.delete(message.reply);
    if (message.error) promise?.reject(Object.assign(new Error(message.error), { identity: message.identity }));
    else promise?.resolve(message.result);
  };
  socket.onclose = () => {
    for (const promise of waiting.values()) promise.reject(new Error('Lost the dashboard program.'));
    waiting.clear();
    now = null;
    lost = true;
    history = [];
    draw();
    setTimeout(openSocket, 1000);
  };
}

function send(command, options) {
  if (socket.readyState !== WebSocket.OPEN) return Promise.reject(new Error('The dashboard program is not running.'));
  const id = nextId++;
  socket.send(JSON.stringify({ id, command, options }));
  return new Promise((resolve, reject) => waiting.set(id, { resolve, reject }));
}

/** Send a command and show any problem in the bar at the top. */
const tell = (command, options) => send(command, options).catch((error) => showMessage('error', error.message));

function update(snapshot, isStalled) {
  const first = !now;
  const wasMoving = isMoving();
  now = snapshot;
  stalled = isStalled;
  // Whatever was clicked last must not catch the space bar
  if (isMoving() && !wasMoving) document.activeElement?.blur();
  const { leader, follower } = now.arms;
  if (leader || follower) {
    const time = performance.now() / 1000;
    history.push({ time, leader: leader?.angles, follower: follower?.angles });
    while (history[0].time < time - HISTORY - .5) history.shift();
  } else {
    history = [];
  }
  view?.set('leader', drawable(leader));
  view?.set('follower', drawable(follower));
  view?.set('rest', now.rest);
  draw();
  if (first && now.state === 'off' && !$('setup').open) openSetup();
}

// Drawing

/** The pose to draw. A joint that has never answered is drawn at its middle. */
const drawable = (arm) => arm && Object.fromEntries(Object.keys(JOINTS).map((name) => [name, arm.angles[name] ?? 0]));

const setText = (element, text) => { if (element.textContent !== text) element.textContent = text; };

let clearing;
let fromProgram = false;           // is the message showing one from the program's updates?
function showMessage(level, text, program = false) {
  fromProgram = program;
  clearTimeout(clearing);
  // Good news clears itself. Warnings and errors stay until read.
  if (level === 'good') clearing = setTimeout(() => { $('message').hidden = true; }, 6000);
  $('message').hidden = !text;
  $('message').dataset.level = level;
  setText($('message-text'), text || '');
}

function gaps() {
  const { leader, follower } = now?.arms || {};
  if (!leader || !follower) return [];
  return Object.keys(JOINTS)
    .map((name) => ({ name, gap: Math.abs(leader.angles[name] - follower.angles[name]) || 0 }))
    .sort((a, b) => b.gap - a.gap);
}

let lastMessage = 0;
function draw() {
  const state = now && (stalled ? 'stalled' : now.state);
  const arms = now?.arms || {};
  const any = Boolean(arms.leader || arms.follower);
  const moving = isMoving();
  document.body.dataset.state = state || 'lost';

  let [title, subtitle] = STATES[state] || (lost
    ? ['Program not running', 'Start it again in the terminal. This page reconnects by itself.'] : ['Starting…', '']);
  if (now?.practice && any) title += ' (practice)';
  setText($('title'), title);
  setText($('subtitle'), subtitle);
  document.title = any ? `${title} · SO-101 arms` : 'SO-101 arms';

  const message = now?.message;
  if (message && message.id !== lastMessage) {
    lastMessage = message.id;
    showMessage(message.level, message.text, true);
  } else if (!message && lastMessage) {
    lastMessage = 0;
    if (fromProgram) showMessage('good', '');
  }

  const missing = !arms.leader ? 'leader' : !arms.follower ? 'follower' : null;
  $('connect').hidden = !now || !missing || moving;
  $('connect').classList.toggle('primary', !any);
  setText($('connect'), any ? `Connect ${missing}` : 'Connect arms');
  for (const id of ['speed', 'off', 'home', 'disconnect', 'save', 'joints']) $(id).hidden = !any;
  $('follow').hidden = !any || moving;
  $('stop').hidden = !moving;
  $('reset-rest').hidden = !any || moving || !now.rest_saved;
  document.querySelector('footer').hidden = !any;
  $('off').disabled = !arms.leader?.on && !arms.follower?.on;
  $('home').disabled = moving;
  $('follow').disabled = !arms.leader || !arms.follower;
  $('save').disabled = moving || !any;
  $('disconnect').disabled = Boolean(arms.leader?.on || arms.follower?.on);
  const speed = document.querySelector(`#speed input[value="${now?.speed}"]`);
  if (speed) speed.checked = true;

  drawJoints();
  drawChecks();
}

const cards = {};
for (const [name, label] of Object.entries(JOINTS)) {
  const card = document.createElement('article');
  card.className = 'joint';
  const row = (role) => `
    <div class="arm ${role}" title="${role === 'leader' ? 'Leader' : 'Follower'}">
      <i class="swatch ${role}"></i><span class="angle"></span><span class="temp"></span>
    </div>`;
  card.innerHTML = `
    <header><h3>${label}</h3><span class="when"></span></header>
    <div class="main"><span></span><small></small></div>
    <canvas role="img" aria-label="${label}: last ${HISTORY} seconds"></canvas>
    ${row('leader')}${row('follower')}`;
  $('joints').append(card);
  const canvas = card.querySelector('canvas');
  canvas.onpointermove = (event) => { hover = HISTORY * (1 - event.offsetX / canvas.clientWidth); };
  canvas.onpointerleave = () => { hover = null; };
  const find = (selector) => card.querySelector(selector);
  cards[name] = { canvas, when: find('.when'), main: find('.main'), value: find('.main span'), unit: find('.main small') };
  for (const role of ['leader', 'follower']) {
    cards[name][role] = { row: find(`.arm.${role}`), angle: find(`.${role} .angle`), temp: find(`.${role} .temp`) };
  }
}

/** The big number is the difference between the arms, or the angle when there's only one. */
function drawJoints() {
  const arms = now?.arms || {};
  const time = history.at(-1)?.time;
  // Pointing at any graph shows that moment on every card
  const past = hover === null || !history.length ? null
    : history.reduce((best, h) => Math.abs(time - hover - h.time) < Math.abs(time - hover - best.time) ? h : best);
  const roles = ['leader', 'follower'].filter((role) => arms[role]);

  for (const [name, card] of Object.entries(cards)) {
    const values = roles.map((role) => (past ? past[role] : arms[role].angles)?.[name]);
    const silent = !past && roles.some((role) => arms[role].silent.includes(name));
    const known = values.every((value) => value !== undefined);
    const gap = known && values.length === 2 ? Math.abs(values[0] - values[1]) : null;
    const wide = now?.state === 'following' && gap > WIDE_GAP;
    setText(card.value, silent ? 'No answer' : !known || !values.length ? '–'
      : (wide ? '! ' : '') + units(name, gap ?? values[0]));
    setText(card.unit, gap === null || silent ? '' : 'apart');
    card.main.classList.toggle('wide', wide);
    card.main.classList.toggle('bad', silent);
    setText(card.when, past ? `${(time - past.time).toFixed(1)} s ago` : '');

    for (const role of ['leader', 'follower']) {
      const { row, angle, temp } = card[role];
      const arm = arms[role];
      row.hidden = !arm;
      if (!arm) continue;
      const value = values[roles.indexOf(role)];
      const note = past ? '' : arm.silent.includes(name) ? ' no answer' : arm.switched_off.includes(name) ? ' off' : '';
      setText(angle, (value === undefined ? '–' : units(name, value)) + note);
      setText(temp, arm.temps[name] === undefined ? '' : `${arm.temps[name]} °C`);
      temp.classList.toggle('hot', arm.hot.includes(name));
    }
    drawGraph(card.canvas, name, time, past);
  }
}

const colours = {};
function readColours() {
  const css = getComputedStyle(document.documentElement);
  for (const name of ['leader', 'follower', 'line', 'muted']) colours[name] = css.getPropertyValue(`--${name}`).trim();
}
readColours();
matchMedia('(prefers-color-scheme: dark)').addEventListener('change', readColours);

function drawGraph(canvas, name, time, past) {
  const ratio = devicePixelRatio || 1;
  const width = canvas.clientWidth, height = canvas.clientHeight;
  if (canvas.width !== Math.round(width * ratio) || canvas.height !== Math.round(height * ratio)) {
    canvas.width = Math.round(width * ratio);
    canvas.height = Math.round(height * ratio);
  }
  const ink = canvas.getContext('2d');
  ink.setTransform(ratio, 0, 0, ratio, 0, 0);
  ink.clearRect(0, 0, width, height);
  // The scale is the joint's whole range, so graphs keep still and small jitter looks small
  const arms = now?.arms || {};
  const range = (arms.follower || arms.leader)?.ranges[name] || [-100, 100];
  const x = (t) => width * (1 - (time - t) / HISTORY);
  const y = (v) => Math.min(height - 2, Math.max(2, height - 3 - (v - range[0]) / (range[1] - range[0]) * (height - 6)));

  ink.lineWidth = 1;
  ink.strokeStyle = colours.line;
  ink.beginPath();
  ink.moveTo(0, Math.round(height / 2) + .5);
  ink.lineTo(width, Math.round(height / 2) + .5);
  ink.stroke();
  if (!history.length) return;

  ink.lineWidth = 2;
  ink.lineJoin = 'round';
  for (const role of ['leader', 'follower']) {
    ink.strokeStyle = colours[role];
    ink.beginPath();
    let drawing = false;
    for (const moment of history) {
      const value = moment[role]?.[name];
      if (value === undefined) { drawing = false; continue; }
      if (drawing) ink.lineTo(x(moment.time), y(value));
      else ink.moveTo(x(moment.time), y(value));
      drawing = true;
    }
    ink.stroke();
  }
  if (past) {
    ink.lineWidth = 1;
    ink.strokeStyle = colours.muted;
    ink.beginPath();
    ink.moveTo(x(past.time), 0);
    ink.lineTo(x(past.time), height);
    ink.stroke();
  }
}

/** One line while everything is fine. It opens by itself when something isn't. */
let problems = 0;
function drawChecks() {
  const checks = [];
  for (const role of ['follower', 'leader']) {
    const arm = now?.arms[role];
    const name = role[0].toUpperCase() + role.slice(1);
    if (!arm) {
      checks.push([null, `${name} not connected`]);
      continue;
    }
    const silent = arm.silent.map((joint) => JOINTS[joint].toLowerCase());
    checks.push([!silent.length, silent.length ? `${name}: no answer from ${silent.join(', ')}` : `${name}: 6 servos answering`]);
    if (arm.volts !== null) checks.push([arm.volts_ok, `${name} power ${arm.volts.toFixed(1)} V`]);
    if (arm.hot.length) checks.push([false, `${name} hot: ${arm.hot.map((joint) => JOINTS[joint].toLowerCase()).join(', ')}`]);
    if (!arm.calibrated) checks.push([false, `${name} not calibrated`]);
  }
  if (now) checks.push(stalled ? [false, 'Program not responding'] : [now.rate >= 25, `${now.rate} updates/s`]);
  const camera = cameraStatus();
  checks.push([camera.ok, camera.text]);

  const list = $('checks-list');
  while (list.children.length > checks.length) list.lastChild.remove();
  checks.forEach(([ok, text], i) => {
    const item = list.children[i] || list.appendChild(document.createElement('li'));
    item.dataset.ok = ok === null ? 'none' : ok ? 'yes' : 'no';
    setText(item, text);
  });
  const failing = checks.filter(([ok]) => ok === false).length;
  $('checks-summary').dataset.ok = failing ? 'no' : 'yes';
  setText($('checks-summary'), failing ? `${failing} ${failing === 1 ? 'problem' : 'problems'}` : 'All good');
  if (failing > problems) $('checks').open = true;
  if (!failing && problems) $('checks').open = false;
  problems = failing;
}

// Connecting

async function openSetup() {
  $('setup-error').hidden = true;
  if (!$('setup').open) $('setup').showModal();
  await scan();
}

/** `identity` means the arms may be mixed up, so offer to forget which is which. */
function setupProblem(text, identity = false) {
  $('forget').hidden = !identity;
  $('setup-error').hidden = !text;
  $('setup-error').textContent = text || '';
}

async function scan() {
  $('setup-text').textContent = 'Looking for the arms…';
  setupProblem('');
  $('rescan').disabled = $('connect-now').disabled = true;
  $('practice').hidden = Boolean(now?.arms.leader || now?.arms.follower);
  let ports = [];
  try {
    ports = await send('scan');
  } catch (error) {
    setupProblem(error.message);
  }
  const found = {};
  for (const role of ['follower', 'leader']) {
    const pick = $(`port-${role}`);
    const connected = now?.arms[role];
    pick.disabled = Boolean(connected);
    if (connected) {
      pick.replaceChildren(new Option(`Connected (${connected.port})`, ''));
      continue;
    }
    found[role] = ports.find((port) => port.role === role && !port.problem);
    pick.replaceChildren(new Option('Not connected', ''), ...ports.filter((port) => !port.connected).map((port) => {
      const volts = port.volts ? ` (${port.volts.toFixed(1)} V)` : '';
      return new Option(port.port + volts, port.port, false, port === found[role]);
    }));
  }
  const problems = ports.filter((port) => port.problem);
  if (problems.length) {
    setupProblem(problems.map((port) => `${port.port}: ${port.problem}`).join(' '), problems.some((port) => port.identity));
  }
  const names = Object.keys(found).filter((role) => found[role]);
  $('setup-text').textContent = names.length === 2
    ? 'Found both arms by their voltage. Connecting only reads them, so nothing will move.'
    : names.length === 1 ? `Found the ${names[0]}. Connecting only reads it, so nothing will move.`
      : ports.some((port) => port.servo_board && !port.connected) ? 'Found an arm\'s USB board, but it isn\'t ready.'
        : 'No new arms found. Plug in the USB cable and power supply, then look again.';
  $('rescan').disabled = false;
  checkPorts();
}

const checkPorts = () => { $('connect-now').disabled = !$('port-leader').value && !$('port-follower').value; };

async function connect(options) {
  setupProblem('');
  try {
    const result = await send('connect', options);
    if (result?.confirm) return confirmArms(result.confirm, options);
    $('setup').close();
  } catch (error) {
    setupProblem(error.message, error.identity);
  }
}

/** Voltage can't tell a follower from a leader wrongly on 12 V, so ask the first time. */
function confirmArms(arms, options) {
  confirmThen(arms.length === 2 ? 'Are these the right arms?' : 'Is this the right arm?', [
    ...arms.map(({ role, volts }) => role === 'follower'
      ? `The arm getting ${volts.toFixed(1)} V is the follower: the one with the gripper.`
      : `The arm getting ${volts.toFixed(1)} V is the leader: the one with the handle.`),
    arms.some(({ role }) => role === 'follower') && 'If that is really the leader, unplug its power now. 12 V destroys its servos.',
    'You only need to check this the first time.',
  ], 'Yes, connect', () => connect({ ...options, confirmed: true }));
}

$('connect').onclick = openSetup;
$('rescan').onclick = scan;
$('port-leader').onchange = $('port-follower').onchange = checkPorts;
$('connect-now').onclick = () => connect({ leader: $('port-leader').value, follower: $('port-follower').value });
$('practice').onclick = () => connect({ practice: true });
$('forget').onclick = async () => {
  await tell('forget_arms');
  scan();
};
$('disconnect').onclick = () => tell('disconnect');

// Controls

function confirmThen(title, points, button, action) {
  $('confirm-title').textContent = title;
  $('confirm-list').replaceChildren(...points.filter(Boolean).map((point) => {
    const item = document.createElement('li');
    item.textContent = point;
    return item;
  }));
  $('confirm-yes').textContent = button;
  const dialog = $('confirm');
  dialog.returnValue = '';
  dialog.onclose = () => {
    dialog.onclose = null;
    view?.previewRest(false);
    $('legend-rest').hidden = true;
    if (dialog.returnValue === 'yes') action();
  };
  dialog.showModal();
}

$('follow').onclick = () => {
  const [widest] = gaps();
  confirmThen('Follow the leader?', [
    widest.gap > 3
      ? `The follower will move to match the leader. The biggest difference is ${JOINTS[widest.name].toLowerCase()}, ${units(widest.name, widest.gap)}.`
      : 'The arms already match, so the first move will be small.',
    now.arms.leader.on && 'Hold the leader first. Its motors switch off, so it will drop.',
    'Keep hands and cables clear of the follower.',
  ], 'Start following', () => tell('follow'));
};

$('home').onclick = () => {
  const { leader, follower } = now.arms;
  view?.previewRest(true);
  $('legend-rest').hidden = false;
  confirmThen(leader && follower ? 'Move both arms to rest?' : 'Move the arm to rest?', [
    now.rest_saved ? 'They go to the pose you saved, shown in grey.' : 'They fold up just above the table, as shown in grey.',
    leader && 'Let go of the leader. Its motors turn on too.',
    'They take the direct path, so clear anything in the way.',
  ], 'Move', () => tell('go_to_rest'));
};

$('off').onclick = () => {
  // Stop first, so nobody has to take hold of an arm that is still moving
  if (isMoving()) tell('stop');
  confirmThen('Turn the motors off?', [
    'The arms go limp and will drop. Hold them up first.',
  ], 'Turn off', () => tell('motors_off'));
};

$('save').onclick = () => tell('save_rest');
$('reset-rest').onclick = () => tell('reset_rest');
$('stop').onclick = () => tell('stop');
$('dismiss').onclick = () => showMessage('good', '');
$('view').ondblclick = () => view?.resetView();
for (const input of document.querySelectorAll('#speed input')) input.onchange = () => tell('set_speed', { speed: input.value });

// Space only ever means stop. It never presses a button, so hitting it twice can't start a move.
// The one exception is opening a menu with the keyboard while nothing is moving.
const opensMenu = (event) => event.target.tagName === 'SELECT' && !isMoving();
addEventListener('keydown', (event) => {
  if (event.code !== 'Space' || opensMenu(event)) return;
  event.preventDefault();
  if (!event.repeat) tell('stop');
}, true);
addEventListener('keyup', (event) => {
  if (event.code === 'Space' && !opensMenu(event)) event.preventDefault();
}, true);

draw();
openSocket();
setUpCamera();
createView($('view')).then((made) => {
  view = made;
}).catch((error) => {
  console.error(error);
  showMessage('error', 'The 3D view could not start in this browser. Everything else still works.');
});
