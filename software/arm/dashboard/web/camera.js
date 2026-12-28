// Wrist camera. The browser opens it directly, so it needs no setup in Python.

const $ = (id) => document.getElementById(id);
const video = $('video');
const panel = $('camera');
const saved = JSON.parse(localStorage.getItem('camera') || '{}');       // {id, turn}
// Never picked automatically: built-in cameras, and programs that pretend to be one
const NOT_WRIST = /facetime|macbook|integrated|built-?in|iphone|ipad|desk view|virtual|iriun|droidcam|epoccam|\b(obs|camo|ndi|snap)\b/i;

let stream = null;
let allowed = false;      // has the browser let us use cameras?
let frames = [];          // times of recent frames, to measure the rate

/** Camera state for the checks at the bottom of the page. */
export function cameraStatus() {
  if (!stream) return { ok: null, text: 'Camera off' };
  const now = performance.now();
  frames = frames.filter((time) => now - time < 2000);
  return frames.length ? { ok: true, text: `Camera ${Math.round(frames.length / 2)} fps` }
    : { ok: false, text: 'Camera frozen' };
}

const save = () => localStorage.setItem('camera', JSON.stringify(saved));

function stop(text) {
  stream?.getTracks().forEach((track) => track.stop());
  stream = null;
  video.srcObject = null;
  $('camera-rotate').hidden = true;
  $('camera-empty').hidden = false;
  if (text) $('camera-text').textContent = text;
}

async function open(id) {
  const next = await navigator.mediaDevices.getUserMedia({
    video: { ...(id && { deviceId: { exact: id } }), width: { ideal: 1280 }, height: { ideal: 720 } },
  });
  stream?.getTracks().forEach((track) => track.stop());
  stream = next;
  frames = [];
  const track = stream.getVideoTracks()[0];
  track.addEventListener('ended', () => {
    if (stream === next) stop('The camera was unplugged or stopped.');
  });
  video.srcObject = stream;
  return track.getSettings().deviceId;
}

/** Fill the menu, which stays available even when a camera fails so another can be chosen. */
async function listCameras(current) {
  const cameras = (await navigator.mediaDevices.enumerateDevices()).filter((d) => d.kind === 'videoinput' && d.label);
  $('camera-pick').replaceChildren(
    ...(current ? [] : [new Option('Choose a camera', '')]),
    ...cameras.map((d) => new Option(d.label, d.deviceId, false, d.deviceId === current)));
  $('camera-pick').hidden = !cameras.length;
  return cameras;
}

async function show(id) {
  const current = await open(id);
  await listCameras(current);
  saved.id = current;
  save();
  $('camera-empty').hidden = true;
  $('camera-rotate').hidden = false;
}

/** Try each camera that could be the wrist one until one works. */
async function findWrist() {
  if (!allowed) {
    // Camera names are only visible once a camera has been allowed, so ask with any camera
    try {
      const any = await navigator.mediaDevices.getUserMedia({ video: true });
      any.getTracks().forEach((track) => track.stop());
    } catch (error) {
      if (error.name !== 'NotReadableError') throw error;      // busy, but allowed
    }
    allowed = true;
  }
  const cameras = (await listCameras()).filter((d) => !NOT_WRIST.test(d.label));
  let problem;
  for (const { deviceId } of cameras) {
    try {
      return await show(deviceId);
    } catch (error) {
      problem = error;
    }
  }
  if (problem) throw problem;
  stop('No USB camera found. Plug in the wrist camera and try again, or choose one below.');
}

async function start(chosen) {
  try {
    await (chosen ? show(chosen) : findWrist());
  } catch (error) {
    if (chosen && error.name !== 'NotAllowedError') {
      delete saved.id;
      stop('The camera used last time is not here. Plug it in, or choose another.');
    } else {
      stop({
        NotAllowedError: 'The browser is blocking the camera. Allow it in the address bar, and on a Mac also in System Settings > Privacy & Security > Camera.',
        NotFoundError: 'No camera found. Is it plugged in?',
        NotReadableError: 'Another program is using the camera. Close it and try again.',
      }[error.name] || `Could not open the camera: ${error.message}`);
    }
    await listCameras();
  }
}

/** Fit the picture to the panel at the chosen rotation. */
function fit() {
  const turn = saved.turn || 0;
  const sideways = turn % 180 !== 0;
  video.style.width = `${sideways ? panel.clientHeight : panel.clientWidth}px`;
  video.style.height = `${sideways ? panel.clientWidth : panel.clientHeight}px`;
  video.style.transform = `translate(-50%, -50%) rotate(${turn}deg)`;
}

function countFrame() {
  frames.push(performance.now());
  video.requestVideoFrameCallback(countFrame);
}

export async function setUpCamera() {
  if (!navigator.mediaDevices?.getUserMedia) {
    stop('This browser can\'t use the camera here. Open the page at localhost in Chrome, Edge or Safari.');
    $('camera-start').hidden = true;
    return;
  }
  video.requestVideoFrameCallback?.(countFrame);
  new ResizeObserver(fit).observe(panel);
  $('camera-start').onclick = () => start(saved.id);
  $('camera-pick').onchange = (event) => {
    event.target.blur();                // so the next press of space stops the arms
    if (event.target.value) start(event.target.value);
  };
  $('camera-rotate').onclick = () => {
    saved.turn = ((saved.turn || 0) + 90) % 360;
    save();
    fit();
  };
  if (saved.id) start(saved.id);        // it was on last time, so turn it on again
}
