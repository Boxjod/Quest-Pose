// Quest-Pose WebXR -> JSON bridge.
import {readController, selectControllerSource, isHandSource} from './controller.mjs';
import {SpatialView, createControllerModel, createHandModel} from './spatial-view.mjs';

const $ = id => document.getElementById(id);
const CLIENT_VERSION = 'pose-7';
let ws = null;
let session = null;
let xrSupported = false;
let arSupported = false;
let leaving = false;
let inputMode = 'controller';  // 'controller' | 'hand'
const xrOverlays = {left: null, right: null};
let exitHoldStart = null;  // Timestamp (ms) for long-press A+B or X+Y exit shortcut

function setInputMode(mode) {
  inputMode = mode === 'hand' ? 'hand' : 'controller';
  const ctrlBtn = $('modeController'), handBtn = $('modeHand');
  if (ctrlBtn && handBtn) {
    ctrlBtn.classList.toggle('active', inputMode === 'controller');
    ctrlBtn.setAttribute('aria-pressed', String(inputMode === 'controller'));
    handBtn.classList.toggle('active', inputMode === 'hand');
    handBtn.setAttribute('aria-pressed', String(inputMode === 'hand'));
  }
  setStatus(inputMode === 'hand' ? 'Hand mode active (wrist & finger tracking)' : 'Controller mode active (physical Touch controllers)');
}
const scene = document.querySelector('a-scene');
const setStatus = text => { $('statusText').textContent = text; };
let spatialView = null;
try {
  spatialView = new SpatialView($('spatialViewport'));
  $('fitView').onclick = () => spatialView.focus();
  $('resetView').onclick = () => spatialView.reset();
  $('showAxes').onchange = event => { spatialView.axesEnabled = event.target.checked; };
  $('lockHeadView').onclick = () => spatialView.setHeadLocked(!spatialView.headLocked);
} catch (error) {
  $('spatialStatus').textContent = '3D view unavailable; enable hardware acceleration';
  console.warn('Spatial view unavailable:', error);
}
$('serverUrl').textContent = location.origin;
$('copyUrl').onclick = async () => {
  try { await navigator.clipboard.writeText(location.origin); $('copyUrl').textContent = 'Copied'; }
  catch { setStatus('Copy the URL above manually'); }
};
$('modeController').onclick = () => setInputMode('controller');
$('modeHand').onclick = () => setInputMode('hand');

function connect() {
  if (leaving) return;
  ws = new WebSocket(`${location.protocol === 'https:' ? 'wss:' : 'ws:'}//${location.host}/ws`);
  ws.onopen = () => {
    $('startVrButton').disabled = false;
    $('startVrButton').textContent = session ? 'Exit VR / AR' : (arSupported ? 'Enter AR / VR' : 'Enter VR');
    setStatus('Connected to PC, ready to stream');
  };
  ws.onclose = () => {
    $('startVrButton').disabled = !session;
    setStatus('Disconnected, reconnecting; close other headset tabs');
    if (!leaving) setTimeout(connect, 2000);
  };
  ws.onerror = () => setStatus('Connection failed; check LAN and certificate');
  ws.onmessage = event => {
    const message = JSON.parse(event.data);
    if (message.error) setStatus(message.error);
  };
}

function poseData(transform) {
  if (!transform) return {position: null, quaternion: null, rotation: null};
  const p = transform.position, q = transform.orientation;
  const euler = new AFRAME.THREE.Euler().setFromQuaternion(new AFRAME.THREE.Quaternion(q.x, q.y, q.z, q.w), 'XYZ');
  const degrees = AFRAME.THREE.MathUtils.radToDeg;
  return {
    position: {x: p.x, y: p.y, z: p.z},
    quaternion: {x: q.x, y: q.y, z: q.z, w: q.w},
    rotation: {x: degrees(euler.x), y: degrees(euler.y), z: degrees(euler.z)}
  };
}

function showController(hand, packet) {
  const overlay = xrOverlays[hand];
  if (!overlay) return;
  const isHand = packet?.inputKind === 'hand-tracking';
  const showHand = isHand && overlay.hand.update(packet?.joints, Boolean(packet?.tracked));
  if (!showHand) overlay.hand.update(null, false);
  overlay.controller.root.visible = Boolean(packet?.tracked) && !showHand;
  if (overlay.controller.root.visible) {
    const p = packet.position, q = packet.quaternion;
    overlay.controller.root.position.set(p.x, p.y, p.z);
    overlay.controller.root.quaternion.set(q.x, q.y, q.z, q.w);
    overlay.controller.apply(packet, true);
  }
}

AFRAME.registerComponent('quest-pose-bridge', {
  tick() {
    if (!session) return;
    const xr = this.el.renderer.xr;
    const frame = this.el.frame || xr.getFrame();
    const referenceSpace = xr.getReferenceSpace();
    if (!frame || !referenceSpace) return;
    const sources = Array.from(session.inputSources);
    const left = readController(selectControllerSource(sources, 'left', inputMode), frame, referenceSpace, 'left', poseData, inputMode);
    const right = readController(selectControllerSource(sources, 'right', inputMode), frame, referenceSpace, 'right', poseData, inputMode);
    // Quick exit shortcut: hold X+Y or A+B for 1.0 s inside VR/AR.
    const comboDown = (left.xButton && left.yButton) || (right.aButton && right.bButton);
    if (comboDown) {
      if (exitHoldStart === null) exitHoldStart = performance.now();
      else if (performance.now() - exitHoldStart >= 1000) {
        exitHoldStart = null;
        session.end().catch(() => {});
        return;
      }
    } else {
      exitHoldStart = null;
    }
    showController('left', left);
    showController('right', right);
    // Keep queue shallow so fresh poses and finger roll stay responsive on Wi-Fi.
    if (ws?.readyState !== WebSocket.OPEN || ws.bufferedAmount > 16384) return;
    const viewer = frame.getViewerPose(referenceSpace);
    ws.send(JSON.stringify({
      timestamp: Date.now(), clientVersion: CLIENT_VERSION, inputMode,
      referenceSpace: 'local-floor', poseSpace: 'per-controller', visibilityState: session.visibilityState,
      head: {...poseData(viewer?.transform), tracked: Boolean(viewer)},
      leftController: left, rightController: right
    }));
  }
});

function setupScene() {
  scene.setAttribute('quest-pose-bridge', '');
  // Mount 3D controller + translucent sculpted hand overlay models in the XR scene.
  for (const hand of ['left', 'right']) {
    const ctrl = createControllerModel(hand);
    ctrl.root.visible = false;
    ctrl.root.scale.setScalar(0.75);
    ctrl.axes.visible = true;
    ctrl.axes.scale.setScalar(0.6);
    const hModel = createHandModel(hand, true);
    scene.object3D.add(ctrl.root);
    scene.object3D.add(hModel.group);
    xrOverlays[hand] = {controller: ctrl, hand: hModel};
  }
  scene.renderer.xr.addEventListener('sessionstart', () => {
    session = scene.renderer.xr.getSession();
    // Request the highest supported headset refresh rate (e.g., 90 / 120 Hz).
    if (session?.supportedFrameRates && typeof session.updateTargetFrameRate === 'function') {
      const rates = Array.from(session.supportedFrameRates).filter(Number.isFinite);
      if (rates.length) {
        const best = Math.max(...rates);
        session.updateTargetFrameRate(best).catch(() => {});
      }
    }
    const isAR = session.environmentBlendMode && session.environmentBlendMode !== 'opaque';
    scene.renderer.setClearColor(0x000000, isAR ? 0 : 1);
    const floor = $('vrFloor');
    if (floor) floor.object3D.visible = !isAR;
    document.body.classList.add('xr-active');
    const exitBtn = $('xrExitButton');
    if (exitBtn) exitBtn.hidden = false;
    $('startVrButton').textContent = 'Exit VR / AR';
    setStatus(isAR ? 'AR passthrough active: tap Exit or hold A+B / X+Y (1s) to exit' : 'Streaming: hold A+B or X+Y (1s) to exit');
  });
  scene.renderer.xr.addEventListener('sessionend', () => {
    session = null;
    exitHoldStart = null;
    const exitBtn = $('xrExitButton');
    if (exitBtn) exitBtn.hidden = true;
    for (const hand of ['left', 'right']) {
      if (xrOverlays[hand]) {
        xrOverlays[hand].controller.root.visible = false;
        xrOverlays[hand].hand.update(null, false);
      }
    }
    document.body.classList.remove('xr-active');
    $('startVrButton').textContent = arSupported ? 'Enter AR / VR' : 'Enter VR';
    if (ws?.readyState === WebSocket.OPEN) ws.send(JSON.stringify({type: 'session_state', active: false}));
    setStatus('Exited VR; streaming paused');
  });
}
if (scene.hasLoaded) setupScene();
else scene.addEventListener('loaded', setupScene, {once: true});

const exitBtnEl = $('xrExitButton');
if (exitBtnEl) exitBtnEl.onclick = () => session?.end().catch(() => {});

$('startVrButton').onclick = async () => {
  try {
    if (session) {
      await session.end();
    } else if (arSupported && navigator.xr) {
      // Request passthrough AR session with optional DOM overlay for an in-headset exit button.
      const xrSession = await navigator.xr.requestSession('immersive-ar', {
        requiredFeatures: ['local-floor'],
        optionalFeatures: ['hand-tracking', 'dom-overlay'],
        domOverlay: {root: document.body},
      });
      scene.renderer.xr.setReferenceSpaceType('local-floor');
      await scene.renderer.xr.setSession(xrSession);
    } else {
      await scene.enterVR();
    }
  } catch (error) {
    document.body.classList.remove('xr-active');
    setStatus(`Cannot enter AR/VR: ${error.message}`);
  }
};

const fmt = value => Number.isFinite(value) ? (value >= 0 ? '+' : '') + value.toFixed(3) : '—';
function renderHand(hand, data, fresh) {
  const card = $(hand);
  const handTracking = data?.inputKind === 'hand-tracking' || isHandSource(data);
  const allowHand = inputMode === 'hand' || (data?.poseSpace === 'wrist');
  const tracked = fresh && data?.tracked && (allowHand || !handTracking);
  const badge = card.querySelector('.tracking');
  badge.textContent = handTracking && !allowHand ? 'Hand detected: switch to Hand mode or pick up controller'
    : tracked && handTracking ? (data.poseSpace === 'wrist' ? '● Hand wrist tracked' : '● Hand tracked')
    : tracked ? (data.poseSpace === 'target-ray' ? '● Target-ray pose' : '● Tracking')
    : data?.trackingReason === 'session-not-visible' ? 'Close system menu to return to VR'
    : data?.trackingReason === 'no-hand-pose' ? 'Hand detected, no joint pose'
    : data?.trackingReason === 'no-controller-pose' ? 'Controller detected, no pose' : 'Untracked';
  badge.classList.toggle('active', Boolean(tracked));
  const p = tracked ? data.position : null, q = tracked ? data.quaternion : null;
  card.querySelector('.pose').textContent = `X ${fmt(p?.x)}   Y ${fmt(p?.y)}   Z ${fmt(p?.z)}\nqx ${fmt(q?.x)}   qy ${fmt(q?.y)}\nqz ${fmt(q?.z)}   qw ${fmt(q?.w)}`;
  const buttons = card.querySelector('.buttons');
  buttons.replaceChildren();
  const active = tracked ? data : null;
  const labels = handTracking && tracked
    ? [['Pinch', active?.trigger]]
    : [['Trigger', active?.trigger], ['Grip', active?.gripActive], ['Stick', active?.thumbstick?.pressed],
      ...(hand === 'left' ? [['X', active?.xButton], ['Y', active?.yButton]] : [['A', active?.aButton], ['B', active?.bButton]])];
  for (const [name, down] of labels) {
    const badge = document.createElement('span');
    badge.textContent = name;
    badge.classList.toggle('pressed', Boolean(down));
    buttons.append(badge);
  }
  card.querySelector('.stick').textContent = handTracking && tracked
    ? `Pinch ${data.pinchDistance == null ? '—' : (data.pinchDistance * 100).toFixed(1) + ' cm'} · Closure ${fmt(active?.triggerValue)}${Number.isFinite(data.fingerRoll?.index) ? ` · Roll ${data.fingerRoll.index.toFixed(0)}°` : ''}`
    : `Stick ${fmt(active?.thumbstick?.x)} / ${fmt(active?.thumbstick?.y)} · Trigger ${fmt(active?.triggerValue)}`;
}

function applyMonitorState(state) {
  $('clientVersion').textContent = state.latest
    ? `Headset client: ${state.latest.clientVersion || 'outdated — reopen this URL on headset'}`
    : `Client version: ${CLIENT_VERSION} · Waiting for headset`;
  spatialView?.update(state);
  $('connection').textContent = state.streaming ? 'Streaming' : state.connected ? 'Connected · Idle' : 'Waiting';
  $('hz').textContent = state.hz;
  $('frames').textContent = state.frames.toLocaleString();
  $('age').textContent = state.age_ms == null ? '—' : `${state.age_ms} ms`;
  renderHand('left', state.latest?.leftController, state.streaming);
  renderHand('right', state.latest?.rightController, state.streaming);
  const head = state.streaming ? state.latest?.head?.position : null;
  $('head').textContent = `X ${fmt(head?.x)}   Y ${fmt(head?.y)}   Z ${fmt(head?.z)}`;
  $('raw').textContent = state.latest ? (state.streaming ? '' : '[Stale last frame]\n') + JSON.stringify(state.latest, null, 2) : 'No data yet';
}

function setMonitorOffline() {
  spatialView?.update({streaming: false, latest: null});
  $('connection').textContent = 'Offline';
  $('hz').textContent = '0';
  renderHand('left', null, false);
  renderHand('right', null, false);
  $('head').textContent = 'Waiting for server';
  $('raw').textContent = 'Server disconnected';
}

let monitorWs = null;
let monitorPollTimer = null;

async function pollMonitorOnce() {
  try {
    const response = await fetch('/api/status', {cache: 'no-store'});
    if (!response.ok) throw new Error('Service unavailable');
    applyMonitorState(await response.json());
  } catch {
    setMonitorOffline();
  }
}

function startMonitor() {
  if (leaving) return;
  const proto = location.protocol === 'https:' ? 'wss:' : 'ws:';
  try {
    monitorWs = new WebSocket(`${proto}//${location.host}/ws/monitor`);
    monitorWs.onmessage = event => {
      try { applyMonitorState(JSON.parse(event.data)); } catch {}
    };
    monitorWs.onopen = () => {
      if (monitorPollTimer) { clearInterval(monitorPollTimer); monitorPollTimer = null; }
    };
    monitorWs.onclose = () => {
      monitorWs = null;
      if (!monitorPollTimer && !leaving) {
        pollMonitorOnce();
        monitorPollTimer = setInterval(pollMonitorOnce, 500);
      }
      if (!leaving) setTimeout(startMonitor, 1500);
    };
    monitorWs.onerror = () => { monitorWs?.close(); };
  } catch {
    if (!monitorPollTimer) monitorPollTimer = setInterval(pollMonitorOnce, 250);
  }
}
startMonitor();

async function detectXR() {
  try {
    if (navigator.xr) {
      arSupported = Boolean(await navigator.xr.isSessionSupported('immersive-ar').catch(() => false));
      xrSupported = arSupported || Boolean(await navigator.xr.isSessionSupported('immersive-vr').catch(() => false));
    }
  } catch { arSupported = false; xrSupported = false; }
  if (xrSupported) connect();
  else {
    $('startVrButton').textContent = 'Open in Quest Browser';
    setStatus('PC monitor mode · Waiting for Quest stream');
  }
}
detectXR();
window.addEventListener('pagehide', () => {
  leaving = true;
  if (monitorPollTimer) clearInterval(monitorPollTimer);
  ws?.close();
  monitorWs?.close();
  spatialView?.dispose();
});
