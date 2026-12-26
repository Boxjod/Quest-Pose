// WebXR controller and hand-tracking sampling with explicit input mode selection.
// Standard 25 WebXR XRHand joints so the 3D monitor can render all fingers & bones.
const HAND_JOINTS = [
  'wrist',
  'thumb-metacarpal', 'thumb-phalanx-proximal', 'thumb-phalanx-distal', 'thumb-tip',
  'index-finger-metacarpal', 'index-finger-phalanx-proximal', 'index-finger-phalanx-intermediate', 'index-finger-phalanx-distal', 'index-finger-tip',
  'middle-finger-metacarpal', 'middle-finger-phalanx-proximal', 'middle-finger-phalanx-intermediate', 'middle-finger-phalanx-distal', 'middle-finger-tip',
  'ring-finger-metacarpal', 'ring-finger-phalanx-proximal', 'ring-finger-phalanx-intermediate', 'ring-finger-phalanx-distal', 'ring-finger-tip',
  'pinky-finger-metacarpal', 'pinky-finger-phalanx-proximal', 'pinky-finger-phalanx-intermediate', 'pinky-finger-phalanx-distal', 'pinky-finger-tip',
];

export function isHandSource(source) {
  // Quest can expose meta-fixed-hand with a gamepad but without XRInputSource.hand.
  return (source?.hand != null && typeof source.hand === 'object') || Array.from(source?.profiles || []).some(
    profile => /(^|-)hand(-|$)/.test(profile));
}

export function selectControllerSource(sources, hand, mode = 'controller') {
  const matching = Array.from(sources).filter(source => source.handedness === hand);
  if (mode === 'hand') {
    return matching.find(source => isHandSource(source)) || matching[0];
  }
  return matching.find(source => source.gamepad && !isHandSource(source)) || matching[0];
}

const r4 = v => Math.round(v * 10000) / 10000;
const r3 = v => Math.round(v * 1000) / 1000;
const r1 = v => Math.round(v * 10) / 10;

const FINGER_CHAINS = {
  thumb: ['wrist', 'thumb-metacarpal', 'thumb-phalanx-proximal', 'thumb-phalanx-distal', 'thumb-tip'],
  index: ['index-finger-metacarpal', 'index-finger-phalanx-proximal', 'index-finger-phalanx-intermediate', 'index-finger-phalanx-distal', 'index-finger-tip'],
  middle: ['middle-finger-metacarpal', 'middle-finger-phalanx-proximal', 'middle-finger-phalanx-intermediate', 'middle-finger-phalanx-distal', 'middle-finger-tip'],
  ring: ['ring-finger-metacarpal', 'ring-finger-phalanx-proximal', 'ring-finger-phalanx-intermediate', 'ring-finger-phalanx-distal', 'ring-finger-tip'],
  pinky: ['pinky-finger-metacarpal', 'pinky-finger-phalanx-proximal', 'pinky-finger-phalanx-intermediate', 'pinky-finger-phalanx-distal', 'pinky-finger-tip'],
};

const FINGER_PROXIMAL_KEYS = {
  thumb: 'thumb-phalanx-proximal',
  index: 'index-finger-phalanx-proximal',
  middle: 'middle-finger-phalanx-proximal',
  ring: 'ring-finger-phalanx-proximal',
  pinky: 'pinky-finger-phalanx-proximal',
};

function normalizeQuat(q) {
  if (!q) return null;
  const x = Array.isArray(q) ? q[0] : q.x;
  const y = Array.isArray(q) ? q[1] : q.y;
  const z = Array.isArray(q) ? q[2] : q.z;
  const w = Array.isArray(q) ? q[3] : q.w;
  if (![x, y, z, w].every(Number.isFinite)) return null;
  const len = Math.hypot(x, y, z, w);
  if (len < 1e-6) return null;
  return {x: x / len, y: y / len, z: z / len, w: w / len};
}

function quatConj(q) {
  return {x: -q.x, y: -q.y, z: -q.z, w: q.w};
}

function quatMul(a, b) {
  return {
    x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
    y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
    z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

// Signed axial roll (deg) around WebXR joint forward axis (-Z) via swing-twist decomposition.
function twistRollDeg(qParent, qChild) {
  const a = normalizeQuat(qParent);
  const b = normalizeQuat(qChild);
  if (!a || !b) return null;
  const rel = quatMul(quatConj(a), b);
  let {z, w} = rel;
  if (w < 0) { z = -z; w = -w; }
  const tLen = Math.hypot(z, w);
  if (tLen < 1e-6) return 0;
  return r1((-2 * Math.atan2(z / tLen, w / tLen)) * (180 / Math.PI));
}

function dist3(a, b) {
  return Math.hypot(b.x - a.x, b.y - a.y, b.z - a.z);
}

// Compute actual physical finger lengths (meters) directly from tracked XRHand joints.
function computeFingerLengths(joints) {
  const lengths = {};
  for (const [finger, chain] of Object.entries(FINGER_CHAINS)) {
    let total = 0;
    let complete = true;
    for (let i = 0; i < chain.length - 1; i++) {
      const a = joints[chain[i]];
      const b = joints[chain[i + 1]];
      if (!a || !b) { complete = false; break; }
      total += dist3(a, b);
    }
    lengths[finger] = complete ? r4(total) : null;
  }
  return lengths;
}

// Compute per-finger axial roll (deg) relative to wrist orientation.
function computeFingerRoll(joints) {
  const wristQ = joints.wrist?.q;
  if (!wristQ) return null;
  const rolls = {};
  let any = false;
  for (const [finger, key] of Object.entries(FINGER_PROXIMAL_KEYS)) {
    const roll = twistRollDeg(wristQ, joints[key]?.q);
    rolls[finger] = roll;
    if (roll !== null) any = true;
  }
  return any ? rolls : null;
}

function sampleHandJoints(source, frame, referenceSpace) {
  const joints = {};
  if (!source?.hand || typeof frame.getJointPose !== 'function') return joints;
  for (const name of HAND_JOINTS) {
    const joint = source.hand.get?.(name);
    if (!joint) continue;
    try {
      const jp = frame.getJointPose(joint, referenceSpace);
      if (jp?.transform?.position) {
        const p = jp.transform.position;
        const o = jp.transform.orientation;
        // Compact quaternion array (0.001 ≈ 0.1°) cuts payload size for lower roll latency.
        const entry = {x: r4(p.x), y: r4(p.y), z: r4(p.z), radius: jp.radius == null ? null : r4(jp.radius)};
        const q = normalizeQuat(o);
        if (q) entry.q = [r3(q.x), r3(q.y), r3(q.z), r3(q.w)];
        joints[name] = entry;
      }
    } catch {
      // Ignore individual unavailable joints.
    }
  }
  return joints;
}

function readHand(source, frame, referenceSpace, hand, poseData, visibility, errors) {
  const joints = sampleHandJoints(source, frame, referenceSpace);
  let pose = null;
  let poseSpace = null;
  if (source?.hand && typeof frame.getJointPose === 'function' && visibility === 'visible') {
    const wrist = source.hand.get?.('wrist');
    if (wrist) {
      try {
        pose = frame.getJointPose(wrist, referenceSpace);
        if (pose) poseSpace = 'wrist';
      } catch (error) {
        errors.push(error.name || String(error));
      }
    }
  }
  if (!pose && visibility === 'visible') {
    for (const [space, label] of [[source?.gripSpace, 'grip'], [source?.targetRaySpace, 'target-ray']]) {
      if (!space) continue;
      try {
        pose = frame.getPose(space, referenceSpace);
        if (pose) { poseSpace = label; break; }
      } catch (error) {
        errors.push(error.name || String(error));
      }
    }
  }
  let pinchDistance = null;
  let pinchValue = 0;
  const thumb = joints['thumb-tip'];
  const index = joints['index-finger-tip'];
  if (thumb && index) {
    pinchDistance = Math.hypot(thumb.x - index.x, thumb.y - index.y, thumb.z - index.z);
    // Map ~1.5 cm (closed) .. ~10 cm (open) -> triggerValue 1.0 .. 0.0
    pinchValue = Math.max(0, Math.min(1, (0.1 - pinchDistance) / 0.085));
  }
  const fingerLengths = computeFingerLengths(joints);
  const fingerRoll = computeFingerRoll(joints);
  const trackingReason = !source ? 'unavailable'
    : visibility !== 'visible' ? 'session-not-visible'
    : pose ? 'tracked' : errors.length ? 'pose-query-error' : 'no-hand-pose';
  const packet = {
    hand, inputKind: 'hand-tracking', ...poseData(pose?.transform), tracked: Boolean(pose),
    poseSpace, trackingReason,
    tracking: {
      hasHand: Boolean(source?.hand),
      hasGripSpace: Boolean(source?.gripSpace),
      hasTargetRaySpace: Boolean(source?.targetRaySpace),
      visibility,
      emulatedPosition: Boolean(pose?.emulatedPosition),
      errors,
    },
    gripActive: false,
    trigger: pinchValue > 0.75 ? 1 : 0,
    triggerValue: pinchValue,
    gripValue: 0,
    pinchDistance,
    fingerLengths,
    fingerRoll,
    joints,
    thumbstick: {x: 0, y: 0, pressed: 0},
    profiles: source ? Array.from(source.profiles) : [],
    gamepadMapping: source?.gamepad?.mapping || null,
  };
  if (hand === 'left') Object.assign(packet, {xButton: 0, yButton: 0});
  else Object.assign(packet, {aButton: 0, bButton: 0});
  return packet;
}

export function readController(source, frame, referenceSpace, hand, poseData, mode = 'controller') {
  const isHand = isHandSource(source);
  const visibility = frame.session?.visibilityState || 'visible';
  const errors = [];
  if (mode === 'hand' && isHand) {
    return readHand(source, frame, referenceSpace, hand, poseData, visibility, errors);
  }
  const inputKind = !source ? 'unavailable' : isHand ? 'hand-tracking' : 'controller';
  const gamepad = source?.gamepad;
  const standard = inputKind === 'controller' && gamepad?.mapping === 'xr-standard';
  const buttons = standard ? gamepad.buttons : [];
  const axes = standard ? gamepad.axes : [];
  const pressed = index => buttons[index]?.pressed ? 1 : 0;
  const value = index => buttons[index]?.value || 0;
  const samplePose = space => {
    if (inputKind !== 'controller' || !space || visibility !== 'visible') return null;
    try { return frame.getPose(space, referenceSpace); }
    catch (error) { errors.push(error.name || String(error)); return null; }
  };
  const gripPose = samplePose(source?.gripSpace);
  const rayPose = samplePose(source?.targetRaySpace);
  // The ray origin is not the grip origin. Report the chosen space explicitly.
  const pose = gripPose || rayPose;
  const poseSpace = gripPose ? 'grip' : rayPose ? 'target-ray' : null;
  const trackingReason = inputKind !== 'controller' ? inputKind
    : visibility !== 'visible' ? 'session-not-visible'
    : pose ? 'tracked' : errors.length ? 'pose-query-error' : 'no-controller-pose';
  const packet = {
    hand, inputKind, ...poseData(pose?.transform), tracked: Boolean(pose),
    poseSpace, trackingReason,
    tracking: {hasGripSpace: Boolean(source?.gripSpace), hasTargetRaySpace: Boolean(source?.targetRaySpace),
      gripTracked: Boolean(gripPose), rayTracked: Boolean(rayPose), visibility,
      emulatedPosition: Boolean(pose?.emulatedPosition), errors},
    gripActive: Boolean(pressed(1)), trigger: pressed(0),
    triggerValue: value(0), gripValue: value(1),
    // xr-standard: 2 = optional touchpad, 3 = thumbstick, 4/5 = primary/secondary.
    thumbstick: {x: axes[2] || 0, y: axes[3] || 0, pressed: pressed(3)},
    profiles: source ? Array.from(source.profiles) : [],
    gamepadMapping: gamepad?.mapping || null,
    rawButtons: Array.from(gamepad?.buttons || [], b => ({pressed: b.pressed, touched: b.touched, value: b.value})),
    rawAxes: Array.from(gamepad?.axes || [])
  };
  if (hand === 'left') Object.assign(packet, {xButton: pressed(4), yButton: pressed(5)});
  else Object.assign(packet, {aButton: pressed(4), bButton: pressed(5)});
  return packet;
}
