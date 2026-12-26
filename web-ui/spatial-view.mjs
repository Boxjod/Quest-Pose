// Code-native controller shapes; all geometry and labels work offline.
const T = AFRAME.THREE;
const COLORS = {left: 0x0a0a0a, right: 0x737373};
const HAND_BONES = [
  ['wrist', 'thumb-metacarpal'], ['thumb-metacarpal', 'thumb-phalanx-proximal'], ['thumb-phalanx-proximal', 'thumb-phalanx-distal'], ['thumb-phalanx-distal', 'thumb-tip'],
  ['wrist', 'index-finger-metacarpal'], ['index-finger-metacarpal', 'index-finger-phalanx-proximal'], ['index-finger-phalanx-proximal', 'index-finger-phalanx-intermediate'], ['index-finger-phalanx-intermediate', 'index-finger-phalanx-distal'], ['index-finger-phalanx-distal', 'index-finger-tip'],
  ['wrist', 'middle-finger-metacarpal'], ['middle-finger-metacarpal', 'middle-finger-phalanx-proximal'], ['middle-finger-phalanx-proximal', 'middle-finger-phalanx-intermediate'], ['middle-finger-phalanx-intermediate', 'middle-finger-phalanx-distal'], ['middle-finger-phalanx-distal', 'middle-finger-tip'],
  ['wrist', 'ring-finger-metacarpal'], ['ring-finger-metacarpal', 'ring-finger-phalanx-proximal'], ['ring-finger-phalanx-proximal', 'ring-finger-phalanx-intermediate'], ['ring-finger-phalanx-intermediate', 'ring-finger-phalanx-distal'], ['ring-finger-phalanx-distal', 'ring-finger-tip'],
  ['wrist', 'pinky-finger-metacarpal'], ['pinky-finger-metacarpal', 'pinky-finger-phalanx-proximal'], ['pinky-finger-phalanx-proximal', 'pinky-finger-phalanx-intermediate'], ['pinky-finger-phalanx-intermediate', 'pinky-finger-phalanx-distal'], ['pinky-finger-phalanx-distal', 'pinky-finger-tip'],
  ['index-finger-phalanx-proximal', 'middle-finger-phalanx-proximal'], ['middle-finger-phalanx-proximal', 'ring-finger-phalanx-proximal'], ['ring-finger-phalanx-proximal', 'pinky-finger-phalanx-proximal'],
];
const UP_AXIS = new T.Vector3(0, 1, 0);

export function createControllerModel(hand) {
  return controller(hand);
}

export function createHandModel(hand, overlay = false) {
  const group = new T.Group();
  group.name = `${hand}-hand-mesh`;
  group.visible = false;
  const opacity = overlay ? 0.52 : 1.0;
  const matOpts = {transparent: opacity < 1, opacity, roughness: 0.48, metalness: 0.08};
  const jointMat = new T.MeshStandardMaterial({color: 0x333333, ...matOpts});
  const tipMat = new T.MeshStandardMaterial({color: 0x1a1a1a, ...matOpts});
  const boneMat = new T.MeshStandardMaterial({color: 0x404040, ...matOpts});
  const palmMat = new T.MeshStandardMaterial({color: 0x2e2e2e, side: T.DoubleSide, ...matOpts});
  const jointGeo = new T.SphereGeometry(1, 16, 12);
  const tipGeo = new T.SphereGeometry(1, 16, 12);
  const boneGeo = new T.CylinderGeometry(1, 1, 1, 12);
  const jointMeshes = new Map();
  const boneMeshes = HAND_BONES.map(([a, b]) => {
    const isPalm = a === 'wrist' || b.endsWith('phalanx-proximal') && a.endsWith('phalanx-proximal');
    const m = new T.Mesh(boneGeo, boneMat);
    m.visible = false;
    m.userData.isPalm = isPalm;
    group.add(m);
    return {a, b, mesh: m};
  });
  // Sculpted palm pad covering wrist -> index/middle/ring/pinky knuckles.
  const palmGeo = new T.BufferGeometry();
  const palmPositions = new Float32Array(6 * 3);
  palmGeo.setAttribute('position', new T.BufferAttribute(palmPositions, 3));
  palmGeo.setIndex([0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 1, 5]);
  const palmMesh = new T.Mesh(palmGeo, palmMat);
  palmMesh.visible = false;
  group.add(palmMesh);

  const getJoint = name => {
    if (!jointMeshes.has(name)) {
      const m = new T.Mesh(name.endsWith('-tip') ? tipGeo : jointGeo, name.endsWith('-tip') ? tipMat : jointMat);
      m.visible = false;
      group.add(m);
      jointMeshes.set(name, m);
    }
    return jointMeshes.get(name);
  };
  const vA = new T.Vector3(), vB = new T.Vector3(), dir = new T.Vector3(), mid = new T.Vector3();
  const qJoint = new T.Quaternion(), xAxis = new T.Vector3(), zAxis = new T.Vector3(), basisMat = new T.Matrix4();
  const dorsal = new T.Vector3(), fallbackRef = new T.Vector3();
  const PALM_KEYS = [
    'wrist',
    'index-finger-phalanx-proximal',
    'middle-finger-phalanx-proximal',
    'ring-finger-phalanx-proximal',
    'pinky-finger-phalanx-proximal',
    'thumb-metacarpal',
  ];
  return {
    group,
    update(joints, visible) {
      if (!visible || !joints || typeof joints !== 'object') {
        group.visible = false;
        return false;
      }
      let placed = 0;
      for (const [name, p] of Object.entries(joints)) {
        if (!p || ![p.x, p.y, p.z].every(Number.isFinite)) continue;
        const m = getJoint(name);
        m.position.set(p.x, p.y, p.z);
        // Scale unit sphere directly by the real physical WebXR joint radius (meters).
        const isTip = name.endsWith('-tip');
        const fallbackR = isTip ? 0.0065 : (name === 'wrist' ? 0.011 : 0.008);
        const r = Number.isFinite(p.radius) ? Math.max(0.003, Math.min(0.025, p.radius)) : fallbackR;
        m.scale.setScalar(r);
        m.visible = true;
        placed++;
      }
      for (const [name, m] of jointMeshes.entries()) {
        if (!(name in joints)) m.visible = false;
      }
      for (const {a, b, mesh} of boneMeshes) {
        const pa = joints[a], pb = joints[b];
        if (!pa || !pb || ![pa.x, pa.y, pa.z, pb.x, pb.y, pb.z].every(Number.isFinite)) {
          mesh.visible = false;
          continue;
        }
        vA.set(pa.x, pa.y, pa.z);
        vB.set(pb.x, pb.y, pb.z);
        dir.subVectors(vB, vA);
        const len = dir.length();
        if (len < 1e-4) { mesh.visible = false; continue; }
        mid.addVectors(vA, vB).multiplyScalar(0.5);
        mesh.position.copy(mid);
        dir.divideScalar(len);
        // Scale unit cylinder directly from real joint radii (meters) along exact physical bone length.
        const rA = Number.isFinite(pa.radius) ? pa.radius : null;
        const rB = Number.isFinite(pb.radius) ? pb.radius : null;
        const avgR = rA != null && rB != null ? (rA + rB) * 0.5 : (rA ?? rB ?? 0.007);
        const boneR = Math.max(0.003, Math.min(0.018, avgR * (mesh.userData.isPalm ? 0.92 : 0.85)));
        // Accept both compact [x, y, z, w] arrays and {x, y, z, w} objects for joint orientation.
        const jq = pa.q;
        const qx = Array.isArray(jq) ? jq[0] : jq?.x;
        const qy = Array.isArray(jq) ? jq[1] : jq?.y;
        const qz = Array.isArray(jq) ? jq[2] : jq?.z;
        const qw = Array.isArray(jq) ? jq[3] : jq?.w;
        if (jq && [qx, qy, qz, qw].every(Number.isFinite)) {
          qJoint.set(qx, qy, qz, qw).normalize();
          dorsal.set(0, 1, 0).applyQuaternion(qJoint);
          zAxis.copy(dorsal).addScaledVector(dir, -dorsal.dot(dir));
          if (zAxis.lengthSq() > 1e-6) {
            zAxis.normalize();
            xAxis.crossVectors(dir, zAxis).normalize();
            basisMat.makeBasis(xAxis, dir, zAxis);
            mesh.quaternion.setFromRotationMatrix(basisMat);
          } else {
            fallbackRef.set(1, 0, 0).applyQuaternion(qJoint);
            xAxis.copy(fallbackRef).addScaledVector(dir, -fallbackRef.dot(dir)).normalize();
            zAxis.crossVectors(xAxis, dir).normalize();
            basisMat.makeBasis(xAxis, dir, zAxis);
            mesh.quaternion.setFromRotationMatrix(basisMat);
          }
          // Slightly oval cross-section keeps axial finger roll clearly visible without changing length.
          mesh.scale.set(boneR * 1.12, len, boneR * 0.82);
        } else {
          mesh.quaternion.setFromUnitVectors(UP_AXIS, dir);
          mesh.scale.set(boneR, len, boneR);
        }
        mesh.visible = true;
      }
      // Update palm mesh if all 6 anchor joints exist.
      const hasPalm = PALM_KEYS.every(k => joints[k] && [joints[k].x, joints[k].y, joints[k].z].every(Number.isFinite));
      if (hasPalm) {
        const attr = palmGeo.getAttribute('position');
        PALM_KEYS.forEach((k, idx) => attr.setXYZ(idx, joints[k].x, joints[k].y, joints[k].z));
        attr.needsUpdate = true;
        palmGeo.computeVertexNormals();
      }
      palmMesh.visible = hasPalm;
      group.visible = placed > 0;
      return placed > 0;
    }
  };
}

function handSkeleton(hand) {
  return createHandModel(hand, false);
}

function validPose(packet, fresh) {
  const p = packet?.position, q = packet?.quaternion;
  return Boolean(fresh && packet?.tracked && p && q && [p.x, p.y, p.z, q.x, q.y, q.z, q.w].every(Number.isFinite)
    && Math.hypot(q.x, q.y, q.z, q.w) > 0.00001);
}

function label(text, color = '#0a0a0a', size = 0.1) {
  const canvas = document.createElement('canvas');
  canvas.width = 256; canvas.height = 128;
  const ctx = canvas.getContext('2d');
  ctx.font = '600 64px sans-serif'; ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  ctx.fillStyle = color; ctx.fillText(text, 128, 64);
  const texture = new T.CanvasTexture(canvas);
  texture.colorSpace = T.SRGBColorSpace;
  const sprite = new T.Sprite(new T.SpriteMaterial({map: texture, transparent: true, depthWrite: false}));
  sprite.scale.set(size * 2, size, 1);
  return sprite;
}

function controller(hand) {
  const root = new T.Group();
  root.name = `${hand}-controller`;
  const accent = COLORS[hand];
  const materials = [];
  const material = (color, roughness = 0.55) => {
    const m = new T.MeshStandardMaterial({color, roughness, metalness: 0.08, transparent: true});
    materials.push(m); return m;
  };
  const shell = material(0xe5e5e5), dark = material(0x1f1f1f), trim = material(accent);
  const buttonMaterial = () => material(0x404040);
  function mesh(geometry, mat, xyz, scale) {
    const object = new T.Mesh(geometry, mat);
    object.position.set(...xyz);
    if (scale) object.scale.set(...scale);
    root.add(object); return object;
  }
  const sphere = () => new T.SphereGeometry(1, 32, 20);
  // Ringless Touch Plus silhouette: tapered grip, oval face, index trigger.
  const grip = mesh(new T.CapsuleGeometry(0.027, 0.085, 8, 24), shell, [0, -0.05, 0.013]);
  grip.rotation.x = -0.27;
  mesh(sphere(), shell, [0, 0.027, -0.018], [0.051, 0.027, 0.063]);
  mesh(sphere(), dark, [0, 0.045, -0.019], [0.045, 0.013, 0.057]);
  mesh(new T.TorusGeometry(0.0275, 0.0025, 8, 32), trim, [0, -0.079, 0.021]).rotation.x = Math.PI / 2 - 0.27;
  const trigger = mesh(sphere(), buttonMaterial(), [0, 0.006, -0.068], [0.022, 0.019, 0.009]);
  const side = hand === 'left' ? 1 : -1;
  const squeeze = mesh(sphere(), buttonMaterial(), [side * 0.026, -0.03, 0.009], [0.007, 0.023, 0.018]);
  const stick = new T.Group(); stick.position.set(side * 0.017, 0.059, -0.036); root.add(stick);
  const stem = new T.Mesh(new T.CylinderGeometry(0.004, 0.005, 0.012, 12), dark);
  stem.position.y = 0.003; stick.add(stem);
  const cap = new T.Mesh(new T.CylinderGeometry(0.011, 0.012, 0.006, 24), buttonMaterial());
  cap.position.y = 0.012; stick.add(cap);
  const faceButtons = [];
  for (let i = 0; i < 2; i++) {
    const button = mesh(new T.CylinderGeometry(0.008, 0.008, 0.005, 24), buttonMaterial(), [-side * 0.019, 0.057, -0.01 - i * 0.022]);
    const glyph = label(hand === 'left' ? ['X', 'Y'][i] : ['A', 'B'][i], '#eff7f5', 0.011);
    glyph.position.y = 0.006; button.add(glyph); faceButtons.push(button);
  }
  mesh(new T.CylinderGeometry(0.004, 0.004, 0.003, 16), trim, [side * 0.012, 0.058, 0.013]);
  const name = label(hand === 'left' ? 'L' : 'R', hand === 'left' ? '#0a0a0a' : '#525252', 0.055);
  name.position.set(0, 0.16, 0); root.add(name);
  const axes = new T.Group();
  for (const [direction, color] of [[new T.Vector3(1, 0, 0), 0xdc2626], [new T.Vector3(0, 1, 0), 0x15803d], [new T.Vector3(0, 0, 1), 0x1d4ed8]]) {
    axes.add(new T.ArrowHelper(direction, new T.Vector3(), 0.18, color, 0.025, 0.012));
  }
  root.add(axes);
  const origin = mesh(new T.SphereGeometry(0.006, 12, 8), trim, [0, 0, 0]);
  const target = new T.Vector3(hand === 'left' ? -0.22 : 0.22, 1.05, -0.2);
  root.position.copy(target);
  const rotation = new T.Quaternion();
  const light = (object, pressed) => {
    object.material.emissive.setHex(pressed ? accent : 0x000000);
    object.material.emissiveIntensity = pressed ? 0.65 : 0;
  };
  return {
    root, target, rotation, axes, tracked: false, seen: false,
    apply(packet, fresh) {
      const p = packet?.position, q = packet?.quaternion;
      const valid = validPose(packet, fresh);
      this.tracked = Boolean(valid);
      if (valid) {
        target.set(p.x, p.y, p.z); rotation.set(q.x, q.y, q.z, q.w).normalize();
        // First acquisition/relocalization snaps instead of flying across the room.
        if (!this.seen || root.position.distanceTo(target) > 0.75) {
          root.position.copy(target); root.quaternion.copy(rotation);
        }
        this.seen = true;
      }
      for (const mat of materials) mat.opacity = valid ? 1 : 0.22;
      name.material.opacity = valid ? 1 : 0.35;
      origin.visible = Boolean(valid);
      const active = valid ? packet : null;
      light(trigger, active?.trigger); light(squeeze, active?.gripActive);
      light(cap, active?.thumbstick?.pressed);
      light(faceButtons[0], hand === 'left' ? active?.xButton : active?.aButton);
      light(faceButtons[1], hand === 'left' ? active?.yButton : active?.bButton);
      stick.rotation.z = -(active?.thumbstick?.x || 0) * 0.28;
      stick.rotation.x = (active?.thumbstick?.y || 0) * 0.28;
      trigger.position.z = -0.068 + Math.min(1, Math.max(0, active?.triggerValue || 0)) * 0.006;
    }
  };
}

function headset() {
  const root = new T.Group();
  root.name = 'headset';
  const shell = new T.MeshStandardMaterial({color: 0xe5e5e5, roughness: 0.45, transparent: true});
  const visor = new T.MeshStandardMaterial({color: 0x171717, roughness: 0.25, metalness: 0.25, transparent: true});
  const strap = new T.MeshStandardMaterial({color: 0x737373, roughness: 0.8, transparent: true});
  const mesh = (geometry, material, position, scale) => {
    const object = new T.Mesh(geometry, material);
    object.position.set(...position);
    if (scale) object.scale.set(...scale);
    root.add(object); return object;
  };
  mesh(new T.SphereGeometry(1, 32, 20), shell, [0, 0, -0.045], [0.105, 0.06, 0.055]);
  mesh(new T.SphereGeometry(1, 32, 20), visor, [0, 0, -0.083], [0.092, 0.045, 0.022]);
  const band = mesh(new T.TorusGeometry(0.085, 0.009, 8, 40), strap, [0, 0.005, 0.035], [1, 1.15, 1]);
  band.rotation.x = Math.PI / 2;
  for (const x of [-0.055, 0, 0.055]) mesh(new T.CapsuleGeometry(0.006, 0.012, 4, 12), shell, [x, 0, -0.104]);
  const name = label('HEAD', '#0a0a0a', 0.06); name.position.set(0, 0.13, 0); root.add(name);
  const axes = new T.AxesHelper(0.15); root.add(axes);
  const forward = new T.ArrowHelper(new T.Vector3(0, 0, -1), new T.Vector3(0, 0, -0.12), 0.28, 0x0a0a0a, 0.04, 0.02);
  root.add(forward);
  const target = new T.Vector3(0, 1.6, 0);
  const rotation = new T.Quaternion();
  root.position.copy(target);
  return {
    root, target, rotation, axes, forward, tracked: false, seen: false,
    apply(packet, fresh) {
      this.tracked = validPose(packet, fresh);
      if (this.tracked) {
        const p = packet.position, q = packet.quaternion;
        target.set(p.x, p.y, p.z); rotation.set(q.x, q.y, q.z, q.w).normalize();
        if (!this.seen || root.position.distanceTo(target) > 0.75) {
          root.position.copy(target); root.quaternion.copy(rotation);
        }
        this.seen = true;
      }
      for (const mat of [shell, visor, strap, name.material]) mat.opacity = this.tracked ? 1 : 0.22;
      forward.visible = this.tracked;
    }
  };
}

export class SpatialView {
  constructor(container) {
    this.container = container;
    this.scene = new T.Scene();
    this.scene.background = new T.Color(0xf5f5f5);
    this.scene.fog = new T.Fog(0xf5f5f5, 6, 15);
    this.camera = new T.PerspectiveCamera(40, 1, 0.01, 60);
    this.renderer = new T.WebGLRenderer({antialias: true, alpha: false});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.outputColorSpace = T.SRGBColorSpace;
    this.renderer.domElement.setAttribute('aria-label', 'Live 3D head, controller, and hand poses');
    this.renderer.domElement.tabIndex = 0;
    container.prepend(this.renderer.domElement);
    this.scene.add(new T.HemisphereLight(0xffffff, 0xd4d4d4, 2.3));
    const key = new T.DirectionalLight(0xffffff, 2.6); key.position.set(2, 4, 3); this.scene.add(key);
    const rim = new T.DirectionalLight(0xe5e5e5, 1.5); rim.position.set(-2, 2, -3); this.scene.add(rim);
    const grid = new T.GridHelper(8, 32, 0x525252, 0xd4d4d4); this.scene.add(grid);
    const origin = new T.AxesHelper(0.45); origin.position.y = 0.005; this.scene.add(origin);
    const originLabel = label('0,0,0', '#525252', 0.075); originLabel.position.set(0, 0.05, 0.25); this.scene.add(originLabel);
    this.hands = {left: controller('left'), right: controller('right')};
    this.handSkeletons = {left: handSkeleton('left'), right: handSkeleton('right')};
    for (const hand of Object.values(this.hands)) { this.scene.add(hand.root); hand.apply(null, false); }
    for (const skel of Object.values(this.handSkeletons)) { this.scene.add(skel.group); }
    this.head = headset(); this.scene.add(this.head.root); this.head.apply(null, false);
    this.headLocked = false;
    this.target = new T.Vector3();
    this.axesEnabled = true;
    this.everTracked = false;
    this.autoFocused = false;
    this.pointers = new Map();
    this.reset();
    this.setHeadLocked(true);
    this.installControls();
    this.resizeObserver = new ResizeObserver(() => {
      const width = container.clientWidth, height = container.clientHeight;
      if (!width || !height) return;
      this.camera.aspect = width / height; this.camera.updateProjectionMatrix();
      this.renderer.setSize(width, height, false);
    });
    this.resizeObserver.observe(container);
    this.clock = new T.Clock();
    this.renderer.setAnimationLoop(() => {
      const dt = Math.min(this.clock.getDelta(), 0.1);
      if (document.hidden || document.body.classList.contains('xr-active')) return;
      const weight = 1 - Math.exp(-dt * 22);
      for (const hand of [...Object.values(this.hands), this.head]) {
        if (hand.tracked) { hand.root.position.lerp(hand.target, weight); hand.root.quaternion.slerp(hand.rotation, weight); }
        hand.axes.visible = this.axesEnabled && hand.tracked;
      }
      this.updateCamera();
      this.renderer.render(this.scene, this.camera);
    });
    container.dataset.ready = 'true';
  }

  update(state) {
    let count = 0;
    for (const [name, hand] of Object.entries(this.hands)) {
      const pkt = state.latest?.[`${name}Controller`];
      const isHandMode = pkt?.inputKind === 'hand-tracking';
      const hasSkel = isHandMode && this.handSkeletons[name].update(pkt?.joints, state.streaming && pkt?.tracked);
      hand.root.visible = !hasSkel;
      if (!hasSkel) this.handSkeletons[name].update(null, false);
      hand.apply(pkt, state.streaming);
      this.container.dataset[`${name}Tracked`] = String(hand.tracked);
      if (hand.tracked) count++;
    }
    this.head.apply(state.latest?.head, state.streaming);
    this.container.dataset.headTracked = String(this.head.tracked);
    if (count || this.head.tracked) this.everTracked = true;
    if (count === 2 && !this.autoFocused && !this.headLocked) { this.focus(true); this.autoFocused = true; }
    this.updateViewUI();
  }

  updateViewUI() {
    const count = Object.values(this.hands).filter(hand => hand.tracked).length;
    const headStatus = this.head.tracked ? 'Head tracked' : 'Head untracked';
    const handsStatus = count === 2 ? 'Dual tracking' : count === 1 ? 'Single tracking' : 'Untracked';
    document.getElementById('spatialStatus').textContent = this.headLocked
      ? this.head.tracked ? `Head view · ${handsStatus}`
        : this.head.seen ? 'Head tracking lost · view paused' : 'Head view · waiting for head pose'
      : count || this.head.tracked ? `● ${headStatus} · ${handsStatus}`
        : this.everTracked ? 'Tracking paused · holding last pose' : 'Demo layout · Waiting for tracking';
    const button = document.getElementById('lockHeadView');
    button.disabled = !this.headLocked && !this.head.tracked;
    button.setAttribute('aria-pressed', String(this.headLocked));
    button.textContent = this.headLocked ? 'Exit Head View' : 'Head View';
    button.title = this.headLocked ? 'Return to orbit view' : this.head.tracked ? 'View from headset pose' : 'Available once head tracking is active';
    document.getElementById('fitView').disabled = this.headLocked;
    this.container.dataset.viewMode = this.headLocked ? 'head' : 'orbit';
    this.container.querySelector('.spatial-caption').textContent = this.headLocked
      ? 'First-person view · follows headset pose · click Head View to exit'
      : 'Drag to orbit · Scroll to zoom · Right-drag / Shift-drag to pan';
  }

  setHeadLocked(enabled) {
    this.headLocked = enabled;
    this.pointers.clear();
    // Hide the headset in first-person so its shell cannot occlude the camera.
    this.head.root.visible = !enabled;
    this.camera.fov = enabled ? 90 : 40;
    this.camera.updateProjectionMatrix();
    this.updateCamera();
    this.updateViewUI();
  }

  updateCamera() {
    if (this.headLocked) {
      // WebXR viewer and THREE cameras both look along local -Z.
      // Retain the last view when tracking is lost, rather than using a fake pose.
      if (this.head.tracked) {
        this.camera.position.copy(this.head.root.position);
        this.camera.quaternion.copy(this.head.root.quaternion);
      }
      return;
    }
    this.camera.position.setFromSpherical(new T.Spherical(this.distance, this.phi, this.theta)).add(this.target);
    this.camera.lookAt(this.target);
  }

  reset() {
    if (this.headLocked) this.setHeadLocked(false);
    this.target.set(0, 1.25, -0.15); this.distance = 2.1; this.theta = 0.4; this.phi = 1.05;
    this.updateCamera();
  }

  focus(includeHead = false) {
    if (this.headLocked) return;
    const hands = [...Object.values(this.hands), ...(includeHead ? [this.head] : [])].filter(hand => hand.seen);
    if (!hands.length) { this.reset(); return; }
    this.target.set(0, 0, 0);
    for (const hand of hands) this.target.add(hand.target);
    this.target.divideScalar(hands.length);
    const spread = Math.max(...hands.map(hand => hand.target.distanceTo(this.target))) + 0.23;
    const halfFov = Math.min(this.camera.fov * Math.PI / 360, Math.atan(Math.tan(this.camera.fov * Math.PI / 360) * this.camera.aspect));
    this.distance = Math.max(0.65, spread / Math.sin(halfFov) * 1.1);
    this.updateCamera();
  }

  pan(dx, dy) {
    const scale = this.distance * 0.0015;
    const right = new T.Vector3().setFromMatrixColumn(this.camera.matrix, 0);
    const up = new T.Vector3().setFromMatrixColumn(this.camera.matrix, 1);
    this.target.addScaledVector(right, -dx * scale).addScaledVector(up, dy * scale);
  }

  installControls() {
    const canvas = this.renderer.domElement;
    canvas.addEventListener('contextmenu', event => event.preventDefault());
    canvas.addEventListener('pointerdown', event => {
      if (this.headLocked) return;
      canvas.setPointerCapture(event.pointerId);
      this.pointers.set(event.pointerId, {x: event.clientX, y: event.clientY});
    });
    canvas.addEventListener('pointermove', event => {
      if (this.headLocked) return;
      const before = this.pointers.get(event.pointerId);
      if (!before) return;
      const other = [...this.pointers].find(([id]) => id !== event.pointerId)?.[1];
      const dx = event.clientX - before.x, dy = event.clientY - before.y;
      if (other) {
        const oldDistance = Math.hypot(before.x - other.x, before.y - other.y);
        const newDistance = Math.hypot(event.clientX - other.x, event.clientY - other.y);
        if (newDistance > 1) this.distance = T.MathUtils.clamp(this.distance * oldDistance / newDistance, 0.25, 15);
        this.pan(dx / 2, dy / 2);
      } else if (event.buttons === 2 || event.shiftKey) this.pan(dx, dy);
      else { this.theta -= dx * 0.006; this.phi = T.MathUtils.clamp(this.phi - dy * 0.006, 0.08, Math.PI - 0.08); }
      this.pointers.set(event.pointerId, {x: event.clientX, y: event.clientY});
    });
    for (const name of ['pointerup', 'pointercancel', 'lostpointercapture']) canvas.addEventListener(name, event => this.pointers.delete(event.pointerId));
    canvas.addEventListener('wheel', event => {
      event.preventDefault();
      if (this.headLocked) return;
      this.distance = T.MathUtils.clamp(this.distance * Math.exp(T.MathUtils.clamp(event.deltaY * 0.001, -0.4, 0.4)), 0.25, 15);
    }, {passive: false});
  }

  dispose() {
    this.resizeObserver.disconnect(); this.renderer.setAnimationLoop(null);
    this.scene.traverse(object => {
      object.geometry?.dispose();
      for (const material of Array.isArray(object.material) ? object.material : [object.material]) {
        material?.map?.dispose(); material?.dispose();
      }
    });
    this.renderer.dispose();
  }
}
