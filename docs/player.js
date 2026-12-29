/* 3D replay of the recorded AGV telemetry.
 *
 * What is real:  vehicle position, speed, state, LiDAR distance, battery,
 *                temperature and events. All come from replay.js.
 * What is drawn: the warehouse, the robot arm and the operator. They give
 *                context and never influence the data.
 *
 * Scale: 1 scene unit = 1 metre. The route runs along X, from 0 to 40.
 * The vehicle's nose is at its recorded position, because that is where the
 * front LiDAR measures from.
 *
 *   1. helpers   2. warehouse   3. vehicle   4. obstacle and operator
 *   5. camera    6. drawing one instant      7. playback and controls
 *   8. language
 */
(function () {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const TICKS_PER_SECOND = 10;           // the controller runs at 10 Hz
  const ROUTE_M = 40;
  const OBSTACLE_M = 18, OBSTACLE_LEN = 1.2;
  const WAYPOINTS = [["WH_DOCK", 0], ["AISLE_A", 12], ["CROSSING_B", 26], ["ASSEMBLY_CELL_3", 40]];

  const STATES = {
    NAVIGATING:     { color: 0x3ddc97, badge: "nav",  text: "Path clear, cruising at 1.2 m/s" },
    SLOWING:        { color: 0xffb020, badge: "slow", text: "Obstacle within 3.0 m, reduced to 0.4 m/s" },
    OBSTACLE_STOP:  { color: 0xff6b3d, badge: "stop", text: "Obstacle within 1.5 m, holding position" },
    ARRIVED:        { color: 0x55c8e8, badge: "done", text: "Pallet delivered at ASSEMBLY_CELL_3" },
    EMERGENCY_STOP: { color: 0xff3b30, badge: "stop", text: "Safe state, latched until an operator resets" }
  };
  let lang = "en";
  /* The Spanish version of a short text, or the same text in English. */
  function say(text) {
    if (lang === "en") return text;
    const rule = ES.patterns.find((p) => p[0].test(text));
    return rule ? text.replace(rule[0], rule[1]) : ES.words[text] || text;
  }
  const css = (hex) => "#" + hex.toString(16).padStart(6, "0");
  const clamp01 = (v) => Math.max(0, Math.min(1, v));
  const smooth = (v) => { v = clamp01(v); return v * v * (3 - 2 * v); };
  const lerp = (a, b, k) => a + (b - a) * k;

  const stage = $("stage"), label = $("range-label");
  let renderer = null;
  try {
    renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
  } catch (err) {
    $("no-webgl").hidden = false;        // readouts and timeline still work
  }

  /* ================= 1. helpers ================= */
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x10191c);
  scene.fog = new THREE.Fog(new THREE.Color(0x10191c).convertSRGBToLinear(), 16, 44);

  /* Lighting is calculated in linear colour; hex codes are written in sRGB. */
  const linear = (hex) => new THREE.Color(hex).convertSRGBToLinear();

  function mat(color, rough, metal) {
    return new THREE.MeshStandardMaterial({
      color: linear(color), roughness: rough === undefined ? 0.8 : rough, metalness: metal || 0
    });
  }
  function glow(color, opacity) {
    return new THREE.MeshBasicMaterial({
      color: linear(color), transparent: opacity !== undefined, opacity: opacity === undefined ? 1 : opacity,
      depthWrite: opacity === undefined, side: THREE.DoubleSide
    });
  }
  function add(parent, geometry, material, x, y, z, shadows) {
    const mesh = new THREE.Mesh(geometry, material);
    mesh.position.set(x, y, z);
    if (shadows !== false) { mesh.castShadow = true; mesh.receiveShadow = true; }
    parent.add(mesh);
    return mesh;
  }
  const box = (parent, w, h, d, material, x, y, z, shadows) =>
    add(parent, new THREE.BoxGeometry(w, h, d), material, x, y, z, shadows);
  function floorPatch(parent, w, d, material, x, y, z) {
    const mesh = add(parent, new THREE.PlaneGeometry(w, d), material, x, y, z, false);
    mesh.rotation.x = -Math.PI / 2;
    return mesh;
  }
  /* Box with rounded vertical edges, seen from above as a rounded rectangle. */
  function roundedBox(w, h, d, r) {
    const s = new THREE.Shape(), x = w / 2, y = d / 2;
    s.moveTo(-x + r, -y); s.lineTo(x - r, -y); s.quadraticCurveTo(x, -y, x, -y + r);
    s.lineTo(x, y - r); s.quadraticCurveTo(x, y, x - r, y); s.lineTo(-x + r, y);
    s.quadraticCurveTo(-x, y, -x, y - r); s.lineTo(-x, -y + r); s.quadraticCurveTo(-x, -y, -x + r, -y);
    const g = new THREE.ExtrudeGeometry(s, { depth: h, bevelEnabled: false, curveSegments: 8 });
    g.rotateX(-Math.PI / 2);
    return g;
  }
  /* Repeatable "random" numbers: the warehouse looks the same on every visit. */
  let seed = 7;
  const rnd = () => (seed = (seed * 16807) % 2147483647) / 2147483647;

  /* ================= 2. warehouse ================= */
  scene.add(new THREE.HemisphereLight(0xc4dde4, 0x263033, 0.75));
  const sun = new THREE.DirectionalLight(0xfff0dc, 1.25);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.camera.left = sun.shadow.camera.bottom = -13;
  sun.shadow.camera.right = sun.shadow.camera.top = 13;
  sun.shadow.camera.far = 40;
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.03;
  scene.add(sun, sun.target);

  floorPatch(scene, 100, 50, mat(0x59676a, 0.75), 20, 0, 0).receiveShadow = true;
  const joint = mat(0x4c595c, 1);
  for (let x = -12; x <= 52; x += 4) floorPatch(scene, 0.04, 40, joint, x, 0.003, 0);

  const yellow = mat(0xd9a51c, 0.7), white = mat(0xc9d2d1, 0.8);
  [[-2, 23.4], [28.6, 46]].forEach(([a, b]) =>
    [-1.55, 1.55].forEach((z) => floorPatch(scene, b - a, 0.1, yellow, (a + b) / 2, 0.006, z)));
  for (let i = 0; i < 7; i++)            // pedestrian crossing at CROSSING_B
    floorPatch(scene, 0.34, 3.1, white, 24 + i * 0.66, 0.006, 0);

  floorPatch(scene, ROUTE_M, 0.07, mat(0x26363a, 0.9), ROUTE_M / 2, 0.009, 0);
  const trail = floorPatch(scene, 1, 0.07, glow(0x55c8e8), 0, 0.012, 0);

  const upright = mat(0x2f6076, 0.55, 0.3), beamMat = mat(0xc8682a, 0.6, 0.2), deck = mat(0x6d5a42, 0.9);
  const cartons = [];
  function rack(from, bays, z) {
    const bay = 2.6;
    for (let i = 0; i <= bays; i++)
      [-0.5, 0.5].forEach((dz) => box(scene, 0.09, 4.4, 0.09, upright, from + i * bay, 2.2, z + dz));
    for (let i = 0; i < bays; i++) {
      const cx = from + (i + 0.5) * bay;
      [0.25, 1.65, 3.05].forEach((y) => {
        [-0.5, 0.5].forEach((dz) => box(scene, bay - 0.09, 0.11, 0.05, beamMat, cx, y, z + dz));
        box(scene, bay - 0.1, 0.03, 1, deck, cx, y + 0.06, z);
        for (let k = 0; k < 3; k++) {
          if (rnd() < 0.16) continue;
          cartons.push([cx - 0.82 + k * 0.82, y + 0.08, z + (rnd() - 0.5) * 0.12, 0.62 + rnd() * 0.12, 0.45 + rnd() * 0.6, 0.74]);
        }
      });
    }
  }
  rack(1.6, 8, -2.9); rack(29.2, 2, -2.9);
  rack(-4, 11, -6.4);
  const cartonMesh = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), mat(0xffffff, 0.92), cartons.length);
  const m4 = new THREE.Matrix4(), tint = new THREE.Color();
  cartons.forEach((c, i) => {
    m4.makeScale(c[3], c[4], c[5]).setPosition(c[0], c[1] + c[4] / 2, c[2]);
    cartonMesh.setMatrixAt(i, m4);
    cartonMesh.setColorAt(i, rnd() < 0.18 ? tint.setHex(0x5f8a93).convertSRGBToLinear()
      : tint.setHSL(0.085, 0.34 + rnd() * 0.1, 0.42 + rnd() * 0.15).convertSRGBToLinear());
  });
  cartonMesh.castShadow = cartonMesh.receiveShadow = true;
  scene.add(cartonMesh);

  /* overhead waypoint signs, painted on small canvases */
  function sign(name, metres, x) {
    const canvas = document.createElement("canvas");
    canvas.width = 768; canvas.height = 176;
    const texture = new THREE.CanvasTexture(canvas);
    texture.encoding = THREE.sRGBEncoding;
    function paint() {
      const c = canvas.getContext("2d");
      c.fillStyle = "#174E5E"; c.fillRect(0, 0, 768, 176);
      c.fillStyle = "#F2F6F5"; c.textBaseline = "middle";
      c.font = "600 68px Archivo, 'Arial Narrow', sans-serif";
      c.fillText(name.replace(/_/g, " "), 36, 92, 530);
      c.textAlign = "right"; c.fillStyle = "#8FD3E3";
      c.fillText(metres + " m", 734, 92);
      c.textAlign = "left";
      texture.needsUpdate = true;
    }
    paint();
    if (document.fonts) document.fonts.load("600 68px Archivo").then(paint, () => {});
    add(scene, new THREE.PlaneGeometry(2.9, 0.665), new THREE.MeshBasicMaterial({ map: texture }), x, 3.25, -1.75, false);
    box(scene, 2.98, 0.74, 0.05, mat(0x0d2b34), x, 3.25, -1.785);
    [-1.2, 1.2].forEach((dx) => box(scene, 0.03, 4, 0.03, upright, x + dx, 5.6, -1.785, false));
    floorPatch(scene, 0.09, 1.5, white, x, 0.008, 0);
  }
  WAYPOINTS.forEach(([name, m]) => sign(name, m, m));

  /* loading dock behind the start of the route */
  const wall = mat(0x3b494c, 0.95);
  box(scene, 0.3, 7, 22, wall, -6.4, 3.5, 0);
  box(scene, 0.1, 3.4, 3.4, mat(0x93a3a3, 0.6, 0.2), -6.2, 1.7, 0);
  for (let i = 1; i < 6; i++) box(scene, 0.04, 0.04, 3.4, wall, -6.13, i * 0.57, 0, false);
  box(scene, 70, 7, 0.3, wall, 20, 3.5, -9.2);
  box(scene, 0.3, 7, 40, wall, 50, 3.5, 10);

  /* assembly cell: work table, fence and an articulated arm */
  const steel = mat(0x8c9a9c, 0.4, 0.6), dark = mat(0x20292c, 0.7), armMat = mat(0xdfe5e4, 0.4, 0.1);
  box(scene, 3.4, 0.1, 1.2, steel, 41.2, 0.86, -3.1);
  [[-1.55, -0.5], [1.55, -0.5], [-1.55, 0.5], [1.55, 0.5]].forEach(([dx, dz]) =>
    box(scene, 0.09, 0.82, 0.09, dark, 41.2 + dx, 0.41, -3.1 + dz));
  for (let i = 0; i < 4; i++) box(scene, 0.42, 0.26, 0.42, steel, 40.1 + i * 0.68, 1.04, -3.05);
  for (let i = 0; i <= 5; i++) box(scene, 0.07, 2, 0.07, yellow, 36.4 + i * 2, 1, -4.7);
  for (let i = 0; i < 5; i++) box(scene, 10, 0.02, 0.02, steel, 41.4, 0.35 + i * 0.38, -4.7, false);

  const arm = new THREE.Group(); arm.position.set(38.9, 0, -2.7); scene.add(arm);
  add(arm, new THREE.CylinderGeometry(0.27, 0.34, 0.75, 24), dark, 0, 0.375, 0);
  const turret = new THREE.Group(); turret.position.y = 0.75; arm.add(turret);
  add(turret, new THREE.CylinderGeometry(0.2, 0.22, 0.3, 24), armMat, 0, 0.15, 0);
  function link(parent, y, length, radius) {
    const g = new THREE.Group(); g.position.y = y; parent.add(g);
    const hub = add(g, new THREE.CylinderGeometry(radius * 1.35, radius * 1.35, radius * 3, 20), mat(0x2c7f97, 0.4), 0, 0, 0);
    hub.rotation.x = Math.PI / 2;
    add(g, new THREE.CylinderGeometry(radius * 0.8, radius, length, 18), armMat, 0, length / 2, 0);
    return g;
  }
  const upper = link(turret, 0.32, 1.0, 0.13), fore = link(upper, 1.0, 0.85, 0.1), wrist = link(fore, 0.85, 0.22, 0.07);
  box(wrist, 0.2, 0.05, 0.1, dark, 0, 0.24, 0);
  [-0.07, 0.07].forEach((dx) => box(wrist, 0.025, 0.14, 0.06, dark, dx, 0.32, 0));

  /* ================= 3. vehicle ================= */
  const agv = new THREE.Group(); scene.add(agv);
  const L = 1.4, W = 0.86;
  add(agv, roundedBox(L, 0.2, W, 0.13), mat(0xe4eae9, 0.35, 0.05), -L / 2, 0.13, 0);
  add(agv, roundedBox(L - 0.06, 0.05, W - 0.06, 0.12), mat(0x232d30, 0.5, 0.3), -L / 2, 0.36, 0);
  add(agv, roundedBox(L - 0.12, 0.09, W - 0.12, 0.1), dark, -L / 2, 0.05, 0);

  const stateMat = glow(0x3ddc97);       // light strip, always the state colour
  add(agv, roundedBox(L + 0.015, 0.035, W + 0.015, 0.135), stateMat, -L / 2, 0.325, 0, false);
  const halo = new THREE.PointLight(linear(0x3ddc97), 1, 4.5, 2); halo.position.set(-0.3, 0.55, 0.95); agv.add(halo);

  const motorMat = new THREE.MeshStandardMaterial({ color: linear(0x3a4548), roughness: 0.6, emissive: linear(0xff4a12), emissiveIntensity: 0 });
  box(agv, 0.34, 0.1, 0.02, motorMat, -L + 0.36, 0.22, W / 2 + 0.004, false);   // motor cover, glows when hot
  add(agv, new THREE.CylinderGeometry(0.075, 0.085, 0.09, 24), dark, -0.1, 0.45, 0);   // LiDAR housing
  const lidarEye = add(agv, new THREE.CylinderGeometry(0.079, 0.079, 0.025, 24), glow(0x55c8e8), -0.1, 0.455, 0, false);

  const wheels = [];
  [[-0.3, 1], [-1.1, 1], [-0.3, -1], [-1.1, -1]].forEach(([x, side]) => {
    const w = new THREE.Group(); w.position.set(x, 0.1, side * (W / 2 - 0.02)); agv.add(w);
    add(w, new THREE.CylinderGeometry(0.1, 0.1, 0.07, 24), dark, 0, 0, 0).rotation.x = Math.PI / 2;
    box(w, 0.13, 0.025, 0.075, steel, 0, 0, 0, false);
    wheels.push(w);
  });

  /* payload: a pallet of machined housings */
  const wood = mat(0xa9835a, 0.9);
  function pallet(parent, x, y, length, width) {
    const g = new THREE.Group(); g.position.set(x, y, 0); parent.add(g);
    for (let i = 0; i < 5; i++) box(g, length, 0.022, width / 6.4, wood, 0, 0.12, -width / 2 + width * (0.08 + i * 0.21));
    [-1, 0, 1].forEach((k) => box(g, 0.09, 0.1, width, wood, k * (length / 2 - 0.05), 0.055, 0));
    return g;
  }
  const load = pallet(agv, -0.8, 0.41, 1.05, 0.76);
  const alloy = mat(0xa9b6b9, 0.32, 0.65), bore = mat(0x1d2427, 0.6);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 2; j++) for (let k = 0; k < 2; k++) {
    if (k === 1 && i === 2) continue;
    const x = -0.34 + i * 0.34, y = 0.27 + k * 0.28, z = -0.18 + j * 0.36;
    box(load, 0.29, 0.25, 0.31, alloy, x, y, z);
    add(load, new THREE.CylinderGeometry(0.075, 0.075, 0.01, 20), bore, x, y, z + 0.156, false).rotation.x = Math.PI / 2;
  }

  /* safety bands on the floor: exactly the limits in controller.py */
  const bands = [
    { from: 0.0, to: 0.6, color: 0xff3b30, on: (d) => d <= 0.6 },
    { from: 0.6, to: 1.5, color: 0xff6b3d, on: (d) => d > 0.6 && d <= 1.5 },
    { from: 1.5, to: 3.0, color: 0xffb020, on: (d) => d > 1.5 && d <= 3.0 }
  ].map((b) => {
    const m = glow(b.color, 0.2);
    floorPatch(agv, b.to - b.from - 0.03, 1.1, m, (b.from + b.to) / 2, 0.016, 0);
    return { material: m, on: b.on };
  });

  /* LiDAR fan: one metre long, then scaled to the measured distance */
  function fan(half, inner, outer) {
    const p = [], c = [], n = 24;
    for (let i = 0; i < n; i++) {
      const a = -half + (2 * half * i) / n, b = -half + (2 * half * (i + 1)) / n;
      p.push(0, 0, 0, 1, 0, Math.tan(b), 1, 0, Math.tan(a));
      c.push(inner, inner, inner, outer, outer, outer, outer, outer, outer);
    }
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(p, 3));
    g.setAttribute("color", new THREE.Float32BufferAttribute(c, 3));
    return g;
  }
  const beamMatl = new THREE.MeshBasicMaterial({
    color: linear(0x55c8e8), vertexColors: true, transparent: true, opacity: 0.5,
    blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide
  });
  const beam = new THREE.Group(); beam.position.set(0, 0.45, 0); agv.add(beam);
  beam.add(new THREE.Mesh(fan(0.16, 0.8, 0.12), beamMatl));
  const sweep = new THREE.Mesh(fan(0.012, 1, 0.8), beamMatl); beam.add(sweep);
  const hit = box(agv, 0.02, 0.05, 0.7, glow(0xffffff), 0, 0.45, 0, false);

  /* ================= 4. obstacle and operator ================= */
  const blocker = new THREE.Group(); scene.add(blocker);
  const lost = pallet(blocker, OBSTACLE_M + OBSTACLE_LEN / 2, 0, OBSTACLE_LEN, 0.95);
  const kraft = mat(0xb98a55, 0.92), tape = mat(0xd8c39a, 0.7);
  [[-0.29, 0.13, -0.23], [0.29, 0.13, -0.23], [-0.29, 0.13, 0.23], [0.29, 0.13, 0.23], [-0.2, 0.6, 0]].forEach(([x, y, z]) => {
    box(lost, 0.54, 0.46, 0.43, kraft, x, y + 0.23, z);
    box(lost, 0.545, 0.465, 0.06, tape, x, y + 0.23, z, false);
  });

  const person = new THREE.Group(); person.position.x = OBSTACLE_M + OBSTACLE_LEN / 2; scene.add(person);
  const cloth = mat(0x24384a, 0.9), vest = mat(0xf08a1d, 0.8), skin = mat(0xb98263, 0.8);
  const legs = [-0.1, 0.1].map((dx) => {
    const g = new THREE.Group(); g.position.set(dx, 0.82, 0); person.add(g);
    add(g, new THREE.CylinderGeometry(0.085, 0.07, 0.8, 12), cloth, 0, -0.4, 0);
    box(g, 0.13, 0.08, 0.27, dark, 0, -0.78, -0.05);
    return g;
  });
  add(person, new THREE.CylinderGeometry(0.2, 0.17, 0.62, 16), vest, 0, 1.13, 0);
  add(person, new THREE.CylinderGeometry(0.205, 0.2, 0.05, 16), mat(0xe9efcf, 0.4), 0, 1.12, 0);
  add(person, new THREE.SphereGeometry(0.115, 20, 16), skin, 0, 1.58, 0);
  add(person, new THREE.SphereGeometry(0.14, 20, 10, 0, Math.PI * 2, 0, Math.PI / 2), mat(0xf2f5f4, 0.4), 0, 1.6, 0);
  [-0.24, 0.24].forEach((dx) => {
    const a = add(person, new THREE.CylinderGeometry(0.05, 0.045, 0.56, 10), vest, dx, 1.14, -0.17);
    a.rotation.x = 0.95;
  });
  const jack = new THREE.Group(); person.add(jack);
  const jackRed = mat(0xb5382a, 0.5);
  box(jack, 0.44, 0.04, 0.04, jackRed, 0, 0.98, -0.42);
  const pole = box(jack, 0.05, 0.95, 0.05, jackRed, 0, 0.56, -0.55); pole.rotation.x = 0.28;
  box(jack, 0.5, 0.2, 0.18, jackRed, 0, 0.14, -0.7);

  /* The log records only the tick at which the path became clear. The walk is
   * an illustration, timed so the pallet leaves the beam at that same tick. */
  function drawObstacle(tick, present, clearedTick) {
    blocker.visible = person.visible = present;
    if (!present) return;
    const walkIn = smooth((tick - (clearedTick - 42)) / 28);
    const pull = smooth((tick - (clearedTick - 9)) / 20);
    blocker.position.z = pull * 3.3;
    person.position.z = lerp(4.6, 1.4, walkIn) + pull * 3.3;
    const moving = (walkIn > 0 && walkIn < 1) || (pull > 0 && pull < 1);
    const swing = moving ? Math.sin(tick * 0.75) * 0.45 : 0;
    legs[0].rotation.x = swing; legs[1].rotation.x = -swing;
  }

  /* ================= 5. camera ================= */
  const camera = new THREE.PerspectiveCamera(38, 2, 0.05, 90);
  const eye = new THREE.Vector3(), look = new THREE.Vector3();
  const wantEye = new THREE.Vector3(), wantLook = new THREE.Vector3();
  let view = "follow", orbit = 0, tilt = 0, closeness = 0, snap = true;

  function moveCamera(pos, state, dt) {
    const alert = state !== "NAVIGATING" && state !== "ARRIVED";
    const k = snap ? 1 : 1 - Math.exp(-dt * 3.2);
    closeness = lerp(closeness, alert ? 1 : 0, snap ? 1 : 1 - Math.exp(-dt * 1.6));
    if (view === "top") {
      wantLook.set(pos + 2.2, 0, 0); wantEye.set(pos + 2.2, 13, 0.02);
    } else if (view === "onboard") {
      wantLook.set(pos + 6, 0.35, 0); wantEye.set(pos - 2.7, 2.15, 0);
    } else {
      const radius = lerp(9.6, 6.9, closeness) * (camera.aspect < 1.2 ? 1.4 : 1);
      const angle = lerp(-0.5, -0.36, closeness) + orbit;
      const height = Math.max(0.12, lerp(0.36, 0.33, closeness) + tilt);
      wantLook.set(pos + lerp(1.1, 0.75, closeness), 0.75, 0);
      wantEye.set(wantLook.x + Math.sin(angle) * Math.cos(height) * radius,
                  0.75 + Math.sin(height) * radius,
                  Math.cos(angle) * Math.cos(height) * radius);
    }
    eye.lerp(wantEye, k); look.lerp(wantLook, k);
    camera.position.copy(eye); camera.lookAt(look);
    snap = false;
  }

  /* ================= 6. drawing one instant ================= */
  let name = "obstacle", run = REPLAYS[name], clearedTick = null, obstaclePresent = false;
  let time = 0, playing = false, rate = 2;    // time is measured in ticks
  const CYAN = linear(0x55c8e8), RED = linear(0xff3b30);
  const colour = new THREE.Color(), anchor = new THREE.Vector3();
  const lastTick = () => run.frames.length - 1;

  function tone(id, warn, stop) { $(id).className = "v" + (stop ? " bad" : warn ? " warn" : ""); }

  /* How many LiDAR readings in a row have failed, counting this one. */
  function failures(tick) {
    let n = 0;
    while (tick - n >= 0 && run.frames[tick - n][3] === null) n++;
    return n;
  }

  function drawPanel(tick) {
    const [state, pos, speed, lidar, battery, temp] = run.frames[tick];
    const meta = STATES[state];
    const past = run.events.filter((e) => e[0] <= tick);
    const event = past[past.length - 1];
    const fault = state === "EMERGENCY_STOP";

    $("state-badge").className = "badge " + meta.badge;
    $("state-badge").textContent = state;
    $("hud-state").textContent = say(state.replace("_", " "));
    $("hud-state").style.color = css(meta.color);
    $("hud-text").textContent = say(
      fault && event ? event[3].replace("Entered safe state: ", "") :
      lidar === null ? "LiDAR not answering: failed reading " + failures(tick) + " of 5" : meta.text);
    $("hud-event").textContent = event ? say("tick") + " " + event[0] + "  " + say(event[2]) : "";
    stage.classList.toggle("fault", fault);

    $("r-pos").textContent = pos.toFixed(2) + " m";
    $("r-spd").textContent = speed.toFixed(2) + " m/s";
    $("r-lid").textContent = lidar === null ? say("no signal") : lidar >= 9.9 ? say("clear") : lidar.toFixed(2) + " m";
    $("r-bat").textContent = battery.toFixed(1) + " %";
    $("r-tmp").textContent = temp.toFixed(1) + " °C";
    tone("r-lid", lidar !== null && lidar <= 3, lidar === null || lidar <= 1.5);
    tone("r-bat", battery <= 25, battery <= 12);
    tone("r-tmp", temp >= 75, temp >= 85);
    $("clock").textContent = "t = " + (tick / TICKS_PER_SECOND).toFixed(1) + " s";
    $("scrub").value = tick;
    $("scrub").setAttribute("aria-valuetext", (tick / TICKS_PER_SECOND).toFixed(1) + " seconds, " + state);
  }

  function drawScene(dt, now) {
    const tick = Math.floor(time), frame = run.frames[tick];
    const next = run.frames[Math.min(tick + 1, lastTick())];
    const pos = lerp(frame[1], next[1], time - tick);     // smooth between two cycles
    const state = frame[0], lidar = frame[3], fault = state === "EMERGENCY_STOP";

    agv.position.x = pos;
    wheels.forEach((w) => { w.rotation.z = -pos / 0.1; });
    trail.scale.x = Math.max(0.001, pos); trail.position.x = pos / 2;

    colour.setHex(STATES[state].color).convertSRGBToLinear();
    const pulse = fault ? 0.55 + 0.45 * Math.sin(now / 170) : 1;
    stateMat.color.copy(colour).multiplyScalar(pulse);
    halo.color.copy(colour); halo.intensity = (fault ? 2.6 : 1.1) * pulse;
    motorMat.emissiveIntensity = smooth((frame[5] - 66) / 18) * 1.6;

    const reach = lidar === null ? 0 : Math.min(lidar, 10);
    const sees = lidar !== null && lidar < 9.5;
    beam.visible = lidar !== null;
    beam.scale.set(reach || 1, 1, reach || 1);
    sweep.rotation.y = Math.sin(time * 0.9) * 0.14;
    beamMatl.color.copy(sees ? colour : CYAN);
    lidarEye.material.color.copy(lidar === null ? RED : CYAN);
    hit.visible = sees; hit.position.x = reach; hit.material.color.copy(colour);
    bands.forEach((b) => { b.material.opacity = lidar === null ? 0.06 : b.on(lidar) ? 0.72 : 0.2; });

    drawObstacle(time, obstaclePresent, clearedTick);

    const s = time * 0.055;
    turret.rotation.y = 0.5 + Math.sin(s) * 0.75;
    upper.rotation.z = -0.5 - Math.sin(s * 2) * 0.16;
    fore.rotation.z = -1.35 + Math.sin(s * 2 + 0.6) * 0.22;
    wrist.rotation.z = -1.15;

    sun.position.set(pos + 5, 13, 7); sun.target.position.set(pos + 1, 0, 0);
    moveCamera(pos, state, dt);
    renderer.render(scene, camera);

    label.hidden = !(sees || lidar === null);
    if (!label.hidden) {
      anchor.set(pos + (sees ? reach / 2 : 0.1), 0.95, 0).project(camera);
      label.textContent = sees ? lidar.toFixed(2) + " m" : say("LiDAR: no signal");
      label.style.transform = "translate(-50%,-100%) translate(" +
        ((anchor.x + 1) / 2 * stage.clientWidth).toFixed(1) + "px," +
        ((1 - anchor.y) / 2 * stage.clientHeight).toFixed(1) + "px)";
      label.style.background = css(lidar === null ? STATES.EMERGENCY_STOP.color : STATES[state].color);
    }
  }

  /* ================= 7. playback and controls ================= */
  let previous = 0, onScreen = true, shownTick = -1;

  function refresh() {
    const tick = Math.floor(time);
    if (tick !== shownTick) { shownTick = tick; drawPanel(tick); }
  }
  function loop(now) {
    requestAnimationFrame(loop);
    const dt = Math.min(0.1, (now - previous) / 1000); previous = now;
    if (!onScreen) return;
    if (playing) {
      time = Math.min(lastTick(), time + dt * TICKS_PER_SECOND * rate);
      if (time >= lastTick()) setPlaying(false);
    }
    refresh();
    if (renderer) drawScene(dt, now);
  }

  function setPlaying(on) {
    if (on && time >= lastTick()) { time = 0; snap = true; }
    playing = on;
    paintPlay();
  }
  function paintPlay() {
    $("play").textContent = say(playing ? "PAUSE" : time >= lastTick() ? "REPLAY" : "PLAY");
  }

  function choose(scenario) {
    name = scenario; run = REPLAYS[name];
    time = 0; shownTick = -1; snap = true;
    paintTimeline();
    document.querySelectorAll("[data-scenario]").forEach((b) =>
      b.setAttribute("aria-pressed", String(b.dataset.scenario === name)));
    refresh();
  }

  /* The scrub range and its state colours. */
  function paintTimeline() {
    const cleared = run.events.find((e) => e[2] === "OBSTACLE_CLEARED");
    clearedTick = cleared ? cleared[0] : null;
    obstaclePresent = cleared !== undefined;
    $("scrub").max = lastTick();

    /* colour the timeline by state: one stop per state change */
    const stops = []; let start = 0;
    run.frames.forEach((f, i) => {
      if (i === lastTick() || run.frames[i + 1][0] !== f[0]) {
        const c = css(STATES[f[0]].color), n = run.frames.length;
        stops.push(c + " " + (100 * start / n) + "%", c + " " + (100 * (i + 1) / n) + "%");
        start = i + 1;
      }
    });
    $("states").style.background = "linear-gradient(90deg," + stops.join(",") + ")";
  }

  function press(attribute, value) {
    document.querySelectorAll("[data-" + attribute + "]").forEach((b) =>
      b.setAttribute("aria-pressed", String(b.dataset[attribute] === value)));
  }
  document.querySelectorAll("[data-scenario]").forEach((b) =>
    b.addEventListener("click", () => {
      choose(b.dataset.scenario);
      setPlaying(true);
    }));
  document.querySelectorAll("[data-view]").forEach((b) =>
    b.addEventListener("click", () => { view = b.dataset.view; orbit = tilt = 0; press("view", view); }));
  document.querySelectorAll("[data-rate]").forEach((b) =>
    b.addEventListener("click", () => { rate = Number(b.dataset.rate); press("rate", b.dataset.rate); }));
  $("play").addEventListener("click", () => setPlaying(!playing));
  $("scrub").addEventListener("input", (e) => {
    const target = Number(e.target.value);
    if (Math.abs(target - time) > 25) snap = true;
    time = target; setPlaying(false); refresh();
  });

  /* ================= 8. language ================= */
  const marked = [...document.querySelectorAll("[data-t]")];
  const english = marked.map((el) => el.innerHTML);

  function spanish(key) {
    if (key === "architecture-cycle") return ES.cycle;
    const [section, n] = key.split("-");
    return (ES.page[section] || [])[n - 1];
  }

  function paintTitle() {
    document.querySelector(".console-head .title").textContent = (lang === "es" ? "Misión" : "Mission") +
      " M-2027-0114 · " + say("recorded telemetry");
  }

  function setLang(to) {
    lang = to;
    document.documentElement.lang = lang;
    marked.forEach((el, i) => {
      el.innerHTML = lang === "es" && spanish(el.dataset.t) || english[i];
    });
    press("lang", lang);
    paintTitle(); paintPlay();
    shownTick = -1; refresh();
  }

  document.querySelectorAll("[data-lang]").forEach((b) => b.addEventListener("click", () => {
    setLang(b.dataset.lang);
    try { localStorage.setItem("lang", lang); } catch (e) { /* storage blocked: not remembered */ }
  }));

  if (renderer) {
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.outputEncoding = THREE.sRGBEncoding;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.15;
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    stage.prepend(renderer.domElement);

    const fit = () => {
      renderer.setSize(stage.clientWidth, stage.clientHeight, false);
      camera.aspect = stage.clientWidth / stage.clientHeight;
      camera.updateProjectionMatrix();
    };
    new ResizeObserver(fit).observe(stage); fit();

    let drag = null;                     // drag to look around, follow view only
    const canvas = renderer.domElement;
    canvas.addEventListener("pointerdown", (e) => { drag = [e.clientX, e.clientY]; canvas.setPointerCapture(e.pointerId); });
    canvas.addEventListener("pointermove", (e) => {
      if (!drag || view !== "follow") return;
      orbit = Math.max(-0.9, Math.min(1.5, orbit - (e.clientX - drag[0]) * 0.006));
      tilt = Math.max(-0.2, Math.min(0.9, tilt + (e.clientY - drag[1]) * 0.004));
      drag = [e.clientX, e.clientY];
    });
    ["pointerup", "pointercancel"].forEach((t) => canvas.addEventListener(t, () => { drag = null; }));
  }
  new IntersectionObserver((entries) => { onScreen = entries[entries.length - 1].isIntersecting; }).observe(stage);

  let saved = null;
  try { saved = localStorage.getItem("lang"); } catch (e) { /* storage blocked */ }
  const asked = new URLSearchParams(location.search).get("lang") || saved;

  choose(name);
  setLang(asked === "es" ? "es" : "en");
  setPlaying(!window.matchMedia("(prefers-reduced-motion: reduce)").matches);
  requestAnimationFrame(loop);
})();
