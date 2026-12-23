// Live picture of the arm. Sizes come from robot.toml; the shapes are a sketch of the real parts.
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';

const rad = (d) => d * Math.PI / 180;
const DARK = 0x2b3640, PALE = 0xc3ced6;

export function createView(canvas, config, tints) {
  const { shoulder_height: H, upper_arm: L1, forearm: L2, hand: L3 } = config.geometry;
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 10, 8000);
  camera.up.set(0, 0, 1);
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
  renderer.shadowMap.enabled = true;
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(60, 0, 330);
  controls.maxPolarAngle = rad(92);
  controls.minDistance = 500;
  controls.maxDistance = 4000;

  scene.add(new THREE.HemisphereLight(0xffffff, 0x9fb0bb, 2.2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.4);
  sun.position.set(500, -700, 1400);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -900, right: 900, top: 900, bottom: -900, far: 3500 });
  scene.add(sun);

  const table = new THREE.Mesh(new THREE.CircleGeometry(760, 96), new THREE.ShadowMaterial({ opacity: 0.18 }));
  table.receiveShadow = true;
  scene.add(table);
  for (let r = 100; r <= 700; r += 100) {        // a ring every 100 mm, to judge reach
    const ring = new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints(new THREE.EllipseCurve(0, 0, r, r).getPoints(120)),
      new THREE.LineBasicMaterial({ color: r === 500 ? 0x8297a4 : 0xb6c4cd }));
    ring.position.z = 0.5;
    scene.add(ring);
  }

  const paint = (color) => new THREE.MeshStandardMaterial({ color, roughness: 0.55, metalness: 0.05 });
  const mats = tints.map((t) => paint(t));
  const dark = paint(DARK), pale = paint(PALE);
  const add = (parent, geometry, material, x = 0, y = 0, z = 0) => {
    const m = new THREE.Mesh(geometry, material);
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  };
  const disc = (r, w) => new THREE.CylinderGeometry(r, r, w, 64);            // axis along y
  const upright = (r, h, r2 = r) => new THREE.CylinderGeometry(r2, r, h, 64).rotateX(Math.PI / 2);
  // A rounded link from the joint at the origin up to the joint at z = length.
  const link = (length, r0, r1, width) => {
    const s = new THREE.Shape();
    const k = Math.asin((r0 - r1) / length);
    s.absarc(0, 0, r0, Math.PI - k, 2 * Math.PI + k, false);
    s.absarc(0, length, r1, k, Math.PI - k, false);
    const g = new THREE.ExtrudeGeometry(s, { depth: width - 6, bevelSize: 3, bevelThickness: 3, bevelSegments: 3, curveSegments: 32 });
    return g.translate(0, 0, -(width - 6) / 2).rotateX(Math.PI / 2);
  };

  add(scene, upright(118, 50, 108), dark, 0, 0, 25);
  const base = new THREE.Group();
  scene.add(base);
  add(base, upright(104, 14), mats[0], 0, 0, 58);
  for (const y of [-38, 38]) {
    const cheek = new THREE.Shape([[-80, 0], [80, 0], [34, H - 66], [-34, H - 66]].map((p) => new THREE.Vector2(...p)));
    add(base, new THREE.ExtrudeGeometry(cheek, { depth: 10, bevelEnabled: false }).rotateX(Math.PI / 2), pale, 0, y + 5, 65);
    add(base, disc(34, 10), pale, 0, y, H);
  }
  const joint = (parent, z) => {
    const g = new THREE.Group();
    g.position.z = z;
    parent.add(g);
    return g;
  };
  const shoulder = joint(base, H);
  add(shoulder, link(L1, 36, 27, 26), mats[1]);
  add(shoulder, disc(80, 14), dark, 0, 22);
  add(shoulder, new THREE.BoxGeometry(42, 40, 42), dark, 0, 33, L1 - 78);
  const elbow = joint(shoulder, L1);
  add(elbow, link(L2, 27, 18, 24), mats[2]);
  add(elbow, disc(48, 12), dark, 0, -20);
  add(elbow, new THREE.BoxGeometry(42, 40, 42), dark, 0, 32, L2 - 62);
  const wrist = joint(elbow, L2);
  add(wrist, disc(22, 32), mats[3]);
  add(wrist, new THREE.BoxGeometry(38, 38, 44), dark, 0, 0, 38);
  const hand = joint(wrist, 60);
  add(hand, upright(22, 10), mats[4], 0, 0, 5);
  add(hand, new THREE.BoxGeometry(34, 74, 22), pale, 0, 0, 21);
  const jaws = [-1, 1].map((side) => {
    const g = new THREE.BoxGeometry(18, 7, L3 - 60 - 32).translate(0, side * 3.5, (L3 - 60 - 32) / 2);
    return { side, mesh: add(hand, g, dark, 0, 0, 32) };
  });

  function set(q, grip) {
    base.rotation.z = rad(q[0]);
    shoulder.rotation.y = rad(q[1]);
    elbow.rotation.y = rad(q[2]);
    wrist.rotation.y = rad(q[3]);
    hand.rotation.z = rad(q[4]);
    for (const { side, mesh } of jaws) mesh.position.y = side * ((grip ?? 0) / 100) * 20;
  }

  const shown = config.home.slice();
  let target = shown.slice(), grip = 0, highlight = -1;
  function frame() {
    const { clientWidth: w, clientHeight: h } = canvas;
    const px = Math.min(devicePixelRatio, 2);
    if (canvas.width !== Math.floor(w * px) || canvas.height !== Math.floor(h * px)) {
      renderer.setPixelRatio(px);
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    }
    for (let i = 0; i < 5; i++) shown[i] += (target[i] - shown[i]) * 0.35;   // smooth the 10 Hz updates
    set(shown, grip);
    mats.forEach((m, i) => m.emissive.setHex(i === highlight ? 0x553311 : 0));
    controls.update();
    renderer.render(scene, camera);
    requestAnimationFrame(frame);
  }
  camera.position.set(900, -1500, 950);
  frame();
  return {
    update(q, g) { target = q; grip = g; },
    highlight(i) { highlight = i; },
  };
}
