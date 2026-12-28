// Draws the arms from the official SO-101 model (model/so101.urdf).

import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { STLLoader } from './vendor/STLLoader.js';

const MODEL = 'model/';
const RAD = Math.PI / 180;
const numbers = (text) => text.trim().split(/\s+/).map(Number);

const HIDDEN = new THREE.MeshBasicMaterial({ colorWrite: false });

// Our gripper value is 0 to 100. The model wants an angle between its two limits.
const GRIPPER = [-10, 100];

/** Put `object` where a URDF <origin> says. URDF angles are fixed-axis, which is ZYX here. */
function place(object, origin) {
  if (!origin) return;
  object.position.set(...numbers(origin.getAttribute('xyz') || '0 0 0'));
  const [roll, pitch, yaw] = numbers(origin.getAttribute('rpy') || '0 0 0');
  object.rotation.set(roll, pitch, yaw, 'ZYX');
}

/** One copy of the arm. `ghost` copies are see-through and only show a pose. */
class Arm {
  constructor(urdf, shapes, colour, ghost) {
    this.root = new THREE.Group();
    this.joints = {};
    this.materials = [];
    const material = (hex, name) => {
      const made = new THREE.MeshStandardMaterial({
        color: hex, roughness: name === 'sts3215' ? .5 : .75, metalness: 0,
        transparent: ghost, depthWrite: !ghost,
      });
      this.materials.push(made);
      return made;
    };
    const printed = material(colour, '3d_printed');
    const motor = material(ghost ? colour : 0x25292b, 'sts3215');

    const links = {};
    for (const link of urdf.querySelectorAll('robot > link')) {
      const group = links[link.getAttribute('name')] = new THREE.Group();
      // The base never moves, so ghosts leave it out
      if (ghost && link.getAttribute('name') === 'base_link') continue;
      for (const visual of link.querySelectorAll(':scope > visual')) {
        const file = visual.querySelector('mesh').getAttribute('filename');
        const isMotor = visual.querySelector('material')?.getAttribute('name') === 'sts3215';
        const mesh = new THREE.Mesh(shapes[file], isMotor ? motor : printed);
        mesh.castShadow = !ghost;
        mesh.receiveShadow = !ghost;
        place(mesh, visual.querySelector(':scope > origin'));
        group.add(mesh);
        if (ghost) {
          // Fill in depth first, so only the ghost's outside shows and not every part inside it
          const depth = new THREE.Mesh(shapes[file], HIDDEN);
          depth.position.copy(mesh.position);
          depth.quaternion.copy(mesh.quaternion);
          depth.renderOrder = 1;
          mesh.renderOrder = 2;
          group.add(depth);
        }
      }
    }
    for (const joint of urdf.querySelectorAll('robot > joint')) {
      const frame = new THREE.Group();
      place(frame, joint.querySelector('origin'));
      links[joint.querySelector('parent').getAttribute('link')].add(frame);
      const child = links[joint.querySelector('child').getAttribute('link')];
      frame.add(child);
      if (joint.getAttribute('type') === 'revolute') {
        const axis = new THREE.Vector3(...numbers(joint.querySelector('axis').getAttribute('xyz')));
        this.joints[joint.getAttribute('name')] = { child, axis };
      }
    }
    this.root.add(links.base_link);
  }

  pose(angles) {
    for (const [name, { child, axis }] of Object.entries(this.joints)) {
      const value = angles[name];
      const degrees = name === 'gripper'
        ? GRIPPER[0] + value / 100 * (GRIPPER[1] - GRIPPER[0]) : value;
      child.quaternion.setFromAxisAngle(axis, degrees * RAD);
    }
  }

  fade(opacity) {
    this.root.visible = opacity > 0.02;
    for (const material of this.materials) material.opacity = opacity;
  }
}

export async function createView(panel) {
  const css = (name) => getComputedStyle(document.documentElement).getPropertyValue(name).trim();

  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  renderer.shadowMap.enabled = true;
  panel.prepend(renderer.domElement);

  const scene = new THREE.Scene();
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8a9296, 2));
  const sun = new THREE.DirectionalLight(0xffffff, 2.4);
  sun.position.set(.5, .9, .5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.radius = 5;
  sun.shadow.bias = -0.0005;
  Object.assign(sun.shadow.camera, { left: -.6, right: .6, top: .6, bottom: -.6, near: .1, far: 3 });
  scene.add(sun);

  const table = new THREE.Mesh(new THREE.CircleGeometry(.62, 72), new THREE.ShadowMaterial({ opacity: .2 }));
  table.rotation.x = -Math.PI / 2;
  table.receiveShadow = true;
  scene.add(table);
  let grid;

  const camera = new THREE.PerspectiveCamera(32, 1, .01, 10);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.maxPolarAngle = Math.PI * .52;
  controls.minDistance = .3;
  controls.maxDistance = 2.5;
  controls.enablePan = false;
  const resetView = () => {
    controls.target.set(.1, .19, 0);
    camera.position.set(.56, .5, .88);
  };
  resetView();

  // Load the model once and share its shapes between the copies
  const text = await (await fetch(MODEL + 'so101.urdf')).text();
  const urdf = new DOMParser().parseFromString(text, 'text/xml');
  const files = new Set([...urdf.querySelectorAll('visual mesh')].map((m) => m.getAttribute('filename')));
  const loader = new STLLoader();
  const shapes = {};
  await Promise.all([...files].map(async (file) => { shapes[file] = await loader.loadAsync(MODEL + file); }));

  const world = new THREE.Group();
  world.rotation.x = -Math.PI / 2;          // the model has Z up, three.js has Y up
  world.position.y = .0024;                 // the model's feet are this far below its origin
  scene.add(world);
  const arms = {
    follower: new Arm(urdf, shapes, css('--follower'), false),
    leader: new Arm(urdf, shapes, css('--leader'), true),
    rest: new Arm(urdf, shapes, 0x8a9396, true),
  };
  for (const arm of Object.values(arms)) {
    world.add(arm.root);
    arm.root.visible = false;
  }

  function drawGrid() {
    if (grid) scene.remove(grid);
    grid = new THREE.GridHelper(1, 20, css('--line'), css('--line'));
    grid.position.y = -.0005;
    scene.add(grid);
  }
  drawGrid();
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', drawGrid);

  new ResizeObserver(() => {
    const { clientWidth: width, clientHeight: height } = panel;
    if (!width || !height) return;
    renderer.setSize(width, height);
    camera.aspect = width / height;
    camera.fov = width / height < 1.2 ? 44 : 32;
    camera.updateProjectionMatrix();
  }).observe(panel);

  // The page sets targets; the drawing glides to them so it looks smooth between updates
  const targets = { follower: null, leader: null, rest: null };
  const shown = {};
  let showRest = false;
  let last = performance.now();

  renderer.setAnimationLoop((now) => {
    const blend = 1 - Math.exp(-(now - last) / 40);
    last = now;
    for (const [role, target] of Object.entries(targets)) {
      if (!target) {
        shown[role] = null;
        arms[role].root.visible = false;
        continue;
      }
      shown[role] ??= { ...target };
      for (const name in target) shown[role][name] += (target[name] - shown[role][name]) * blend;
      arms[role].pose(shown[role]);
    }
    if (shown.follower) arms.follower.root.visible = true;
    if (shown.leader) {
      // The leader fades out as the two line up, so a match looks like a single arm
      const gap = shown.follower ? Math.max(...Object.keys(shown.leader).map(
        (name) => Math.abs(shown.leader[name] - shown.follower[name]))) : Infinity;
      arms.leader.fade(shown.follower ? .5 * Math.min(1, Math.max(0, gap - 1.5) / 5) : .9);
    }
    if (shown.rest) arms.rest.fade(showRest ? .55 : 0);
    controls.update();
    renderer.render(scene, camera);
  });

  return {
    set(role, angles) { targets[role] = angles; },
    previewRest(on) { showRest = on; },
    resetView,
  };
}
