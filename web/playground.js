// playground.js — the hop playground (index.html): a scene from examples/scenes.h,
// run by hop as WebAssembly (playground_bindings.cpp), drawn with three.js.
//
// hop is Z-up, so the camera is too: positions and quaternions go to three.js as they
// come.

import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { ConvexGeometry } from 'three/addons/geometries/ConvexGeometry.js';

const DT = 1 / 64;          // hop's tick, as playground.h's
const THROW_SPEED = 22;     // m/s
const FALLEN_Z = -15;       // below this a body has left the scene: hide it

// Per scene: the camera's target height and distance, and what to say about it.
const SCENES = {
	tower: { z: 2, dist: 10, note: 'Thirty-nine planks with friction, resting asleep. Pull one out of the top half, or knock it over.' },
	pile: { z: 1.2, dist: 17, note: '216 boxes and spheres settle into a pile and fall asleep (greyer). Throw something in to wake them.' },
	tumble: { z: 0, dist: 16, note: 'Boxes, spheres and capsules tumble down a tilted floor with friction, and roll into the trough.' },
	bounce: { z: 3, dist: 13, note: 'Every shape hop has, on springs and ropes, in an elastic room. Balls thrown in start inside it.' },
	turntable: { z: -0.5, dist: 16, note: 'A spinning table carries its riders round by friction alone; the outer ones slide off.' },
	spinners: { z: 3, dist: 9, note: 'No gravity and nothing to hit: a cube turning steadily, a flat box spun about its middle axis that keeps flipping over (the Dzhanibekov effect), and a precessing rod. Grab one to spin it yourself.' },
};
// ex::scalar_kind, in menu order.
const SCALARS = [[0, 'float'], [1, 'double'], [4, 'fixed 16.16'], [5, 'fixed 32.32'], [3, 'fixed 12.12'], [2, 'fixed 8.8']];

const PALETTE = [0x5b8def, 0xe8615a, 0xf2c14e, 0x5bc98c, 0xb77fe0, 0x4fc3d9];
const WOOD = [0xc89f6a, 0xb98a55, 0xd4ac78, 0xa97d4b];
const BALL = 0xff8a3d;
const ASLEEP = new THREE.Color(0x76767f);

const Module = await createPlayground();
document.getElementById('loading').remove();

// --- three.js ---

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
document.body.prepend(renderer.domElement);

const scene3 = new THREE.Scene();
scene3.background = new THREE.Color(0x16161e);
scene3.fog = new THREE.Fog(0x16161e, 40, 90);

const camera = new THREE.PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.1, 200);
camera.up.set(0, 0, 1);
const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.maxPolarAngle = Math.PI * 0.495;

scene3.add(new THREE.HemisphereLight(0xe8ecff, 0x3a3430, 2.2));
const sun = new THREE.DirectionalLight(0xfff6ea, 2.6);
sun.position.set(8, -6, 14);
sun.castShadow = true;
sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -14, right: 14, top: 14, bottom: -14, near: 1, far: 50 });
sun.shadow.bias = -0.0005;
scene3.add(sun);

window.addEventListener('resize', () => {
	camera.aspect = window.innerWidth / window.innerHeight;
	camera.updateProjectionMatrix();
	renderer.setSize(window.innerWidth, window.innerHeight);
});

// --- the world ---

let world = null;
let sceneName = 'tower';
let posKind = 0, rotKind = 0;
let bodies = [];          // per hop body: { group, meshes, color, fixed }
let initialCount = 0;     // bodies the scene built; thrown balls come after
const pickables = [];     // the meshes of moving bodies
const root = new THREE.Group();
scene3.add(root);

const lineGeom = new THREE.BufferGeometry();
lineGeom.setAttribute('position', new THREE.BufferAttribute(new Float32Array(6 * 64), 3));
lineGeom.setAttribute('color', new THREE.BufferAttribute(new Float32Array(6 * 64), 3));
const lines = new THREE.LineSegments(lineGeom, new THREE.LineBasicMaterial({ vertexColors: true }));
lines.frustumCulled = false;
scene3.add(lines);

function v(a, i = 0) { return new THREE.Vector3(a[i], a[i + 1], a[i + 2]); }

// A fixed slab (thin in z) whose top is at or below the ground is something to stand
// on: floors, the turntable, the trough's bottom. It is solid and takes shadows; walls
// and ceilings are see-through. `z` is the body's height: shapes are in its frame.
function isGround(s, z) {
	if (s.kind !== 'box') return false;
	const ext = [0, 1, 2].map(i => s.b[i] - s.a[i]);
	return ext[2] < 0.5 * Math.min(ext[0], ext[1]) && z + s.b[2] <= 0.05;
}

function meshFor(s, color, z) {
	let geom, at = new THREE.Vector3();
	if (s.kind === 'box') {
		geom = new THREE.BoxGeometry(s.b[0] - s.a[0], s.b[1] - s.a[1], s.b[2] - s.a[2]);
		at = v(s.a).add(v(s.b)).multiplyScalar(0.5);
	} else if (s.kind === 'sphere') {
		geom = new THREE.SphereGeometry(s.r, 24, 16);
		at = v(s.a);
	} else if (s.kind === 'capsule') {
		const dir = v(s.b);
		geom = new THREE.CapsuleGeometry(s.r, dir.length(), 8, 16);
		// CapsuleGeometry runs along y: turn it onto the capsule's direction.
		geom.applyQuaternion(new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize()));
		at = v(s.a).add(dir.multiplyScalar(0.5));
	} else if (s.kind === 'convex') {
		const pts = [];
		for (let i = 0; i < s.points.length; i += 3) pts.push(v(s.points, i));
		geom = new ConvexGeometry(pts);
	}
	if (s.fixed && !isGround(s, z)) {
		const mesh = new THREE.Mesh(geom, new THREE.MeshStandardMaterial({
			color: 0x8a8aa0, transparent: true, opacity: 0.08, depthWrite: false, side: THREE.DoubleSide }));
		mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geom),
			new THREE.LineBasicMaterial({ color: 0x8a8aa0, transparent: true, opacity: 0.35 })));
		mesh.position.copy(at);
		return mesh;
	}
	const mesh = new THREE.Mesh(geom, new THREE.MeshStandardMaterial({
		color: s.fixed ? 0x3a3a48 : color, roughness: s.fixed ? 0.95 : 0.55, metalness: 0.05 }));
	if (s.fixed) mesh.add(new THREE.LineSegments(new THREE.EdgesGeometry(geom), new THREE.LineBasicMaterial({ color: 0x5c5c70 })));
	mesh.position.copy(at);
	mesh.castShadow = !s.fixed;
	mesh.receiveShadow = true;
	return mesh;
}

// Meshes for the bodies from `from` on.
function addBodies(from) {
	const st = world.state();
	for (const s of world.shapes(from)) {
		let b = bodies[s.body];
		if (!b) {
			const color = s.body >= initialCount ? BALL
				: sceneName === 'tower' ? WOOD[s.body % WOOD.length] : PALETTE[s.body % PALETTE.length];
			b = bodies[s.body] = { group: new THREE.Group(), meshes: [], color: new THREE.Color(color), fixed: s.fixed };
			root.add(b.group);
		}
		const mesh = meshFor(s, b.color, st[s.body * 9 + 2]);
		mesh.userData.body = s.body;
		b.group.add(mesh);
		b.meshes.push(mesh);
		if (!s.fixed) pickables.push(mesh);
	}
}

function build() {
	release();
	world?.delete();
	world = new Module.Playground(Object.keys(SCENES).indexOf(sceneName), posKind, rotKind);
	for (const b of bodies) {
		if (!b) continue;
		root.remove(b.group);
		b.group.traverse(o => { o.geometry?.dispose(); o.material?.dispose(); });
	}
	bodies = [];
	pickables.length = 0;
	initialCount = world.count();
	addBodies(0);
	behind = 0;
	tickMs = 0;
	updateNote();
	for (const [name, el] of sceneButtons) el.classList.toggle('on', name === sceneName);
}

function aim() {
	const s = SCENES[sceneName];
	// On a narrow (portrait) screen, back off to keep the scene's width in view.
	const dist = s.dist * Math.max(1, Math.pow(1.2 / camera.aspect, 0.85));
	controls.target.set(0, 0, s.z);
	camera.position.set(dist * 0.72, -dist * 0.6, s.z + dist * 0.42);
	controls.update();
}

// --- the panel ---

const sceneButtons = new Map();
for (const name of Object.keys(SCENES)) {
	const el = document.createElement('button');
	el.textContent = name;
	el.onclick = () => { sceneName = name; build(); aim(); };
	document.getElementById('scenes').append(el);
	sceneButtons.set(name, el);
}

for (const id of ['pos', 'rot']) {
	const sel = document.getElementById(id);
	for (const [kind, label] of SCALARS)
		if (Module.built(kind)) sel.add(new Option(label, kind));
	sel.onchange = () => {
		posKind = +document.getElementById('pos').value;
		rotKind = +document.getElementById('rot').value;
		build();
	};
}

function updateNote() {
	const fixed = name => name.startsWith('fixed');
	const pos = SCALARS.find(([k]) => k === posKind)[1], rot = SCALARS.find(([k]) => k === rotKind)[1];
	let extra = '';
	if (posKind === 2) extra = ' Fixed 8.8 holds ±128 m to 1/256 m, and caps speeds near 6 m/s: watch where it gives out.';
	else if (fixed(pos) && fixed(rot)) extra = ' In fixed point every run is the same, bit for bit, on any machine.';
	document.getElementById('note').textContent = SCENES[sceneName].note + extra;
}

let paused = false, slow = false;
const pauseBtn = document.getElementById('pause'), slowBtn = document.getElementById('slow');
function setPaused(p) { paused = p; pauseBtn.classList.toggle('on', p); pauseBtn.textContent = p ? 'play' : 'pause'; }
function setSlow(s) { slow = s; slowBtn.classList.toggle('on', s); }
pauseBtn.onclick = () => setPaused(!paused);
slowBtn.onclick = () => setSlow(!slow);
document.getElementById('reset').onclick = () => build();
window.addEventListener('keydown', e => {
	if (e.target.tagName === 'SELECT') return;
	if (e.code === 'Space') { setPaused(!paused); e.preventDefault(); }
	else if (e.code === 'KeyR') build();
	else if (e.code === 'KeyS') setSlow(!slow);
	else if (/^Digit[1-6]$/.test(e.code)) { sceneName = Object.keys(SCENES)[+e.code.slice(5) - 1]; build(); aim(); }
});

// --- grabbing and throwing ---

const ray = new THREE.Raycaster();
const pointer = new THREE.Vector2();
const dragPlane = new THREE.Plane();
let holding = false;
let down = null; // where the pointer went down, to tell a click from a drag

function pick(e) {
	const r = renderer.domElement.getBoundingClientRect();
	pointer.set(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
	ray.setFromCamera(pointer, camera);
}

function release() {
	if (holding) world.release();
	holding = false;
	controls.enabled = true;
}

// Capture, so a press on a body is seen before OrbitControls starts orbiting.
renderer.domElement.addEventListener('pointerdown', e => {
	if (e.button !== 0) return;
	down = { x: e.clientX, y: e.clientY };
	pick(e);
	const hit = ray.intersectObjects(pickables, false)[0];
	if (!hit) return;
	if (!world.grab(hit.object.userData.body, hit.point.x, hit.point.y, hit.point.z)) return;
	holding = true;
	controls.enabled = false;
	// The hand moves in the plane through the grabbed point that faces the camera.
	dragPlane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()).negate(), hit.point);
	renderer.domElement.setPointerCapture(e.pointerId);
}, { capture: true });

renderer.domElement.addEventListener('pointermove', e => {
	if (!holding) return;
	pick(e);
	const p = ray.ray.intersectPlane(dragPlane, new THREE.Vector3());
	if (p) world.drag(p.x, p.y, Math.max(p.z, -2));
});

renderer.domElement.addEventListener('pointerup', e => {
	// A click throws, on a body or not: a grab that never moved did nothing.
	const click = down && Math.hypot(e.clientX - down.x, e.clientY - down.y) < 6;
	release();
	if (click && e.button === 0) {
		pick(e);
		// From just ahead of the camera; in the closed bounce room, from inside it.
		const d = ray.ray.direction;
		const ahead = sceneName === 'bounce' ? Math.max(1.5, camera.position.distanceTo(controls.target) - 2.5) : 1.5;
		const o = camera.position.clone().addScaledVector(d, ahead);
		const index = world.throwBall(o.x, o.y, o.z, d.x, d.y, d.z, THROW_SPEED);
		if (!bodies[index]) addBodies(index);
	}
	down = null;
});

renderer.domElement.addEventListener('pointercancel', () => { release(); down = null; });

// --- the loop ---

let behind = 0, last = performance.now(), tickMs = 0;
const stats = document.getElementById('stats');
let statsAt = 0;

function frame(now) {
	const wall = Math.min((now - last) / 1000, 0.1);
	last = now;
	if (!paused) {
		behind += slow ? wall / 5 : wall;
		let n = 0;
		while (behind >= DT && n < 4) { behind -= DT; n++; }
		if (n === 4) behind = 0; // too slow for real time: fall behind rather than spiral
		if (n) {
			const t0 = performance.now();
			world.step(n);
			tickMs = 0.9 * tickMs + 0.1 * (performance.now() - t0) / n;
		}
	}

	const st = world.state();
	let moving = 0, awake = 0;
	for (let i = 0; i < bodies.length; i++) {
		const b = bodies[i];
		if (!b) continue;
		const o = i * 9;
		b.group.position.set(st[o], st[o + 1], st[o + 2]);
		b.group.quaternion.set(st[o + 3], st[o + 4], st[o + 5], st[o + 6]);
		if (b.fixed) continue;
		b.group.visible = st[o + 2] > FALLEN_Z;
		if (!b.group.visible) continue;
		moving++;
		const isAwake = st[o + 8] > 0;
		if (isAwake) awake++;
		for (const m of b.meshes) m.material.color.copy(b.color).lerp(ASLEEP, isAwake ? 0 : 0.3);
	}

	const ln = world.lines();
	const pos = lineGeom.attributes.position.array, col = lineGeom.attributes.color.array;
	const count = Math.min(ln.length / 7, 64);
	for (let i = 0; i < count; i++) {
		pos.set(ln.subarray(i * 7, i * 7 + 6), i * 6);
		const c = holding && i === count - 1 ? [1, 1, 1] : ln[i * 7 + 6] ? [1, 0.82, 0.35] : [0.7, 0.7, 0.75];
		col.set([...c, ...c], i * 6);
	}
	lineGeom.setDrawRange(0, count * 2);
	lineGeom.attributes.position.needsUpdate = lineGeom.attributes.color.needsUpdate = true;

	controls.update();
	renderer.render(scene3, camera);

	if (now - statsAt > 250) {
		statsAt = now;
		stats.textContent = `${moving} bodies, ${awake} awake   ${world.time().toFixed(1)} s\n` +
			`hop: ${tickMs.toFixed(2)} ms a tick (${(DT * 1000).toFixed(1)} ms of time)`;
	}
	requestAnimationFrame(frame);
}

build();
aim();
requestAnimationFrame(frame);
