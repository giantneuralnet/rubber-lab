'use strict';

const { World, Vec2, Box, Circle, MouseJoint, WorldManifold } = planck;
const canvas = document.querySelector('#world');
const ctx = canvas.getContext('2d', { alpha: true });
const arena = document.querySelector('#arena');
const resetButton = document.querySelector('#reset');
const frictionSlider = document.querySelector('#friction');
const frictionValue = document.querySelector('#friction-value');
const gravitySlider = document.querySelector('#gravity');
const gravityValue = document.querySelector('#gravity-value');
const toolButtons = Array.from(document.querySelectorAll('[data-tool][aria-pressed]'));

const STEP = 1 / 60;
const RUBBER_COUNT = 216;
const RUBBER_RADIUS = .42;
const WEIGHT_RADIUS = 1.19;
const RUBBER_STIFFNESS = 125;
const POISSON_RATIO = .48;
const MAX_STRETCH = .5 * POISSON_RATIO;
const DRAG_THRESHOLD = 7;
const world = new World({ gravity: Vec2(0, gravitySlider.valueAsNumber), allowSleep: false });
const bodies = [];
const manifold = new WorldManifold();
const shades = [[88, 62, 179], [105, 75, 199], [111, 82, 209], [119, 88, 211], [99, 74, 188]];
const highlight = [255, 255, 255];
const clamp = (n, low, high) => Math.max(low, Math.min(high, n));

let width, height, scale, pixelRatio, wall;
let tool = 'select';
let selected = null;
let joint = null;
let pointer = null;
let gesture = null;
let keyboard = false;
let seed;
let rubberFriction = frictionSlider.valueAsNumber;

function random() {
  seed = (1664525 * seed + 1013904223) >>> 0;
  return seed / 4294967296;
}

function addBody(kind, x, y, radius = kind === 'weight' ? WEIGHT_RADIUS : RUBBER_RADIUS) {
  const rigid = kind === 'weight';
  const entry = {
    kind, radius,
    color: shades[Math.floor(random() * shades.length)],
    current: new Float64Array(3),
    target: new Float64Array(3)
  };
  entry.body = world.createDynamicBody({
    position: Vec2(x, y),
    linearDamping: rigid ? .12 : .24,
    angularDamping: rigid ? .22 : .48,
    bullet: rigid,
    userData: entry
  });
  entry.body.createFixture(Circle(radius), {
    density: rigid ? .6 : .16,
    restitution: rigid ? .10 : .12,
    friction: rigid ? .94 : rubberFriction
  });
  bodies.push(entry);
  return entry;
}

function rebuildBounds(w, h) {
  if (wall) world.destroyBody(wall);
  wall = world.createBody();
  const edge = .55;
  const fixture = { friction: 1.35, restitution: .08 };
  wall.createFixture(Box(w / 2 + edge, edge, Vec2(w / 2, h + edge)), fixture);
  wall.createFixture(Box(w / 2 + edge, edge, Vec2(w / 2, -edge)), fixture);
  wall.createFixture(Box(edge, h / 2 + edge, Vec2(-edge, h / 2)), fixture);
  wall.createFixture(Box(edge, h / 2 + edge, Vec2(w + edge, h / 2)), fixture);
}

function resize() {
  const oldWidth = width / scale;
  const oldHeight = height / scale;
  width = arena.clientWidth;
  height = arena.clientHeight;
  if (!width || !height) return;
  pixelRatio = Math.min(devicePixelRatio || 1, 2);
  const circleArea = RUBBER_COUNT * Math.PI * RUBBER_RADIUS ** 2;
  scale = Math.min(Math.sqrt(width * height * .405 / circleArea), width / 8, height / 8);
  canvas.width = Math.round(width * pixelRatio);
  canvas.height = Math.round(height * pixelRatio);
  const w = width / scale;
  const h = height / scale;
  stopDrag();
  rebuildBounds(w, h);

  if (oldWidth) {
    pointer = null;
    for (const { body, radius } of bodies) {
      const p = body.getPosition();
      const x = clamp(p.x * w / oldWidth, radius, w - radius);
      const y = clamp(p.y + h - oldHeight, radius, h - radius);
      body.setPosition(Vec2(x, y));
    }
    return;
  }
  seedBed(w, h);
}

function seedBed(w, h) {
  seed = 4317;
  const columns = Math.max(3, Math.floor(w / .94));
  const cell = w / columns;
  for (let i = 0; i < RUBBER_COUNT; i++) {
    const row = Math.floor(i / columns);
    const col = i % columns;
    const radius = .36 + random() * .115;
    const x = (col + .5) * cell + (random() - .5) * .08;
    const y = h - .51 - row * .975 - random() * .06;
    addBody('rubber', x, y, radius);
  }
  for (let i = 0; i < 135; i++) step();
  addBody('weight', w * .55, Math.max(WEIGHT_RADIUS + .05, h * .16));
}

function recordContact(entry, point, nx, ny, normal, tangent) {
  if (entry?.kind !== 'rubber') return;
  const p = entry.body.getPosition();
  const dx = point.x - p.x;
  const dy = point.y - p.y;
  const distance = Math.hypot(dx, dy);
  const x = distance > .001 ? dx / distance : nx;
  const y = distance > .001 ? dy / distance : ny;
  const shear = tangent * -.5;
  const t = entry.target;
  t[0] += normal * x * x - 2 * shear * x * y;
  t[1] += normal * x * y + shear * (x * x - y * y);
  t[2] += normal * y * y + 2 * shear * x * y;
}

world.on('post-solve', (contact, impulse) => {
  const info = contact.getWorldManifold(manifold);
  if (!info) return;
  const a = contact.getFixtureA().getBody().getUserData();
  const b = contact.getFixtureB().getBody().getUserData();
  const n = info.normal;
  const normalImpulses = impulse.normalImpulses;
  const tangentImpulses = impulse.tangentImpulses;
  for (let i = 0; i < info.pointCount; i++) {
    // Impulse divided by the fixed step estimates average contact force in newtons.
    const normal = normalImpulses[i] / STEP;
    const tangent = tangentImpulses[i] / STEP;
    if (!(normal > 0)) continue;
    recordContact(a, info.points[i], n.x, n.y, normal, tangent);
    recordContact(b, info.points[i], -n.x, -n.y, normal, tangent);
  }
});

function step() {
  for (const entry of bodies) entry.target.fill(0);
  world.step(STEP, 10, 4);
  for (const entry of bodies) {
    if (entry.kind === 'weight') continue;
    for (let i = 0; i < entry.current.length; i++) {
      entry.current[i] += (entry.target[i] - entry.current[i]) * .26;
    }
  }
}

function litColor(base, amount) {
  return 'rgb(' + base.map((channel, i) => Math.round(channel + (highlight[i] - channel) * amount)).join(',') + ')';
}

function rubberFill(entry, x, y, radius) {
  const [xx, xy, yy] = entry.current;
  // The principal axis is the direction with the strongest compressive load.
  const anisotropy = Math.hypot(xx - yy, 2 * xy);
  const force = (xx + yy + anisotropy) / 2;
  const angle = .5 * Math.atan2(2 * xy, xx - yy) + Math.PI / 2;
  const nx = Math.cos(angle);
  const ny = Math.sin(angle);
  const stretch = clamp(force / (force + RUBBER_STIFFNESS) * POISSON_RATIO, 0, MAX_STRETCH);
  const intensity = stretch / MAX_STRETCH;
  // Stretch widens the center and sets its color on a shared purple-to-white scale.
  const band = .025 + stretch * .57;
  const edge = litColor(entry.color, 0);
  if (intensity === 0) return edge;
  const shoulder = litColor(entry.color, .82 * intensity);
  const gradient = ctx.createLinearGradient(x - nx * radius, y - ny * radius, x + nx * radius, y + ny * radius);
  gradient.addColorStop(0, edge);
  gradient.addColorStop(.50 - band, shoulder);
  gradient.addColorStop(.50, litColor(entry.color, intensity));
  gradient.addColorStop(.50 + band, shoulder);
  gradient.addColorStop(1, edge);
  return gradient;
}

function disk(x, y, radius) {
  ctx.beginPath();
  ctx.arc(x, y, radius, 0, 2 * Math.PI);
}

function drawRubber(entry) {
  const p = entry.body.getPosition();
  const x = p.x * scale;
  const y = p.y * scale;
  const radius = entry.radius * scale;
  disk(x, y, radius - .35);
  ctx.fillStyle = rubberFill(entry, x, y, radius);
  ctx.fill();
  ctx.strokeStyle = '#bfaff34a';
  ctx.lineWidth = .85;
  ctx.stroke();
}

function drawWeight(entry) {
  const p = entry.body.getPosition();
  const x = p.x * scale;
  const y = p.y * scale;
  const r = entry.radius * scale;
  disk(x, y, r - .6);
  const fill = ctx.createLinearGradient(x - r * .5, y - r, x + r * .5, y + r);
  fill.addColorStop(0, '#ffcc91');
  fill.addColorStop(.45, '#fa9b62');
  fill.addColorStop(1, '#d9653f');
  ctx.fillStyle = fill;
  ctx.fill();
  ctx.strokeStyle = '#773a3e';
  ctx.lineWidth = 1.3;
  ctx.stroke();
  disk(x, y, r * .74);
  ctx.strokeStyle = '#873c3b95';
  ctx.lineWidth = 1;
  ctx.stroke();
  disk(x, y, r * .29);
  ctx.fillStyle = '#973c37';
  ctx.fill();
  disk(x, y, r * .18);
  ctx.fillStyle = '#ffd19d';
  ctx.fill();
  const a = entry.body.getAngle();
  ctx.fillStyle = '#6b3034';
  for (let i = 0; i < 4; i++) {
    const theta = a + i * Math.PI / 2;
    disk(x + Math.cos(theta) * r * .53, y + Math.sin(theta) * r * .53, Math.max(1.3, r * .04));
    ctx.fill();
  }
  if (entry === selected) {
    disk(x, y, r + 4);
    ctx.strokeStyle = '#fff9f0';
    ctx.lineWidth = 4;
    ctx.stroke();
    ctx.strokeStyle = '#51378e';
    ctx.lineWidth = 1.6;
    ctx.stroke();
  }
}

function draw() {
  ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  ctx.clearRect(0, 0, width, height);
  for (const entry of bodies) if (entry.kind === 'rubber') drawRubber(entry);
  for (const entry of bodies) if (entry.kind === 'weight') drawWeight(entry);
  if (pointer && !gesture && tool !== 'select' && !bodyAt(pointer)) {
    const radius = tool === 'weight' ? WEIGHT_RADIUS : RUBBER_RADIUS;
    const canPlace = placementAllowed(pointer, radius);
    disk(pointer.x * scale, pointer.y * scale, radius * scale);
    ctx.fillStyle = canPlace ? (tool === 'weight' ? '#e9784840' : '#6650ba38') : '#60537425';
    ctx.strokeStyle = canPlace ? (tool === 'weight' ? '#ffad84' : '#baa7ff') : '#9386a7';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([4, 4]);
    ctx.fill();
    ctx.stroke();
    ctx.setLineDash([]);
  }
}

function changeTool(next) {
  stopDrag();
  tool = next;
  keyboard = false;
  arena.dataset.tool = tool;
  arena.dataset.grab = 'false';
  for (const button of toolButtons) button.setAttribute('aria-pressed', String(button.dataset.tool === tool));
}

function placementAllowed(p, radius) {
  if (p.x < radius || p.y < radius || p.x + radius > width / scale || p.y + radius > height / scale) return false;
  return !bodies.some(entry => {
    const pos = entry.body.getPosition();
    return Math.hypot(p.x - pos.x, p.y - pos.y) < radius + entry.radius;
  });
}

function placeAt(p) {
  const radius = tool === 'weight' ? WEIGHT_RADIUS : RUBBER_RADIUS;
  if (!placementAllowed(p, radius)) return;
  const entry = addBody(tool, p.x, p.y, radius);
  if (tool === 'weight') selected = entry;
}

function bodyAt(p) {
  for (let i = bodies.length - 1; i >= 0; i--) {
    const entry = bodies[i];
    const pos = entry.body.getPosition();
    if (Math.hypot(p.x - pos.x, p.y - pos.y) <= entry.radius) return entry;
  }
}

function position(event) {
  const bounds = canvas.getBoundingClientRect();
  return Vec2((event.clientX - bounds.left) / scale, (event.clientY - bounds.top) / scale);
}

function stopDrag() {
  if (joint) world.destroyJoint(joint);
  joint = null;
  gesture = null;
  arena.dataset.drag = 'false';
}

function removeBody(entry) {
  world.destroyBody(entry.body);
  bodies.splice(bodies.indexOf(entry), 1);
  if (entry === selected) selected = null;
}

function removeSelected() {
  if (!selected) return;
  stopDrag();
  removeBody(selected);
}

function startDrag() {
  const { body, kind } = gesture.entry;
  const forcePerMass = kind === 'rubber' ? 180 : 95;
  joint = world.createJoint(new MouseJoint({
    maxForce: body.getMass() * forcePerMass, frequencyHz: 4, dampingRatio: .75
  }, wall, body, gesture.start));
  arena.dataset.drag = 'true';
}

function exceededTapDistance(point) {
  return Math.hypot(point.x - gesture.start.x, point.y - gesture.start.y) * scale >= DRAG_THRESHOLD;
}

canvas.addEventListener('pointerdown', event => {
  if (event.button !== 0 || gesture) return;
  keyboard = false;
  pointer = position(event);
  const entry = bodyAt(pointer);
  if (!entry && tool !== 'select') {
    placeAt(pointer);
    return;
  }
  selected = entry?.kind === 'weight' ? entry : null;
  if (!entry) return;
  gesture = { id: event.pointerId, entry, start: pointer };
  canvas.setPointerCapture(event.pointerId);
  if (entry.kind === 'weight') startDrag();
});

canvas.addEventListener('pointermove', event => {
  if (gesture && event.pointerId !== gesture.id) return;
  keyboard = false;
  pointer = position(event);
  if (gesture && !joint && exceededTapDistance(pointer)) startDrag();
  if (joint) joint.setTarget(pointer);
  arena.dataset.grab = String(!!bodyAt(pointer));
});
canvas.addEventListener('pointerleave', () => {
  pointer = null;
  arena.dataset.grab = 'false';
});
for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
  canvas.addEventListener(type, event => {
    if (gesture && event.pointerId !== gesture.id) return;
    if (gesture) {
      const { entry } = gesture;
      const tapped = type === 'pointerup' && !joint && !exceededTapDistance(position(event));
      stopDrag();
      if (tapped && entry.kind === 'rubber') removeBody(entry);
    }
    if (event.pointerType !== 'mouse') {
      pointer = null;
      arena.dataset.grab = 'false';
    }
  });
}
canvas.addEventListener('blur', () => {
  if (keyboard) pointer = null;
  keyboard = false;
});
canvas.addEventListener('keydown', event => {
  const directions = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, -1], ArrowDown: [0, 1] };
  if (tool === 'select') {
    if (event.key !== 'Enter') return;
    const weights = bodies.filter(entry => entry.kind === 'weight');
    if (weights.length) selected = weights[(weights.indexOf(selected) + 1) % weights.length];
    return;
  }
  if (!(event.key in directions) && event.key !== 'Enter') return;
  event.preventDefault();
  const r = tool === 'weight' ? WEIGHT_RADIUS : RUBBER_RADIUS;
  if (!keyboard || !pointer) pointer = Vec2(width / scale / 2, Math.max(r, height / scale * .26));
  keyboard = true;
  if (event.key === 'Enter') {
    placeAt(pointer);
    return;
  }
  const [dx, dy] = directions[event.key];
  pointer.x = clamp(pointer.x + dx * .22, r, width / scale - r);
  pointer.y = clamp(pointer.y + dy * .22, r, height / scale - r);
});

function setRubberFriction() {
  rubberFriction = frictionSlider.valueAsNumber;
  frictionValue.value = rubberFriction.toFixed(1);
  for (const entry of bodies) {
    if (entry.kind === 'rubber') entry.body.getFixtureList().setFriction(rubberFriction);
  }
  for (let contact = world.getContactList(); contact; contact = contact.getNext()) {
    contact.resetFriction();
  }
}

function setGravity() {
  const gravity = gravitySlider.valueAsNumber;
  world.setGravity(Vec2(0, gravity));
  gravityValue.value = gravity.toFixed(1);
}

function resetSimulation() {
  changeTool('select');
  pointer = null;
  selected = null;
  for (const entry of bodies) world.destroyBody(entry.body);
  bodies.length = 0;
  frictionSlider.value = frictionSlider.defaultValue;
  gravitySlider.value = gravitySlider.defaultValue;
  setRubberFriction();
  setGravity();
  seedBed(width / scale, height / scale);
}

frictionSlider.addEventListener('input', setRubberFriction);
gravitySlider.addEventListener('input', setGravity);
for (const button of toolButtons) button.addEventListener('click', () => changeTool(button.dataset.tool));
resetButton.addEventListener('click', resetSimulation);
window.addEventListener('keydown', event => {
  if (event.altKey || event.ctrlKey || event.metaKey || event.repeat) return;
  const shortcuts = { 1: 'select', 2: 'weight', 3: 'rubber' };
  if (shortcuts[event.key]) changeTool(shortcuts[event.key]);
  if (event.key === 'Escape') {
    selected = null;
    changeTool('select');
  }
  if ((event.key === 'Delete' || event.key === 'Backspace') && selected) {
    event.preventDefault();
    removeSelected();
  }
});

resize();
new ResizeObserver(() => {
  if (arena.clientWidth !== width || arena.clientHeight !== height) resize();
}).observe(arena);

let lastTime = performance.now();
let accumulated = 0;
function animate(now) {
  accumulated += Math.min(.065, (now - lastTime) / 1000);
  lastTime = now;
  while (accumulated >= STEP) {
    step();
    accumulated -= STEP;
  }
  draw();
  requestAnimationFrame(animate);
}
requestAnimationFrame(animate);
