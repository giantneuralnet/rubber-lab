'use strict';

const canvas = document.querySelector('canvas');
const ctx = canvas.getContext('2d', { alpha: false });
const LOOP_DURATION = 3600;
const MAX_SQUASH = .18;
const BACKGROUND = '#100d19';
const RUBBER = [111, 82, 209];

let width, height, pixelRatio, start;

function resize() {
  width = canvas.clientWidth;
  height = canvas.clientHeight;
  pixelRatio = Math.min(devicePixelRatio || 1, 2);
  canvas.width = Math.round(width * pixelRatio);
  canvas.height = Math.round(height * pixelRatio);
}

function litColor(intensity) {
  return 'rgb(' + RUBBER.map(channel => Math.round(channel + (255 - channel) * intensity)).join(',') + ')';
}

function draw(elapsed) {
  const phase = Math.sin(2 * Math.PI * (elapsed % LOOP_DURATION) / LOOP_DURATION);
  const intensity = Math.abs(phase);
  const radius = Math.min(width, height) * .26;
  const x = width / 2;
  const y = height / 2;
  // Reciprocal scaling keeps the area constant as the ellipse changes axes.
  const stretch = Math.exp(MAX_SQUASH * phase);
  const rx = radius * stretch;
  const ry = radius / stretch;

  ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  ctx.fillStyle = BACKGROUND;
  ctx.fillRect(0, 0, width, height);

  // The gradient runs along the long axis. The center band follows the squash axis.
  const gradient = phase >= 0
    ? ctx.createLinearGradient(x - rx, y, x + rx, y)
    : ctx.createLinearGradient(x, y - ry, x, y + ry);
  const band = .025 + .137 * intensity;
  const edge = litColor(0);
  const shoulder = litColor(.82 * intensity);
  gradient.addColorStop(0, edge);
  gradient.addColorStop(.5 - band, shoulder);
  gradient.addColorStop(.5, litColor(intensity));
  gradient.addColorStop(.5 + band, shoulder);
  gradient.addColorStop(1, edge);
  ctx.fillStyle = gradient;
  ctx.beginPath();
  ctx.ellipse(x, y, rx, ry, 0, 0, 2 * Math.PI);
  ctx.fill();
}

function animate(now) {
  start ??= now;
  draw(now - start);
  requestAnimationFrame(animate);
}

resize();
new ResizeObserver(resize).observe(canvas);
requestAnimationFrame(animate);
