// filepath: src/operator_gui/operator_gui/static/scene.js
// The 3D view: a camera for everything drawn with it, the obstacles as cubes (WebGL 2), and the drone.
'use strict';

/** Height as a colour: red lowest, purple highest (operator, 2026-12-27). */
const RAINBOW = ['#e5383b', '#f58220', '#f5d327', '#3fb950', '#22b8cf', '#3b6fe0', '#a040e0'];
const rgbOf = (hex) => [1, 3, 5].map((i) => parseInt(hex.slice(i, i + 2), 16));
function rainbow(share) {
  const s = Math.min(1, Math.max(0, share)) * (RAINBOW.length - 1), i = Math.min(RAINBOW.length - 2, Math.floor(s)), a = rgbOf(RAINBOW[i]), b = rgbOf(RAINBOW[i + 1]);
  return a.map((v, n) => v + (s - i) * (b[n] - v));
}

const RAMP = 128;                       // steps of the colours in the 3D view
const LENS = 0.7, NEAR_M = 0.1;         // opening angle in rad, nearest distance

/** Turned by view.az, tilted by view.el, with view.k pixels per metre at the point (view.x, view.y, view.z). */
function camera(view, w, h) {
  const f = h / 2 / Math.tan(LENS / 2), dist = f / view.k;
  const sa = Math.sin(view.az), ca = Math.cos(view.az), se = Math.sin(view.el), ce = Math.cos(view.el);
  const right = [ca, -sa, 0], up = [sa * se, ca * se, ce], ahead = [sa * ce, ca * ce, -se];
  const eye = [view.x - ahead[0] * dist, view.y - ahead[1] * dist, view.z - ahead[2] * dist];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const local = (p) => { const q = [p[0] - eye[0], p[1] - eye[1], p[2] - eye[2]]; return [dot(q, right), dot(q, up), dot(q, ahead)]; };
  const flat = (q) => [w / 2 + (q[0] / q[2]) * f, h / 2 - (q[1] / q[2]) * f];
  return {
    f, w, h, eye, right, up, ahead, dist,
    /** [x, y] on the canvas, or null for what is behind the camera. */
    at(p) { const q = local(p); return q[2] > NEAR_M ? flat(q) : null; },
    depth: (p) => local(p)[2],
    /** Both ends of a line, cut where it passes the camera; null when all of it is behind. */
    line(a, b) {
      let p = local(a), q = local(b);
      if (p[2] <= NEAR_M && q[2] <= NEAR_M) return null;
      const cut = (from, to) => { const s = (NEAR_M * 1.01 - from[2]) / (to[2] - from[2]); return from.map((v, i) => v + s * (to[i] - v)); };
      if (p[2] <= NEAR_M) p = cut(p, q);
      if (q[2] <= NEAR_M) q = cut(q, p);
      return [flat(p), flat(q)];
    },
    /** Where the pixel's line of sight passes the height z: [x, y], or null. */
    ground(px, py, z) {
      const u = (px - w / 2) / f, v = (h / 2 - py) / f, d = ahead.map((a, i) => a + u * right[i] + v * up[i]), s = (z - eye[2]) / d[2];
      return s > 0 && Number.isFinite(s) ? [eye[0] + s * d[0], eye[1] + s * d[1]] : null;
    },
  };
}

/** The visible faces of a volume {nx, ny, nz, bits}: [i, j, k, side] each. Side 6 is a top with a cell above it and side 7
 *  a bottom with a cell below it, drawn only where the view is cut off right there. */
function facesOf({ nx, ny, nz, bits }) {
  const faces = [], filled = (i, j, k) => {
    if (i < 0 || j < 0 || k < 0 || i >= nx || j >= ny || k >= nz) return 0;
    const n = (k * ny + j) * nx + i;
    return (bits[n >> 3] >> (7 - (n & 7))) & 1;
  };
  for (let b = 0; b < bits.length; b++) {
    if (!bits[b]) continue;
    for (let n = b * 8; n < b * 8 + 8; n++) {
      if (!((bits[b] >> (7 - (n & 7))) & 1)) continue;
      const i = n % nx, j = ((n / nx) | 0) % ny, k = (n / nx / ny) | 0;
      if (!filled(i + 1, j, k)) faces.push(i, j, k, 0);
      if (!filled(i - 1, j, k)) faces.push(i, j, k, 1);
      if (!filled(i, j + 1, k)) faces.push(i, j, k, 2);
      if (!filled(i, j - 1, k)) faces.push(i, j, k, 3);
      faces.push(i, j, k, filled(i, j, k + 1) ? 6 : 4);
      faces.push(i, j, k, filled(i, j, k - 1) ? 7 : 5);
    }
  }
  return Uint16Array.from(faces);
}

const CAMERA_GLSL = `#version 300 es
precision highp float;
uniform vec3 eye, right, up, ahead;
uniform vec4 lens;
vec4 seen(vec3 p) { vec3 q = p - eye; float d = dot(q, ahead); return vec4(dot(q, right) * lens.x, dot(q, up) * lens.y, d * lens.z + lens.w, d); }`;

const CUBES = [`${CAMERA_GLSL}
layout(location = 0) in uvec4 face;
uniform vec3 origin, surface, ramp[${RAMP}];
uniform float res, low, high, floorZ;
uniform int top, bottom;
out vec3 colour;
out vec2 uv;
void main() {
  int side = int(face.w), k = int(face.z);
  bool covered = side > 5;
  if (covered) side -= 2;
  uv = vec2(gl_VertexID & 1, gl_VertexID >> 1);
  vec3 corner = side < 2 ? vec3(1 - side, uv) : side < 4 ? vec3(uv.x, 3 - side, uv.y) : vec3(uv, 5 - side);
  gl_Position = seen(origin + (vec3(face.xyz) + corner) * res);
  if (k > top || k < bottom || (covered && k != (side == 4 ? top : bottom))) gl_Position = vec4(0, 0, 2, 1);
  float z = origin.z + (float(k) + 0.5) * res;
  float s = clamp((z - low) / (high - low), 0.0, 1.0) * float(ramp.length() - 1);
  int i = min(int(s), ramp.length() - 2);
  colour = mix(ramp[i], ramp[i + 1], s - float(i));
  if (z < floorZ + 0.3) colour = mix(surface, colour, 0.3);     // the floor stays in the background
  colour *= side == 4 ? 1.0 : side == 5 ? 0.62 : side < 2 ? 0.9 : 0.78;
}`, `#version 300 es
precision highp float;
in vec3 colour;
in vec2 uv;
out vec4 pixel;
void main() {
  vec2 size = fwidth(uv), edge = min(uv, 1.0 - uv) / size;
  float line = (1.0 - min(min(edge.x, edge.y), 1.0)) * smoothstep(0.2, 0.05, max(size.x, size.y));
  pixel = vec4(colour * (1.0 - 0.22 * line), 1);
}`];

const FLOOR = [`${CAMERA_GLSL}
uniform vec4 area;
uniform float floorZ;
out vec2 place;
void main() { place = mix(area.xy, area.zw, vec2(gl_VertexID & 1, gl_VertexID >> 1)); gl_Position = seen(vec3(place, floorZ)); }`, `#version 300 es
precision highp float;
in vec2 place;
uniform vec3 line;
out vec4 pixel;
float lines(float every) {      // each direction fades where its own lines would run together
  vec2 at = place / every, size = fwidth(at), on = 1.0 - min(abs(fract(at - 0.5) - 0.5) / size, 1.0), a = on * smoothstep(0.35, 0.1, size);
  return max(a.x, a.y);
}
void main() { pixel = vec4(line, 1) * max(lines(1.0), lines(5.0)); }       // far away the lines every 5 m are left
`];

class Scene {
  /** gl is null on a device without WebGL 2. */
  constructor(canvas) {
    this.canvas = canvas;
    this.gl = canvas.getContext('webgl2', { antialias: true });
    if (!this.gl) return;
    canvas.addEventListener('webglcontextlost', (e) => e.preventDefault());
    canvas.addEventListener('webglcontextrestored', () => { this.prepare(); draw(); });
    this.prepare();
  }

  prepare() {
    const gl = this.gl;
    const program = (sources) => {
      const p = gl.createProgram(), names = {};
      sources.forEach((source, i) => {
        const shader = gl.createShader(i ? gl.FRAGMENT_SHADER : gl.VERTEX_SHADER);
        gl.shaderSource(shader, source);
        gl.compileShader(shader);
        gl.attachShader(p, shader);
      });
      gl.linkProgram(p);
      if (!gl.getProgramParameter(p, gl.LINK_STATUS)) throw new Error(gl.getProgramInfoLog(p) || 'shader');
      for (let i = 0; i < gl.getProgramParameter(p, gl.ACTIVE_UNIFORMS); i++) { const { name } = gl.getActiveUniform(p, i); names[name] = gl.getUniformLocation(p, name); }
      return { p, names };
    };
    this.cubes = program(CUBES);
    this.floor = program(FLOOR);
    this.volume = null;
    this.buffer = gl.createBuffer();
    this.arrays = gl.createVertexArray();
    gl.bindVertexArray(this.arrays);
    gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
    gl.enableVertexAttribArray(0);
    gl.vertexAttribIPointer(0, 4, gl.UNSIGNED_SHORT, 0, 0);
    gl.vertexAttribDivisor(0, 1);
    this.empty = gl.createVertexArray();
  }

  /** volume or null; cut: nothing above it; scale: {low, high, at(z)}, the colours of the heights; area: the floor [x0, y0, x1, y1]; css: colours.
   *  Seen from below the floor, the cells of the floor are left out: they would hide everything. */
  draw(cam, volume, { cut, scale, floorZ, area, css }) {
    const gl = this.gl, dpr = window.devicePixelRatio || 1, w = Math.round(cam.w * dpr), h = Math.round(cam.h * dpr);
    if (this.canvas.width !== w || this.canvas.height !== h) { this.canvas.width = w; this.canvas.height = h; }
    gl.viewport(0, 0, w, h);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    const last = cam.dist * 4 + 60, colour = (hex) => rgbOf(hex).map((v) => v / 255);
    const use = ({ p, names }) => {
      gl.useProgram(p);
      for (const name of ['eye', 'right', 'up', 'ahead']) gl.uniform3fv(names[name], cam[name]);
      gl.uniform4f(names.lens, cam.f / (cam.w / 2), cam.f / (cam.h / 2), (last + NEAR_M) / (last - NEAR_M), (-2 * last * NEAR_M) / (last - NEAR_M));
      gl.uniform1f(names.floorZ, floorZ);
      return names;
    };
    if (volume) {
      gl.enable(gl.DEPTH_TEST);
      gl.disable(gl.BLEND);
      const names = use(this.cubes);
      gl.bindVertexArray(this.arrays);
      if (this.volume !== volume) {
        this.volume = volume;
        gl.bindBuffer(gl.ARRAY_BUFFER, this.buffer);
        gl.bufferData(gl.ARRAY_BUFFER, volume.faces, gl.STATIC_DRAW);
      }
      gl.uniform3f(names.origin, volume.x0, volume.y0, volume.z0);
      gl.uniform3fv(names.surface, colour(css.surface));
      gl.uniform3fv(names['ramp[0]'], Array.from({ length: RAMP }, (_, i) => scale.at(scale.low + (i / (RAMP - 1)) * (scale.high - scale.low))).flat().map((v) => v / 255));
      gl.uniform1f(names.res, volume.res);
      gl.uniform1f(names.low, scale.low);
      gl.uniform1f(names.high, scale.high);
      gl.uniform1i(names.top, Math.min(volume.nz, Math.floor((cut - volume.z0) / volume.res - 0.5)));      // cells with their middle below it
      gl.uniform1i(names.bottom, cam.eye[2] < floorZ ? Math.max(0, Math.ceil((floorZ + 0.3 - volume.z0) / volume.res - 0.5)) : 0);
      gl.drawArraysInstanced(gl.TRIANGLE_STRIP, 0, 4, volume.faces.length / 4);
    }
    gl.enable(gl.DEPTH_TEST);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.ONE, gl.ONE_MINUS_SRC_ALPHA);
    const names = use(this.floor);
    gl.bindVertexArray(this.empty);
    gl.uniform4f(names.area, ...area);
    gl.uniform3fv(names.line, colour(css.axis));
    gl.drawArrays(gl.TRIANGLE_STRIP, 0, 4);
  }
}

/** The drone, after a photo of 2026-12-27: Holybro X500 V2 with 10 inch propellers, LiDAR on top, front camera and battery
 *  below. Metres from its position: x ahead, y left, z up; it stands on the floor 0.25 m below. Convex solids
 *  {layer: 0 under the frame, 1 frame, 2 above it; colour; spins: true, false, or undefined for both; middle; faces: [{points, normal}]}. */
const DRONE_M = 0.61;                   // from propeller tip to propeller tip, across
const DRONE = (() => {
  const solids = [], sub = (a, b) => a.map((v, i) => v - b[i]), cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2], unit = (a) => a.map((v) => v / Math.hypot(...a)), mean = (points) => [0, 1, 2].map((i) => points.reduce((sum, p) => sum + p[i], 0) / points.length);
  const solid = (layer, colour, faces, spins) => {
    const middle = mean(faces.flat());
    solids.push({ layer, colour, spins, middle, faces: faces.map((points) => {
      const n = unit(cross(sub(points[1], points[0]), sub(points[2], points[0])));
      return { points, normal: dot(n, sub(mean(points), middle)) < 0 ? n.map((v) => -v) : n };
    }) });
  };
  /** A beam from a to b, not upright; also every box. */
  const bar = (layer, colour, a, b, wide, high, spins) => {
    const along = sub(b, a), side = unit(cross(along, [0, 0, 1])).map((v) => (v * wide) / 2), up = unit(cross(side, along)).map((v) => (v * high) / 2);
    const [p, q] = [a, b].map((end) => [[1, 1], [1, -1], [-1, -1], [-1, 1]].map(([s, u]) => end.map((v, i) => v + s * side[i] + u * up[i])));
    solid(layer, colour, [p, q, ...p.map((_, i) => [p[i], p[(i + 1) % 4], q[(i + 1) % 4], q[i]])], spins);
  };
  /** Upright, n corners, radius r0 at z0 and r1 at z1. */
  const post = (layer, colour, n, x, y, z0, z1, r0, r1 = r0, spins) => {
    const ring = (r, z) => Array.from({ length: n }, (_, i) => [x + r * Math.cos((i / n) * 2 * Math.PI), y + r * Math.sin((i / n) * 2 * Math.PI), z]), p = ring(r0, z0), q = ring(r1, z1);
    solid(layer, colour, [p, q, ...p.map((_, i) => [p[i], p[(i + 1) % n], q[(i + 1) % n], q[i]])], spins);
  };

  for (const y of [-1, 1]) {
    bar(0, 'frame', [0, 0.05 * y, -0.03], [0, 0.14 * y, -0.24], 0.018, 0.018);                  // legs
    bar(0, 'dark', [-0.15, 0.14 * y, -0.24], [0.15, 0.14 * y, -0.24], 0.02, 0.02);
  }
  bar(0, 'dark', [-0.08, 0, -0.065], [0.08, 0, -0.065], 0.07, 0.055);                           // battery
  bar(0, 'silver', [0.115, 0, -0.05], [0.14, 0, -0.05], 0.09, 0.025);                           // front camera
  bar(0, 'lens', [0.14, 0, -0.05], [0.142, 0, -0.05], 0.08, 0.016);
  bar(1, 'frame', [-0.075, 0, 0], [0.075, 0, 0], 0.15, 0.03);
  for (const [x, y] of [[1, 1], [1, -1], [-1, -1], [-1, 1]]) {
    const [mx, my] = [0.177 * x, 0.177 * y], turn = x * y * 0.5 + 0.4, blade = [0.127 * Math.cos(turn), 0.127 * Math.sin(turn)];
    bar(1, 'frame', [0.07 * x, 0.07 * y, 0], [mx, my, 0], 0.018, 0.018);
    bar(1, 'blue', [0.055 * x, 0.055 * y, 0], [0.085 * x, 0.085 * y, 0], 0.034, 0.034);         // printed clamps
    post(1, 'blue', 8, mx, my, -0.016, 0.014, 0.026);
    post(2, 'dark', 8, mx, my, 0.014, 0.045, 0.016);
    bar(2, 'frame', [mx - blade[0], my - blade[1], 0.052], [mx + blade[0], my + blade[1], 0.052], 0.024, 0.004, false);
    post(2, 'disc', 24, mx, my, 0.05, 0.054, 0.127, 0.127, true);
    post(2, 'frame', 4, 0.045 * x, 0.045 * y, 0.015, 0.06, 0.005);
  }
  bar(2, 'frame', [-0.055, 0, 0.063], [0.055, 0, 0.063], 0.11, 0.006);                          // LiDAR and its plate
  bar(2, 'silver', [-0.033, 0, 0.086], [0.033, 0, 0.086], 0.066, 0.04);
  post(2, 'lens', 10, 0, 0, 0.106, 0.122, 0.026, 0.024);
  post(2, 'lens', 10, 0, 0, 0.122, 0.134, 0.024, 0.011);
  post(1, 'ink', 3, 0.41, 0, -0.002, 0.002, 0.06);                                              // points ahead
  return solids;
})();

/** Draws it on a 2D canvas at `here`, `size` times as large as it is, over everything else: it must not get lost behind a wall. */
function drawDrone(c, cam, here, yaw, size, spins, css) {
  const sin = Math.sin(yaw), cos = Math.cos(yaw), turned = ([x, y, z]) => [x * cos - y * sin, x * sin + y * cos, z];
  const place = (p) => turned(p).map((v, i) => here[i] + v * size), light = [0.36, 0.24, 0.9], above = cam.eye[2] > here[2] ? 1 : -1;
  const ink = rgbOf(css.ink), surface = rgbOf(css.surface), mix = (share) => ink.map((v, i) => surface[i] + share * (v - surface[i]));
  const colours = { ink, frame: mix(0.85), dark: mix(0.45), disc: mix(0.75), blue: [38, 150, 232], silver: [176, 182, 190], lens: [44, 66, 104] };
  const parts = [];
  for (const s of DRONE) {
    if (s.spins !== undefined && s.spins !== spins) continue;
    const middle = place(s.middle), faces = [];
    for (const { points, normal } of s.faces) {
      const placed = points.map(place), n = turned(normal);
      if (n.reduce((sum, v, i) => sum + v * (cam.eye[i] - placed[0][i]), 0) <= 0) continue;     // its back
      const seen = placed.map(cam.at);
      if (seen.every(Boolean)) faces.push([seen, 0.78 + 0.22 * n.reduce((sum, v, i) => sum + v * light[i], 0)]);
    }
    parts.push({ ...s, faces, depth: cam.depth(middle) });
  }
  parts.sort((a, b) => above * (a.layer - b.layer) || b.depth - a.depth);
  const trace = (points) => { c.beginPath(); points.forEach((p) => c.lineTo(...p)); c.closePath(); };
  c.lineJoin = 'round'; c.strokeStyle = css.surface; c.lineWidth = 4;
  for (const { faces } of parts) for (const [points] of faces) { trace(points); c.stroke(); }
  c.lineWidth = 0.6;
  for (const { colour, faces } of parts) {
    c.globalAlpha = colour === 'disc' ? 0.45 : 1;
    for (const [points, shade] of faces) { c.fillStyle = c.strokeStyle = `rgb(${colours[colour].map((v) => Math.round(v * shade))})`; trace(points); c.fill(); if (colour !== 'disc') c.stroke(); }
  }
  c.globalAlpha = 1;
}
