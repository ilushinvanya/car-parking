'use strict';

const test = require('node:test');
const assert = require('node:assert/strict');
const G = require('../js/geometry.js');

const TAU = Math.PI * 2;
const DEG = Math.PI / 180;

function close(actual, expected, eps = 1e-9) {
  assert.ok(
    Math.abs(actual - expected) <= eps,
    `expected ${actual} to be within ${eps} of ${expected}`
  );
}

function area(poly) {
  return Math.abs(G.polygonArea(poly));
}

test('rectCorners: axis-aligned rectangle', () => {
  const c = G.rectCorners(1, 2, 4, 2, 0);
  const expected = [
    { x: -1, y: 1 },
    { x: 3, y: 1 },
    { x: 3, y: 3 },
    { x: -1, y: 3 },
  ];
  assert.equal(c.length, 4);
  c.forEach((p, i) => {
    close(p.x, expected[i].x);
    close(p.y, expected[i].y);
  });
  close(area(c), 8);
  assert.ok(G.polygonArea(c) > 0, 'corners must have positive winding');
});

test('rectCorners: rotated by 90 degrees', () => {
  const c = G.rectCorners(1, 2, 4, 2, Math.PI / 2);
  const expected = [
    { x: 2, y: 0 },
    { x: 2, y: 4 },
    { x: 0, y: 4 },
    { x: 0, y: 0 },
  ];
  c.forEach((p, i) => {
    close(p.x, expected[i].x);
    close(p.y, expected[i].y);
  });
  close(area(c), 8);
});

test('polygonArea: sign and magnitude', () => {
  const sq = [
    { x: 0, y: 0 },
    { x: 2, y: 0 },
    { x: 2, y: 2 },
    { x: 0, y: 2 },
  ];
  close(G.polygonArea(sq), 4);
  close(G.polygonArea(sq.slice().reverse()), -4);
});

test('clipConvex: overlapping axis-aligned squares', () => {
  const a = G.rectCorners(1, 1, 2, 2, 0); // [0,2] x [0,2]
  const b = G.rectCorners(2, 2, 2, 2, 0); // [1,3] x [1,3]
  const inter = G.clipConvex(a, b);
  close(area(inter), 1, 1e-9);
});

test('clipConvex: identical rectangles', () => {
  const a = G.rectCorners(0, 0, 4, 2, 0.3);
  const inter = G.clipConvex(a, a);
  close(area(inter), 8, 1e-9);
});

test('clipConvex: disjoint rectangles give empty result', () => {
  const a = G.rectCorners(1, 1, 2, 2, 0);
  const b = G.rectCorners(4, 1, 2, 2, 0);
  const inter = G.clipConvex(a, b);
  assert.ok(inter.length === 0 || area(inter) < 1e-9);
});

test('clipConvex: rectangles touching by an edge have zero area', () => {
  const a = G.rectCorners(1, 1, 2, 2, 0);
  const b = G.rectCorners(3, 1, 2, 2, 0);
  const inter = G.clipConvex(a, b);
  assert.ok(inter.length < 3 || area(inter) < 1e-9);
});

test('clipConvex: containment returns the smaller rectangle', () => {
  const big = G.rectCorners(0, 0, 10, 10, 0);
  const small = G.rectCorners(1, 1, 2, 3, 0.4);
  close(area(G.clipConvex(small, big)), 6, 1e-9);
  close(area(G.clipConvex(big, small)), 6, 1e-9);
});

test('clipConvex: square clipped by 45-degree rotated copy is a regular octagon', () => {
  const a = G.rectCorners(0, 0, 2, 2, 0);
  const b = G.rectCorners(0, 0, 2, 2, Math.PI / 4);
  const inter = G.clipConvex(a, b);
  close(area(inter), 8 * (Math.SQRT2 - 1), 1e-9);
  // symmetry between subject and clip
  close(area(G.clipConvex(b, a)), 8 * (Math.SQRT2 - 1), 1e-9);
});

test('clipConvex: winding of the inputs does not matter', () => {
  const a = G.rectCorners(1, 1, 2, 2, 0);
  const b = G.rectCorners(2, 2, 2, 2, 0);
  const inter = G.clipConvex(a.slice().reverse(), b.slice().reverse());
  close(area(inter), 1, 1e-9);
});

test('clipConvex: degenerate input', () => {
  assert.deepEqual(G.clipConvex([], G.rectCorners(0, 0, 2, 2, 0)), []);
  assert.deepEqual(G.clipConvex(G.rectCorners(0, 0, 2, 2, 0), []), []);
});

test('pointInConvex', () => {
  const r = G.rectCorners(2, 3, 4, 2, 0.7);
  const center = { x: 2, y: 3 };
  assert.equal(G.pointInConvex(center, r), true);
  // a point well outside
  assert.equal(G.pointInConvex({ x: 2 + 3, y: 3 }, r), false);
  // local corner slightly inside
  const local = { x: 1.9, y: 0.9 };
  const c = Math.cos(0.7), s = Math.sin(0.7);
  const p = { x: 2 + local.x * c - local.y * s, y: 3 + local.x * s + local.y * c };
  assert.equal(G.pointInConvex(p, r), true);
  const localOut = { x: 2.1, y: 0 };
  const pOut = { x: 2 + localOut.x * c, y: 3 + localOut.x * s };
  assert.equal(G.pointInConvex(pOut, r), false);
});

test('rectRadialRange: point outside axis-aligned rectangle', () => {
  const r = G.rectRadialRange(2, 0, 2, 2, 0, 0, 0);
  close(r.rMin, 1);
  close(r.rMax, Math.sqrt(10));
});

test('rectRadialRange: point inside rectangle gives rMin = 0', () => {
  const r = G.rectRadialRange(2, 0, 2, 2, 0, 2, 0);
  close(r.rMin, 0);
  close(r.rMax, Math.sqrt(2));
});

test('rectRadialRange: rotated rectangle', () => {
  const r = G.rectRadialRange(2, 0, 2, 2, Math.PI / 4, 0, 0);
  close(r.rMin, 2 - Math.SQRT2);
  close(r.rMax, 2 + Math.SQRT2);
});

test('convexHull: square with interior points', () => {
  const pts = [
    { x: 0, y: 0 }, { x: 2, y: 0 }, { x: 2, y: 2 }, { x: 0, y: 2 },
    { x: 1, y: 1 }, { x: 1, y: 0 }, { x: 0, y: 1 },
  ];
  const hull = G.convexHull(pts);
  assert.equal(hull.length, 4);
  assert.ok(G.polygonArea(hull) > 0);
  close(area(hull), 4);
});

test('convexHull: collinear points collapse to a segment', () => {
  const hull = G.convexHull([{ x: 0, y: 0 }, { x: 1, y: 0 }, { x: 2, y: 0 }]);
  assert.equal(hull.length, 2);
});

test('angularSpan: cluster not crossing zero', () => {
  const s = G.angularSpan([0.1, 0.2, 0.15]);
  close(s.span, 0.1);
  close(s.start, 0.1);
  close(s.mid, 0.15);
});

test('angularSpan: cluster crossing zero', () => {
  const s = G.angularSpan([TAU - 0.1, 0.1]);
  close(s.span, 0.2);
  close(Math.cos(s.mid), 1, 1e-9);
  close(Math.sin(s.mid), 0, 1e-9);
});

test('angularSpan: single angle and full spread', () => {
  const one = G.angularSpan([1.234]);
  close(one.span, 0);
  close(one.mid, 1.234);
  const full = G.angularSpan([0, Math.PI / 2, Math.PI, 3 * Math.PI / 2]);
  close(full.span, 3 * Math.PI / 2, 1e-9);
  assert.equal(G.angularSpan([]), null);
});

test('mergeIntervals: merging, sorting, touching', () => {
  assert.deepEqual(G.mergeIntervals([{ lo: 0, hi: 1 }, { lo: 2, hi: 3 }]), [
    { lo: 0, hi: 1 },
    { lo: 2, hi: 3 },
  ]);
  assert.deepEqual(G.mergeIntervals([{ lo: 0, hi: 1.5 }, { lo: 1, hi: 3 }]), [
    { lo: 0, hi: 3 },
  ]);
  assert.deepEqual(
    G.mergeIntervals([{ lo: 2, hi: 3 }, { lo: 0, hi: 1.2 }, { lo: 1, hi: 2.5 }]),
    [{ lo: 0, hi: 3 }]
  );
  assert.deepEqual(G.mergeIntervals([{ lo: 0, hi: 1 }, { lo: 1, hi: 2 }]), [
    { lo: 0, hi: 2 },
  ]);
  assert.deepEqual(G.mergeIntervals([]), []);
});

test('icrOf: steering left puts ICR to the left, right to the right', () => {
  const pose = { x: 0, y: 0, theta: 0 };
  const left = G.icrOf(pose, 2.7, 35 * DEG);
  assert.ok(left);
  close(left.R, 2.7 / Math.tan(35 * DEG));
  close(left.x, 0);
  close(left.y, -left.R); // screen y grows downwards: left side is up

  const right = G.icrOf(pose, 2.7, -35 * DEG);
  assert.ok(right);
  close(right.R, -2.7 / Math.tan(35 * DEG));
  close(right.x, 0);
  close(right.y, -right.R); // positive: right side is down

  assert.equal(G.icrOf(pose, 2.7, 0), null);
});

test('icrOf: rotates with the heading', () => {
  const pose = { x: 1, y: 2, theta: Math.PI / 2 }; // facing down (+y)
  const icr = G.icrOf(pose, 3, 45 * DEG);
  // left of a downward-facing car is +x on screen
  close(icr.x, 1 + 3, 1e-9);
  close(icr.y, 2, 1e-9);
});

test('stepKinematics: straight motion with zero steering', () => {
  const p = G.stepKinematics({ x: 0, y: 0, theta: 0 }, 2.7, 0, 2, 0.5);
  close(p.x, 1);
  close(p.y, 0);
  close(p.theta, 0);

  const p2 = G.stepKinematics({ x: 0, y: 0, theta: Math.PI / 2 }, 2.7, 0, -2, 0.5);
  close(p2.x, 0);
  close(p2.y, -1);
  close(p2.theta, Math.PI / 2);
});

test('stepKinematics: zero speed keeps pose', () => {
  const p = G.stepKinematics({ x: 5, y: 6, theta: 0.7 }, 2.7, 0.3, 0, 0.5);
  close(p.x, 5);
  close(p.y, 6);
  close(p.theta, 0.7);
});

test('stepKinematics: forward with left steering rotates counter-clockwise and stays on the circle', () => {
  const delta = 30 * DEG;
  const wheelbase = 2.7;
  const icr = G.icrOf({ x: 0, y: 0, theta: 0 }, wheelbase, delta);
  let pose = { x: 0, y: 0, theta: 0 };
  const dt = 0.01;
  for (let i = 0; i < 100; i++) {
    pose = G.stepKinematics(pose, wheelbase, delta, 1.5, dt);
  }
  // heading decreased (turned left on screen)
  assert.ok(pose.theta < 0);
  // distance to ICR preserved for the rear axle
  close(Math.hypot(pose.x - icr.x, pose.y - icr.y), Math.abs(icr.R), 1e-9);
  // total heading change matches the arc length formula
  const expected = -1.5 * Math.tan(delta) / wheelbase * 1.0;
  close(pose.theta, expected, 1e-9);
  // moved forward and up (left)
  assert.ok(pose.x > 0);
  assert.ok(pose.y < 0);
});

test('stepKinematics: front axle also stays on its circle around ICR', () => {
  const delta = -25 * DEG;
  const wheelbase = 2.8;
  let pose = { x: 1, y: 2, theta: 0.4 };
  const icr = G.icrOf(pose, wheelbase, delta);
  const frontRadius = Math.hypot(icr.x - (pose.x + wheelbase * Math.cos(pose.theta)), icr.y - (pose.y + wheelbase * Math.sin(pose.theta)));
  for (let i = 0; i < 50; i++) {
    pose = G.stepKinematics(pose, wheelbase, delta, 2, 0.02);
  }
  const fx = pose.x + wheelbase * Math.cos(pose.theta);
  const fy = pose.y + wheelbase * Math.sin(pose.theta);
  close(Math.hypot(fx - icr.x, fy - icr.y), frontRadius, 1e-9);
  close(frontRadius, Math.hypot(icr.R, wheelbase), 1e-9);
});

test('stepKinematics: reversing with left steering turns the car clockwise', () => {
  const p = G.stepKinematics({ x: 0, y: 0, theta: 0 }, 2.7, 20 * DEG, -1, 0.5);
  assert.ok(p.theta > 0);
  assert.ok(p.x < 0);
});

test('stepKinematics: left and right steering are mirror images', () => {
  const left = G.stepKinematics({ x: 0, y: 0, theta: 0 }, 2.7, 20 * DEG, 2, 0.4);
  const right = G.stepKinematics({ x: 0, y: 0, theta: 0 }, 2.7, -20 * DEG, 2, 0.4);
  close(left.x, right.x);
  close(left.y, -right.y);
  close(left.theta, -right.theta);
});

test('steering conversions', () => {
  close(G.wheelAngleFromSteering(540, 540, 35), 35);
  close(G.wheelAngleFromSteering(-270, 540, 35), -17.5);
  close(G.wheelAngleFromSteering(9999, 540, 35), 35);
  close(G.steeringFromWheelAngle(35, 540, 35), 540);
  close(G.steeringFromWheelAngle(-35, 540, 35), -540);
  close(G.steeringFromWheelAngle(0, 540, 35), 0);
  close(G.steeringFromWheelAngle(100, 540, 35), 540);
});

test('planTrajectory: straight sweep polygons', () => {
  const piece = { cx: 0, cy: 0, w: 2, h: 2, angle: 0 };
  const view = { xMin: -50, xMax: 50, yMin: -50, yMax: 50 };
  const plan = G.planTrajectory([piece], null, view, { straightHalfLength: 10, heading: 0 });
  assert.equal(plan.mode, 'straight');
  assert.equal(plan.polygons.length, 1);
  close(area(plan.polygons[0]), 2 * 22, 1e-9);
  for (const p of plan.polygons[0]) {
    assert.ok(p.x >= -11 - 1e-9 && p.x <= 11 + 1e-9);
    assert.ok(p.y >= -1 - 1e-9 && p.y <= 1 + 1e-9);
  }
});

test('planTrajectory: straight sweep follows heading', () => {
  const piece = { cx: 0, cy: 0, w: 2, h: 2, angle: Math.PI / 2 };
  const view = { xMin: -50, xMax: 50, yMin: -50, yMax: 50 };
  const plan = G.planTrajectory([piece], null, view, { straightHalfLength: 10, heading: Math.PI / 2 });
  assert.equal(plan.mode, 'straight');
  close(area(plan.polygons[0]), 2 * 22, 1e-9);
  for (const p of plan.polygons[0]) {
    assert.ok(p.x >= -1 - 1e-9 && p.x <= 1 + 1e-9);
    assert.ok(p.y >= -11 - 1e-9 && p.y <= 11 + 1e-9);
  }
});

test('planTrajectory: annuli mode radii', () => {
  const icr = { x: 0, y: -5, R: 5 };
  const piece = { cx: 0, cy: 0, w: 2, h: 2, angle: 0 };
  const view = { xMin: -20, xMax: 20, yMin: -20, yMax: 20 };
  const plan = G.planTrajectory([piece], icr, view, { analyticMaxR: 100 });
  assert.equal(plan.mode, 'annuli');
  assert.equal(plan.annuli.length, 1);
  close(plan.annuli[0].rMin, 4);
  close(plan.annuli[0].rMax, Math.sqrt(37));
});

test('planTrajectory: overlapping piece annuli merge, disjoint stay separate', () => {
  const icr = { x: 0, y: -5, R: 5 };
  const view = { xMin: -20, xMax: 20, yMin: -20, yMax: 20 };
  const near = { cx: 0, cy: 0, w: 2, h: 2, angle: 0 };
  const attached = { cx: 0, cy: 1.2, w: 2, h: 2, angle: 0 };
  const merged = G.planTrajectory([near, attached], icr, view, { analyticMaxR: 100 });
  assert.equal(merged.mode, 'annuli');
  assert.equal(merged.annuli.length, 1);
  close(merged.annuli[0].rMin, 4);
  close(merged.annuli[0].rMax, Math.hypot(1, 7.2));

  const far = { cx: 0, cy: 6, w: 2, h: 2, angle: 0 };
  const separate = G.planTrajectory([near, far], icr, view, { analyticMaxR: 100 });
  assert.equal(separate.mode, 'annuli');
  assert.equal(separate.annuli.length, 2);
  close(separate.annuli[0].rMin, 4);
  close(separate.annuli[0].rMax, Math.sqrt(37));
  close(separate.annuli[1].rMin, 10);
  close(separate.annuli[1].rMax, Math.hypot(1, 12));
});

test('planTrajectory: none when the swept ring does not reach the view', () => {
  const icr = { x: 0, y: -5000, R: 5000 };
  const piece = { cx: 0, cy: 0, w: 2, h: 2, angle: 0 };
  const view = { xMin: -5, xMax: 5, yMin: 95, yMax: 105 };
  const plan = G.planTrajectory([piece], icr, view, { analyticMaxR: 1000 });
  assert.equal(plan.mode, 'none');
});

test('planTrajectory: sampled mode for a far ICR', () => {
  const icr = { x: 0, y: -5000, R: 5000 };
  const piece = { cx: 0, cy: 0, w: 2, h: 2, angle: 0 };
  const view = { xMin: -10, xMax: 10, yMin: -10, yMax: 10 };
  const step = 0.1;
  const plan = G.planTrajectory([piece], icr, view, {
    analyticMaxR: 1000,
    step,
    maxSamples: 2500,
  });
  assert.equal(plan.mode, 'sampled');
  const offs = plan.offsets;
  assert.ok(offs.length > 10 && offs.length <= 2501);
  assert.ok(offs[0] < -0.0015, `first offset ${offs[0]} should reach the left edge`);
  assert.ok(offs[offs.length - 1] > 0.0015, 'last offset should reach the right edge');
  // monotonic and fine enough not to leave gaps at the far corner radius
  const cRmax = Math.hypot(1, 5001);
  for (let i = 1; i < offs.length; i++) {
    assert.ok(offs[i] > offs[i - 1]);
    assert.ok((offs[i] - offs[i - 1]) * cRmax <= step * 1.05 + 1e-9);
  }
  // some sample lands close to the origin (the piece passes through the view)
  let minDist = Infinity;
  for (const phi of offs) {
    const c = Math.cos(phi), s = Math.sin(phi);
    const rx = 0 - icr.x, ry = 0 - icr.y;
    const x = icr.x + rx * c - ry * s;
    const y = icr.y + rx * s + ry * c;
    minDist = Math.min(minDist, Math.hypot(x, y));
  }
  assert.ok(minDist < 0.2, `closest sample to origin is ${minDist}`);
});

test('planTrajectory: empty pieces', () => {
  const plan = G.planTrajectory([], { x: 0, y: 0, R: 5 }, { xMin: -1, xMax: 1, yMin: -1, yMax: 1 });
  assert.equal(plan.mode, 'none');
});
