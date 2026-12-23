/*
 * Чистая геометрия и кинематика (без DOM).
 * Система координат мира: x вправо, y вниз (как на экране).
 * Положительный угол поворота — по часовой стрелке на экране.
 * Руль: steerWheel > 0 — влево, delta > 0 — колёса повёрнуты влево.
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else root.Geo = factory();
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const TAU = Math.PI * 2;
  const EPS = 1e-9;

  function clamp(v, lo, hi) {
    return Math.min(hi, Math.max(lo, v));
  }

  function wrap01(a) {
    a %= TAU;
    return a < 0 ? a + TAU : a;
  }

  function wrapPi(a) {
    a = wrap01(a);
    return a > Math.PI ? a - TAU : a;
  }

  /*
   * Углы прямоугольника: (cx, cy) — центр, w — размер вдоль локальной оси x,
   * h — вдоль локальной оси y, angle — поворот локальной оси x.
   * Порядок вершин даёт положительную площадь (по часовой на экране).
   */
  function rectCorners(cx, cy, w, h, angle) {
    const c = Math.cos(angle), s = Math.sin(angle);
    const hw = w / 2, hh = h / 2;
    const local = [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]];
    return local.map(function (pt) {
      return { x: cx + pt[0] * c - pt[1] * s, y: cy + pt[0] * s + pt[1] * c };
    });
  }

  function polygonArea(poly) {
    let sum = 0;
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i], q = poly[(i + 1) % poly.length];
      sum += p.x * q.y - q.x * p.y;
    }
    return sum / 2;
  }

  function ensurePositiveWinding(poly) {
    return polygonArea(poly) < 0 ? poly.slice().reverse() : poly.slice();
  }

  /*
   * Пересечение выпуклых многоугольников (Сазерленд — Ходжман).
   * Возвращает массив вершин пересечения (возможно, пустой).
   */
  function clipConvex(subject, clip) {
    if (!subject || subject.length < 3 || !clip || clip.length < 3) return [];
    const cp = ensurePositiveWinding(clip);
    let out = ensurePositiveWinding(subject);
    for (let i = 0; i < cp.length && out.length > 0; i++) {
      const a = cp[i], b = cp[(i + 1) % cp.length];
      const ex = b.x - a.x, ey = b.y - a.y;
      const side = function (p) {
        return ex * (p.y - a.y) - ey * (p.x - a.x);
      };
      const input = out;
      out = [];
      for (let j = 0; j < input.length; j++) {
        const p = input[j], q = input[(j + 1) % input.length];
        const sp = side(p), sq = side(q);
        const pin = sp >= -EPS, qin = sq >= -EPS;
        if (pin) out.push(p);
        if (pin !== qin) {
          const dx = q.x - p.x, dy = q.y - p.y;
          const denom = ex * dy - ey * dx;
          if (Math.abs(denom) > 1e-14) {
            const t = (ex * (a.y - p.y) - ey * (a.x - p.x)) / denom;
            out.push({ x: p.x + t * dx, y: p.y + t * dy });
          }
        }
      }
    }
    return out;
  }

  function pointInConvex(p, poly) {
    if (!poly || poly.length < 3) return false;
    const cp = ensurePositiveWinding(poly);
    for (let i = 0; i < cp.length; i++) {
      const a = cp[i], b = cp[(i + 1) % cp.length];
      const side = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
      if (side < -EPS) return false;
    }
    return true;
  }

  /*
   * Минимальное и максимальное расстояние от точки (px, py) до прямоугольника.
   * При полном обороте прямоугольника вокруг точки он заметает кольцо [rMin, rMax].
   */
  function rectRadialRange(cx, cy, w, h, angle, px, py) {
    const dx = px - cx, dy = py - cy;
    const c = Math.cos(angle), s = Math.sin(angle);
    const lx = dx * c + dy * s;
    const ly = -dx * s + dy * c;
    const ox = Math.max(Math.abs(lx) - w / 2, 0);
    const oy = Math.max(Math.abs(ly) - h / 2, 0);
    const rMin = Math.hypot(ox, oy);
    const hw = w / 2, hh = h / 2;
    let rMax = 0;
    const corners = [[-hw, -hh], [hw, -hh], [hw, hh], [-hw, hh]];
    for (let i = 0; i < corners.length; i++) {
      const sx = corners[i][0], sy = corners[i][1];
      const offx = sx * c - sy * s;
      const offy = sx * s + sy * c;
      const d = Math.hypot(dx - offx, dy - offy);
      if (d > rMax) rMax = d;
    }
    return { rMin: rMin, rMax: rMax };
  }

  /* Выпуклая оболочка (алгоритм Эндрю); обход даёт положительную площадь. */
  function convexHull(points) {
    const pts = points
      .map(function (p) { return { x: p.x, y: p.y }; })
      .sort(function (a, b) { return a.x - b.x || a.y - b.y; });
    if (pts.length <= 2) return pts;
    const cross = function (o, a, b) {
      return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    const lower = [];
    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= EPS) lower.pop();
      lower.push(p);
    }
    const upper = [];
    for (let i = pts.length - 1; i >= 0; i--) {
      const p = pts[i];
      while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= EPS) upper.pop();
      upper.push(p);
    }
    lower.pop();
    upper.pop();
    return lower.concat(upper);
  }

  /*
   * Минимальная дуга, содержащая все углы: { start, span, mid }.
   * Углы в радианах, результат в [0, 2π).
   */
  function angularSpan(angles) {
    const n = angles.length;
    if (n === 0) return null;
    const a = angles.map(wrap01).sort(function (x, y) { return x - y; });
    if (n === 1) return { start: a[0], span: 0, mid: a[0] };
    let maxGap = -1, gapIdx = 0;
    for (let i = 0; i < n; i++) {
      const cur = a[i];
      const nxt = i === n - 1 ? a[0] + TAU : a[i + 1];
      const gap = nxt - cur;
      if (gap > maxGap) { maxGap = gap; gapIdx = i; }
    }
    const start = a[(gapIdx + 1) % n];
    const span = TAU - maxGap;
    const mid = wrap01(start + span / 2);
    return { start: start, span: span, mid: mid };
  }

  function mergeIntervals(intervals, eps) {
    eps = eps == null ? 1e-9 : eps;
    const arr = intervals
      .map(function (iv) {
        return { lo: Math.min(iv.lo, iv.hi), hi: Math.max(iv.lo, iv.hi) };
      })
      .sort(function (a, b) { return a.lo - b.lo || a.hi - b.hi; });
    const out = [];
    for (let i = 0; i < arr.length; i++) {
      const iv = arr[i];
      const last = out[out.length - 1];
      if (last && iv.lo <= last.hi + eps) last.hi = Math.max(last.hi, iv.hi);
      else out.push({ lo: iv.lo, hi: iv.hi });
    }
    return out;
  }

  /* Мгновенный центр поворота по велосипедной модели (задняя ось — база отсчёта). */
  function icrOf(pose, wheelbase, delta) {
    const tanD = Math.tan(delta);
    if (Math.abs(tanD) < 1e-9) return null;
    const R = wheelbase / tanD;
    return {
      x: pose.x + R * Math.sin(pose.theta),
      y: pose.y - R * Math.cos(pose.theta),
      R: R,
    };
  }

  /*
   * Один шаг кинематики: точное движение по дуге окружности при постоянном
   * угле колёс. v > 0 — вперёд, delta > 0 — колёса влево.
   */
  function stepKinematics(pose, wheelbase, delta, v, dt) {
    if (Math.abs(v) < 1e-12 || dt === 0) {
      return { x: pose.x, y: pose.y, theta: pose.theta };
    }
    const tanD = Math.tan(delta);
    if (Math.abs(tanD) < 1e-9) {
      return {
        x: pose.x + v * Math.cos(pose.theta) * dt,
        y: pose.y + v * Math.sin(pose.theta) * dt,
        theta: pose.theta,
      };
    }
    const R = wheelbase / tanD;
    const icrX = pose.x + R * Math.sin(pose.theta);
    const icrY = pose.y - R * Math.cos(pose.theta);
    const dTheta = -v * tanD / wheelbase * dt;
    const c = Math.cos(dTheta), s = Math.sin(dTheta);
    const rx = pose.x - icrX, ry = pose.y - icrY;
    return {
      x: icrX + rx * c - ry * s,
      y: icrY + rx * s + ry * c,
      theta: pose.theta + dTheta,
    };
  }

  function wheelAngleFromSteering(steerDeg, maxSteeringDeg, maxWheelDeg) {
    const s = clamp(steerDeg, -maxSteeringDeg, maxSteeringDeg);
    return s / maxSteeringDeg * maxWheelDeg;
  }

  function steeringFromWheelAngle(wheelDeg, maxSteeringDeg, maxWheelDeg) {
    const w = clamp(wheelDeg, -maxWheelDeg, maxWheelDeg);
    return w / maxWheelDeg * maxSteeringDeg;
  }

  /*
   * План отрисовки заметаемой области для группы прямоугольников.
   *
   * pieces — массив { cx, cy, w, h, angle } (текущее положение);
   * icr — { x, y, R } или null (прямолинейное движение);
   * view — { xMin, xMax, yMin, yMax } видимая область мира;
   * opts — { heading, straightHalfLength, step, maxSamples, analyticMaxR }.
   *
   * Результат:
   *   { mode: 'none' }
   *   { mode: 'straight', polygons: [...] }
   *   { mode: 'annuli', annuli: [{ rMin, rMax }], icr }
   *   { mode: 'sampled', offsets: [...], icr }
   */
  function planTrajectory(pieces, icr, view, opts) {
    opts = opts || {};
    const D = opts.straightHalfLength != null ? opts.straightHalfLength : 100;
    const step = opts.step != null ? opts.step : 0.1;
    const maxSamples = opts.maxSamples != null ? opts.maxSamples : 2500;
    const analyticMaxR = opts.analyticMaxR != null ? opts.analyticMaxR : 1000;
    const heading = opts.heading || 0;

    if (!pieces || pieces.length === 0) return { mode: 'none' };

    if (!icr) {
      const hx = Math.cos(heading), hy = Math.sin(heading);
      const polygons = pieces.map(function (piece) {
        const base = rectCorners(piece.cx, piece.cy, piece.w, piece.h, piece.angle);
        const pts = [];
        for (let i = 0; i < base.length; i++) {
          const p = base[i];
          pts.push({ x: p.x - hx * D, y: p.y - hy * D });
          pts.push({ x: p.x + hx * D, y: p.y + hy * D });
        }
        return convexHull(pts);
      });
      return { mode: 'straight', polygons: polygons };
    }

    const viewCx = (view.xMin + view.xMax) / 2;
    const viewCy = (view.yMin + view.yMax) / 2;
    const viewRad = rectRadialRange(
      viewCx, viewCy,
      view.xMax - view.xMin, view.yMax - view.yMin,
      0, icr.x, icr.y
    );

    const pieceRanges = pieces.map(function (p) {
      return rectRadialRange(p.cx, p.cy, p.w, p.h, p.angle, icr.x, icr.y);
    });
    let gMin = Infinity, gMax = -Infinity;
    for (let i = 0; i < pieceRanges.length; i++) {
      if (pieceRanges[i].rMin < gMin) gMin = pieceRanges[i].rMin;
      if (pieceRanges[i].rMax > gMax) gMax = pieceRanges[i].rMax;
    }
    if (gMax < viewRad.rMin - 1e-9 || gMin > viewRad.rMax + 1e-9) return { mode: 'none' };

    if (Math.abs(icr.R) <= analyticMaxR) {
      const merged = mergeIntervals(
        pieceRanges.map(function (r) { return { lo: r.rMin, hi: r.rMax }; }),
        1e-9
      );
      return {
        mode: 'annuli',
        annuli: merged.map(function (iv) { return { rMin: iv.lo, rMax: iv.hi }; }),
        icr: icr,
      };
    }

    // Далёкий центр поворота: дуга в пределах экрана почти прямая — семплируем
    // только те углы поворота, при которых группа может попасть в кадр.
    const viewAngles = [
      { x: view.xMin, y: view.yMin },
      { x: view.xMax, y: view.yMin },
      { x: view.xMax, y: view.yMax },
      { x: view.xMin, y: view.yMax },
    ].map(function (p) {
      return Math.atan2(p.y - icr.y, p.x - icr.x);
    });
    const vSpan = angularSpan(viewAngles);

    const carAngles = [];
    let cRmax = 0;
    for (let i = 0; i < pieces.length; i++) {
      const p = pieces[i];
      const corners = rectCorners(p.cx, p.cy, p.w, p.h, p.angle);
      for (let j = 0; j < corners.length; j++) {
        const c = corners[j];
        carAngles.push(Math.atan2(c.y - icr.y, c.x - icr.x));
        const d = Math.hypot(c.x - icr.x, c.y - icr.y);
        if (d > cRmax) cRmax = d;
      }
    }
    const cSpan = angularSpan(carAngles);
    const phiCenter = wrapPi(vSpan.mid - cSpan.mid);
    const half = (vSpan.span + cSpan.span) / 2 + step / Math.max(cRmax, 1e-6);
    const phiLo = phiCenter - half;
    const phiHi = phiCenter + half;
    let n = Math.max(1, Math.ceil((phiHi - phiLo) * cRmax / step));
    if (n > maxSamples) n = maxSamples;
    const offsets = [];
    for (let i = 0; i <= n; i++) {
      offsets.push(phiLo + (phiHi - phiLo) * i / n);
    }
    return { mode: 'sampled', offsets: offsets, icr: icr };
  }

  return {
    TAU: TAU,
    clamp: clamp,
    wrap01: wrap01,
    wrapPi: wrapPi,
    rectCorners: rectCorners,
    polygonArea: polygonArea,
    ensurePositiveWinding: ensurePositiveWinding,
    clipConvex: clipConvex,
    pointInConvex: pointInConvex,
    rectRadialRange: rectRadialRange,
    convexHull: convexHull,
    angularSpan: angularSpan,
    mergeIntervals: mergeIntervals,
    icrOf: icrOf,
    stepKinematics: stepKinematics,
    wheelAngleFromSteering: wheelAngleFromSteering,
    steeringFromWheelAngle: steeringFromWheelAngle,
    planTrajectory: planTrajectory,
  };
});
