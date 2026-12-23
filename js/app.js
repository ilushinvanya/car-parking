(function () {
  'use strict';

  const G = window.Geo;
  const TAU = G.TAU;
  const DEG = Math.PI / 180;
  const clamp = G.clamp;

  const MAX_SW = 540;
  let MAX_WHEEL = 35;

  const DEFAULTS = { width: 1.9, length: 4.5, wheelbase: 2.7, frontOverhang: 0.9, rearOverhang: 0.9, mirrorFromFront: 1.25, maxWheel: 35 };
  const WHEEL_LEN = 0.62;
  const WHEEL_THICK = 0.24;
  const WHEEL_PROTRUDE = 0.02;
  const MIRROR_DEPTH = 0.16;
  const MIRROR_PROTRUSION = 0.18;

  const WB_MIN = 1.0;
  const OV_MIN = 0.1;
  const LEN_MIN = 1.6;
  const LEN_MAX = 8.0;
  const WIDTH_MIN = 1.2;
  const WIDTH_MAX = 3.5;

  const V_FWD_MAX = 2.6;
  const V_REV_MAX = 1.8;
  const ACCEL = 4.5;
  const DECEL = 6.5;
  const STEER_RATE = 420;

  const STRAIGHT_D = 100;
  const SWEEP_STEP = 0.1;
  const MAX_SAMPLES = 2500;
  const MIN_OBSTACLE_SIZE = 0.2;

  const COLORS = {
    bg: '#0b1220',
    gridMinor: 'rgba(148, 163, 184, 0.08)',
    gridMajor: 'rgba(148, 163, 184, 0.18)',
    axis: 'rgba(148, 163, 184, 0.32)',
    bodyTraj: 'rgba(250, 204, 21, 0.30)',
    rearTraj: 'rgba(59, 130, 246, 0.55)',
    frontTraj: 'rgba(34, 197, 94, 0.55)',
    carBody: '#cbd5e1',
    carStroke: '#475569',
    frontWheel: '#22c55e',
    frontWheelStroke: '#15803d',
    rearWheel: '#3b82f6',
    rearWheelStroke: '#1d4ed8',
    obstacleFill: 'rgba(51, 65, 85, 0.92)',
    obstacleStroke: '#94a3b8',
    obstacleSelected: '#fbbf24',
    obstacleHit: '#ef4444',
    collisionFill: 'rgba(239, 68, 68, 0.85)',
    collisionStroke: 'rgba(248, 113, 113, 0.95)',
    label: 'rgba(226, 232, 240, 0.85)',
  };

  // ---------------------------------------------------------------------------
  // Состояние
  // ---------------------------------------------------------------------------

  const car = {
    x: 0, y: 0, theta: 0, v: 0,
    width: 1.9, length: 4.5, wheelbase: 2.7,
    frontOverhang: 0.9, rearOverhang: 0.9,
    mirrorFromFront: 1.25,
    steerWheel: 0,
  };

  const cam = { x: 3.0, y: 0, zoom: 1 };

  let nextObstacleId = 1;
  const obstacles = [];
  let selectedId = null;

  function addObstacle(name, x, y, w, h, angle) {
    const obs = { id: nextObstacleId++, name, x, y, w, h, angle: angle || 0 };
    obstacles.push(obs);
    return obs;
  }

  addObstacle('Бокс', 7.2, 0, 5.2, 2.4, 0);

  // ---------------------------------------------------------------------------
  // DOM
  // ---------------------------------------------------------------------------

  const $ = (id) => document.getElementById(id);

  const stage = $('stage');
  const canvas = $('scene');
  const ctx = canvas.getContext('2d');
  const collisionBadge = $('collision-badge');
  const obstacleList = $('obstacle-list');

  const paramInputs = {
    width: $('param-width'),
    length: $('param-length'),
    wheelbase: $('param-wheelbase'),
    frontOverhang: $('param-front-overhang'),
    rearOverhang: $('param-rear-overhang'),
    mirrorFromFront: $('param-mirrors'),
  };
  const steerWheelInput = $('param-steer-wheel');
  const steerAngleInput = $('param-steer-wheel-angle');
  const outSteerWheel = $('out-steer-wheel');
  const outSteerAngle = $('out-steer-wheel-angle');
  const speedReadout = $('speed-readout');
  const poseReadout = $('pose-readout');

  // ---------------------------------------------------------------------------
  // Холст, камера, отрисовка
  // ---------------------------------------------------------------------------

  let cssW = 1;
  let cssH = 1;
  let dpr = 1;
  let basePpm = 60;
  let dirty = true;

  function invalidate() {
    dirty = true;
  }

  function resize() {
    const rect = stage.getBoundingClientRect();
    cssW = Math.max(1, Math.floor(rect.width));
    cssH = Math.max(1, Math.floor(rect.height));
    dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.max(1, Math.round(cssW * dpr));
    canvas.height = Math.max(1, Math.round(cssH * dpr));
    canvas.style.width = cssW + 'px';
    canvas.style.height = cssH + 'px';
    basePpm = clamp(Math.min(cssW / 20, cssH / 12), 22, 70);
    invalidate();
  }

  function eventToWorld(e) {
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const ppm = basePpm * cam.zoom;
    return {
      x: cam.x + (mx - cssW / 2) / ppm,
      y: cam.y + (my - cssH / 2) / ppm,
    };
  }

  function fmt(v) {
    const r = Math.round(v * 100) / 100;
    return String(r === 0 ? 0 : r);
  }

  function fmt1(v) {
    const r = Math.round(v * 10) / 10;
    return (r === 0 ? 0 : r).toFixed(1);
  }

  function fmtDeg(v) {
    const r = Math.round(v * 10) / 10;
    return String(r === 0 ? 0 : r);
  }

  // ---------------------------------------------------------------------------
  // Геометрия автомобиля
  // ---------------------------------------------------------------------------

  function carPieces() {
    const theta = car.theta;
    const delta = G.wheelAngleFromSteering(car.steerWheel, MAX_SW, MAX_WHEEL) * DEG;
    const fwd = { x: Math.cos(theta), y: Math.sin(theta) };
    const rgt = { x: -Math.sin(theta), y: Math.cos(theta) };
    const local = (lx, ly) => ({
      x: car.x + fwd.x * lx + rgt.x * ly,
      y: car.y + fwd.y * lx + rgt.y * ly,
    });

    const bodyStart = -car.rearOverhang;
    const bodyEnd = car.wheelbase + car.frontOverhang;
    const bodyCx = (bodyStart + bodyEnd) / 2;
    const bc = local(bodyCx, 0);
    const body = { cx: bc.x, cy: bc.y, w: bodyEnd - bodyStart, h: car.width, angle: theta };

    const mirrorLocalX = bodyEnd - clamp(car.mirrorFromFront, 0.05, car.length - 0.05);
    const mirrorOffset = car.width / 2 + MIRROR_PROTRUSION / 2;
    const ml = local(mirrorLocalX, -mirrorOffset);
    const mr = local(mirrorLocalX, mirrorOffset);
    const mirrorL = { cx: ml.x, cy: ml.y, w: MIRROR_DEPTH, h: MIRROR_PROTRUSION, angle: theta };
    const mirrorR = { cx: mr.x, cy: mr.y, w: MIRROR_DEPTH, h: MIRROR_PROTRUSION, angle: theta };

    const trackOffset = Math.max(0.05, car.width / 2 - WHEEL_THICK / 2 + WHEEL_PROTRUDE);
    const rl = local(0, -trackOffset);
    const rr = local(0, trackOffset);
    const fl = local(car.wheelbase, -trackOffset);
    const fr = local(car.wheelbase, trackOffset);
    const rearL = { cx: rl.x, cy: rl.y, w: WHEEL_LEN, h: WHEEL_THICK, angle: theta };
    const rearR = { cx: rr.x, cy: rr.y, w: WHEEL_LEN, h: WHEEL_THICK, angle: theta };
    const frontL = { cx: fl.x, cy: fl.y, w: WHEEL_LEN, h: WHEEL_THICK, angle: theta - delta };
    const frontR = { cx: fr.x, cy: fr.y, w: WHEEL_LEN, h: WHEEL_THICK, angle: theta - delta };

    return {
      theta,
      delta,
      body, mirrorL, mirrorR,
      rearL, rearR, frontL, frontR,
      bodyGroup: [body, mirrorL, mirrorR],
      rearGroup: [rearL, rearR],
      frontGroup: [frontL, frontR],
    };
  }

  // ---------------------------------------------------------------------------
  // Параметры автомобиля (связанные поля)
  // ---------------------------------------------------------------------------

  function setLength(v) {
    const len = clamp(v, LEN_MIN, LEN_MAX);
    let f = car.frontOverhang;
    let r = car.rearOverhang;
    if (f + r > len - WB_MIN) {
      const total = len - WB_MIN;
      f = clamp(f, OV_MIN, total - OV_MIN);
      r = total - f;
    }
    car.length = len;
    car.frontOverhang = f;
    car.rearOverhang = r;
    car.wheelbase = len - f - r;
    car.mirrorFromFront = clamp(car.mirrorFromFront, 0.05, len - 0.05);
  }

  function setWheelbase(v) {
    const wb = clamp(v, WB_MIN, car.length - 2 * OV_MIN);
    car.wheelbase = wb;
    const f = clamp(car.frontOverhang, OV_MIN, car.length - wb - OV_MIN);
    car.frontOverhang = f;
    car.rearOverhang = car.length - wb - f;
  }

  function setFrontOverhang(v) {
    const f = clamp(v, OV_MIN, car.length - car.wheelbase - OV_MIN);
    car.frontOverhang = f;
    car.rearOverhang = car.length - car.wheelbase - f;
  }

  function setRearOverhang(v) {
    const r = clamp(v, OV_MIN, car.length - car.wheelbase - OV_MIN);
    car.rearOverhang = r;
    car.frontOverhang = car.length - car.wheelbase - r;
  }

  function setMirrorFromFront(v) {
    car.mirrorFromFront = clamp(v, 0.05, car.length - 0.05);
  }

  const paramSetters = {
    width: (v) => { car.width = clamp(v, WIDTH_MIN, WIDTH_MAX); },
    length: setLength,
    wheelbase: setWheelbase,
    frontOverhang: setFrontOverhang,
    rearOverhang: setRearOverhang,
    mirrorFromFront: setMirrorFromFront,
  };

  function syncCarInputs(force) {
    for (const key of Object.keys(paramInputs)) {
      const input = paramInputs[key];
      if (force || document.activeElement !== input) input.value = fmt(car[key]);
    }
  }

  function syncSteering() {
    const wheelDeg = G.wheelAngleFromSteering(car.steerWheel, MAX_SW, MAX_WHEEL);
    if (document.activeElement !== steerWheelInput) {
      steerWheelInput.value = String(Math.round(car.steerWheel));
    }
    if (document.activeElement !== steerAngleInput) {
      steerAngleInput.value = String(Math.round(wheelDeg * 10) / 10);
    }
    outSteerWheel.textContent = Math.round(car.steerWheel) + '°';
    outSteerAngle.textContent = wheelDeg.toFixed(1) + '°';
  }

  function syncReadouts() {
    const vTxt = fmt1(Math.abs(car.v)) + ' м/с' +
      (car.v > 0.05 ? ' вперёд' : car.v < -0.05 ? ' назад' : '');
    if (speedReadout.textContent !== vTxt) speedReadout.textContent = vTxt;
    const poseTxt = 'x ' + fmt1(car.x) + ' · y ' + fmt1(car.y) + ' · ' + Math.round(car.theta / DEG) + '°';
    if (poseReadout.textContent !== poseTxt) poseReadout.textContent = poseTxt;
  }

  for (const key of Object.keys(paramInputs)) {
    const input = paramInputs[key];
    input.addEventListener('input', () => {
      const v = parseFloat(input.value);
      if (!isFinite(v)) return;
      paramSetters[key](v);
      syncCarInputs(false);
      onCarParamsChanged();
    });
    input.addEventListener('change', () => {
      const v = parseFloat(input.value);
      if (isFinite(v)) paramSetters[key](v);
      syncCarInputs(true);
      onCarParamsChanged();
    });
  }

  steerWheelInput.addEventListener('input', () => {
    const v = parseFloat(steerWheelInput.value);
    if (isFinite(v)) car.steerWheel = clamp(v, -MAX_SW, MAX_SW);
    invalidate();
  });
  steerWheelInput.addEventListener('change', () => { steerWheelInput.blur(); });

  steerAngleInput.addEventListener('input', () => {
    const v = parseFloat(steerAngleInput.value);
    if (isFinite(v)) {
      car.steerWheel = G.steeringFromWheelAngle(clamp(v, -MAX_WHEEL, MAX_WHEEL), MAX_SW, MAX_WHEEL);
    }
    invalidate();
  });
  steerAngleInput.addEventListener('change', () => { steerAngleInput.blur(); });

  const maxWheelInput = $('param-max-wheel');
  maxWheelInput.addEventListener('input', () => {
    const v = parseFloat(maxWheelInput.value);
    if (!isFinite(v)) return;
    MAX_WHEEL = clamp(v, 1, 50);
    maxWheelInput.value = String(MAX_WHEEL);
    steerAngleInput.min = String(-MAX_WHEEL);
    steerAngleInput.max = String(MAX_WHEEL);
    onCarParamsChanged();
  });
  maxWheelInput.addEventListener('change', () => { maxWheelInput.blur(); });

  // ---------------------------------------------------------------------------
  // Пресеты и сохранение параметров (localStorage)
  // ---------------------------------------------------------------------------

  const LS_KEY = 'carParkingParams';
  const LS_PRESETS = 'carParkingPresets';
  const BASE_PRESET_ID = 'default';
  const BASE_PRESET_NAME = 'Автомобиль';

  const presetSelect = $('preset-select');
  const btnAddPreset = $('btn-add-preset');
  const btnDelPreset = $('btn-del-preset');

  const PARAM_KEYS = Object.keys(paramInputs);

  let presets = [];
  let activePresetId = BASE_PRESET_ID;

  function isFiniteNumber(v) {
    return typeof v === 'number' && isFinite(v);
  }

  function snapshotParams() {
    const data = {};
    for (const key of PARAM_KEYS) data[key] = car[key];
    data.maxWheel = MAX_WHEEL;
    return data;
  }

  function saveCarParams() {
    try { localStorage.setItem(LS_KEY, JSON.stringify(snapshotParams())); } catch (_) {}
  }

  function savePresets() {
    try {
      localStorage.setItem(LS_PRESETS, JSON.stringify({ active: activePresetId, items: presets }));
    } catch (_) {}
  }

  function findPreset(id) {
    return presets.find((p) => p.id === id) || null;
  }

  function applyParamSet(p) {
    if (!p || typeof p !== 'object') return;
    if (isFiniteNumber(p.width))           paramSetters.width(p.width);
    if (isFiniteNumber(p.length))          paramSetters.length(p.length);
    if (isFiniteNumber(p.wheelbase))       paramSetters.wheelbase(p.wheelbase);
    if (isFiniteNumber(p.frontOverhang))   paramSetters.frontOverhang(p.frontOverhang);
    if (isFiniteNumber(p.rearOverhang))    paramSetters.rearOverhang(p.rearOverhang);
    if (isFiniteNumber(p.mirrorFromFront)) paramSetters.mirrorFromFront(p.mirrorFromFront);
    if (isFiniteNumber(p.maxWheel))        MAX_WHEEL = clamp(p.maxWheel, 1, 50);
    maxWheelInput.value = String(MAX_WHEEL);
    steerAngleInput.min = String(-MAX_WHEEL);
    steerAngleInput.max = String(MAX_WHEEL);
    syncCarInputs(true);
    invalidate();
  }

  function onCarParamsChanged() {
    saveCarParams();
    const active = findPreset(activePresetId);
    if (active) {
      active.params = snapshotParams();
      savePresets();
    }
    invalidate();
  }

  function renderPresetOptions() {
    presetSelect.textContent = '';
    for (const preset of presets) {
      const opt = document.createElement('option');
      opt.value = preset.id;
      opt.textContent = preset.name;
      presetSelect.appendChild(opt);
    }
    presetSelect.value = activePresetId;
    btnDelPreset.disabled = activePresetId === BASE_PRESET_ID;
  }

  function applyPreset(id) {
    const preset = findPreset(id);
    if (!preset) return;
    activePresetId = preset.id;
    applyParamSet(preset.params);
    saveCarParams();
    savePresets();
    renderPresetOptions();
  }

  function sanitizePreset(raw) {
    if (!raw || typeof raw !== 'object') return null;
    if (typeof raw.id !== 'string' || !raw.id) return null;
    const name = typeof raw.name === 'string' && raw.name.trim() ? raw.name.trim() : 'Без названия';
    const params = {};
    if (raw.params && typeof raw.params === 'object') {
      for (const key of PARAM_KEYS) {
        if (isFiniteNumber(raw.params[key])) params[key] = raw.params[key];
      }
      if (isFiniteNumber(raw.params.maxWheel)) params.maxWheel = raw.params.maxWheel;
    }
    return { id: raw.id, name: name, params: params };
  }

  function uniquePresetName(base) {
    const names = new Set(presets.map((p) => p.name));
    if (!names.has(base)) return base;
    let n = 2;
    while (names.has(base + ' ' + n)) n++;
    return base + ' ' + n;
  }

  function initPresets() {
    let stored = null;
    try {
      const raw = localStorage.getItem(LS_PRESETS);
      if (raw) stored = JSON.parse(raw);
    } catch (_) {}

    if (stored && typeof stored === 'object' && Array.isArray(stored.items)) {
      const seen = new Set();
      for (const item of stored.items) {
        const preset = sanitizePreset(item);
        if (!preset || seen.has(preset.id)) continue;
        seen.add(preset.id);
        presets.push(preset);
      }
    }

    let base = findPreset(BASE_PRESET_ID);
    if (!base) {
      const baseParams = Object.assign({}, DEFAULTS);
      try {
        const raw = localStorage.getItem(LS_KEY);
        if (raw) {
          const p = JSON.parse(raw);
          if (p && typeof p === 'object') {
            for (const key of PARAM_KEYS) {
              if (isFiniteNumber(p[key])) baseParams[key] = p[key];
            }
            if (isFiniteNumber(p.maxWheel)) baseParams.maxWheel = p.maxWheel;
          }
        }
      } catch (_) {}
      base = { id: BASE_PRESET_ID, name: BASE_PRESET_NAME, params: baseParams };
      presets.unshift(base);
    } else {
      base.name = BASE_PRESET_NAME;
    }

    if (stored && typeof stored.active === 'string' && findPreset(stored.active)) {
      activePresetId = stored.active;
    } else {
      activePresetId = BASE_PRESET_ID;
    }

    applyPreset(activePresetId);
  }

  btnAddPreset.addEventListener('click', () => {
    const suggested = uniquePresetName('Автомобиль');
    const input = window.prompt('Название нового пресета', suggested);
    if (input === null) return;
    const name = input.trim() || suggested;
    const preset = {
      id: 'p' + Date.now().toString(36) + Math.random().toString(36).slice(2, 6),
      name: name,
      params: snapshotParams(),
    };
    presets.push(preset);
    activePresetId = preset.id;
    savePresets();
    saveCarParams();
    renderPresetOptions();
  });

  btnDelPreset.addEventListener('click', () => {
    if (activePresetId === BASE_PRESET_ID) return;
    const preset = findPreset(activePresetId);
    if (!preset) return;
    if (!window.confirm('Удалить пресет «' + preset.name + '»?')) return;
    presets = presets.filter((p) => p.id !== preset.id);
    applyPreset(BASE_PRESET_ID);
  });

  presetSelect.addEventListener('change', () => {
    applyPreset(presetSelect.value);
  });

  $('btn-reset-params').addEventListener('click', () => {
    const base = findPreset(BASE_PRESET_ID);
    if (base) base.params = Object.assign({}, DEFAULTS);
    activePresetId = BASE_PRESET_ID;
    applyParamSet(DEFAULTS);
    saveCarParams();
    savePresets();
    renderPresetOptions();
  });


  $('btn-center-steer').addEventListener('click', () => {
    car.steerWheel = 0;
    invalidate();
  });

  $('btn-reset-car').addEventListener('click', () => {
    resetCar();
  });

  function resetCar() {
    car.x = 0;
    car.y = 0;
    car.theta = 0;
    car.v = 0;
    car.steerWheel = 0;
    invalidate();
  }

  // ---------------------------------------------------------------------------
  // Клавиатура и физика
  // ---------------------------------------------------------------------------

  const keys = new Set();

  function isTypingTarget(t) {
    if (!t || !(t instanceof Element)) return false;
    const tag = t.tagName;
    if (tag === 'TEXTAREA' || tag === 'SELECT') return true;
    if (tag === 'INPUT') {
      const type = (t.getAttribute('type') || 'text').toLowerCase();
      return type !== 'range' && type !== 'button' && type !== 'checkbox' && type !== 'radio';
    }
    return t.isContentEditable;
  }

  window.addEventListener('keydown', (e) => {
    if (isTypingTarget(e.target)) return;
    const code = e.code;
    if (code === 'ArrowUp' || code === 'ArrowDown' || code === 'ArrowLeft' || code === 'ArrowRight') {
      e.preventDefault();
      keys.add(code);
    } else if (code === 'KeyC' && !e.repeat) {
      car.steerWheel = 0;
      invalidate();
    } else if (code === 'KeyR' && !e.repeat) {
      resetCar();
    }
  });

  window.addEventListener('keyup', (e) => {
    keys.delete(e.code);
  });

  window.addEventListener('blur', () => {
    keys.clear();
  });

  function stepPhysics(dt) {
    if (drag && drag.mode === 'car') return false;
    const left = keys.has('ArrowLeft');
    const right = keys.has('ArrowRight');
    const up = keys.has('ArrowUp');
    const down = keys.has('ArrowDown');
    const steerDir = (left ? 1 : 0) - (right ? 1 : 0);
    if (dt <= 0) return false;
    if (steerDir === 0 && !up && !down && Math.abs(car.v) < 1e-6) return false;

    const x0 = car.x, y0 = car.y, t0 = car.theta, v0 = car.v, s0 = car.steerWheel;
    const n = Math.max(1, Math.ceil(dt / 0.01));
    const h = dt / n;
    const target = (up && !down) ? V_FWD_MAX : (down && !up) ? -V_REV_MAX : 0;

    for (let i = 0; i < n; i++) {
      if (steerDir !== 0) {
        car.steerWheel = clamp(car.steerWheel + steerDir * STEER_RATE * h, -MAX_SW, MAX_SW);
      }
      if (car.v < target) {
        car.v = Math.min(target, car.v + (car.v < 0 ? DECEL : ACCEL) * h);
      } else if (car.v > target) {
        car.v = Math.max(target, car.v - (car.v > 0 ? DECEL : ACCEL) * h);
      }
      if (Math.abs(car.v) < 1e-6 && target === 0) car.v = 0;
      const delta = G.wheelAngleFromSteering(car.steerWheel, MAX_SW, MAX_WHEEL) * DEG;
      const next = G.stepKinematics({ x: car.x, y: car.y, theta: car.theta }, car.wheelbase, delta, car.v, h);
      car.x = next.x;
      car.y = next.y;
      car.theta = G.wrapPi(next.theta);
    }
    return car.x !== x0 || car.y !== y0 || car.theta !== t0 || car.v !== v0 || car.steerWheel !== s0;
  }

  // ---------------------------------------------------------------------------
  // Преграды
  // ---------------------------------------------------------------------------

  function findObstacle(id) {
    if (id == null) return null;
    for (const o of obstacles) if (o.id === id) return o;
    return null;
  }

  function escapeAttr(s) {
    return String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
  }

  function selectObstacle(id, opts) {
    const obs = findObstacle(id);
    selectedId = obs ? obs.id : null;
    for (const row of obstacleList.querySelectorAll('.obs-row')) {
      row.classList.toggle('selected', Number(row.dataset.id) === selectedId);
    }
    if (obs && opts && opts.scroll) {
      const row = obstacleList.querySelector('.obs-row[data-id="' + obs.id + '"]');
      if (row) row.scrollIntoView({ block: 'nearest' });
    }
    invalidate();
  }

  function renderObstacleList() {
    obstacleList.innerHTML = '';
    if (obstacles.length === 0) {
      const empty = document.createElement('p');
      empty.className = 'empty';
      empty.textContent = 'Преград нет. Добавьте машину или бокс.';
      obstacleList.appendChild(empty);
      return;
    }
    for (const o of obstacles) {
      const row = document.createElement('div');
      row.className = 'obs-row' + (o.id === selectedId ? ' selected' : '');
      row.dataset.id = String(o.id);
      row.innerHTML =
        '<div class="obs-head">' +
          '<input class="obs-name" type="text" value="' + escapeAttr(o.name) + '" aria-label="Название преграды">' +
          '<button class="obs-del" type="button" title="Удалить преграду">✕</button>' +
        '</div>' +
        '<div class="obs-grid">' +
          '<label>X<input type="number" data-field="x" step="0.1" value="' + fmt(o.x) + '"></label>' +
          '<label>Y<input type="number" data-field="y" step="0.1" value="' + fmt(o.y) + '"></label>' +
          '<label>Ш<input type="number" data-field="w" step="0.1" min="0.2" value="' + fmt(o.w) + '"></label>' +
          '<label>В<input type="number" data-field="h" step="0.1" min="0.2" value="' + fmt(o.h) + '"></label>' +
          '<label>∠°<input type="number" data-field="angle" step="1" value="' + fmtDeg(o.angle / DEG) + '"></label>' +
        '</div>';
      obstacleList.appendChild(row);
    }
  }

  function syncObstacleRow(obs, force) {
    const row = obstacleList.querySelector('.obs-row[data-id="' + obs.id + '"]');
    if (!row) return;
    const set = (el, val) => {
      if (el && (force || document.activeElement !== el)) el.value = val;
    };
    set(row.querySelector('.obs-name'), obs.name);
    for (const el of row.querySelectorAll('input[data-field]')) {
      const f = el.dataset.field;
      if (f === 'angle') set(el, fmtDeg(obs.angle / DEG));
      else set(el, fmt(obs[f]));
    }
  }

  function deleteObstacle(id) {
    const idx = obstacles.findIndex((o) => o.id === id);
    if (idx === -1) return;
    obstacles.splice(idx, 1);
    if (selectedId === id) selectedId = null;
    renderObstacleList();
    invalidate();
  }

  obstacleList.addEventListener('input', (e) => {
    const row = e.target.closest('.obs-row');
    if (!row) return;
    const obs = findObstacle(Number(row.dataset.id));
    if (!obs) return;
    if (e.target.classList.contains('obs-name')) {
      obs.name = e.target.value;
      invalidate();
      return;
    }
    const field = e.target.dataset.field;
    if (!field) return;
    const val = parseFloat(e.target.value);
    if (!isFinite(val)) return;
    if (field === 'angle') obs.angle = val * DEG;
    else if (field === 'w' || field === 'h') obs[field] = Math.max(MIN_OBSTACLE_SIZE, val);
    else obs[field] = val;
    invalidate();
  });

  obstacleList.addEventListener('change', (e) => {
    const row = e.target.closest('.obs-row');
    if (!row) return;
    const obs = findObstacle(Number(row.dataset.id));
    if (!obs) return;
    if (e.target.dataset && e.target.dataset.field) syncObstacleRow(obs, true);
  });

  obstacleList.addEventListener('click', (e) => {
    const row = e.target.closest('.obs-row');
    if (!row) return;
    const id = Number(row.dataset.id);
    if (e.target.classList.contains('obs-del')) {
      deleteObstacle(id);
      return;
    }
    if (e.target.tagName !== 'INPUT') selectObstacle(id);
  });

  obstacleList.addEventListener('focusin', (e) => {
    const row = e.target.closest('.obs-row');
    if (row) selectObstacle(Number(row.dataset.id));
  });

  function findFreeSpot(w, h) {
    const offsets = [
      [0, 0], [0, 3.6], [0, -3.6], [5.2, 0], [-5.2, 0],
      [5.2, 3.6], [5.2, -3.6], [-5.2, 3.6], [-5.2, -3.6],
      [0, 7.2], [0, -7.2], [10.4, 0], [-10.4, 0], [0, 10.8], [0, -10.8],
    ];
    const pieces = carPieces();
    const base = G.rectCorners(0, 0, w + 0.8, h + 0.8, 0);
    const intersects = (polyA, polyB) => {
      const inter = G.clipConvex(polyA, polyB);
      return inter.length >= 3 && Math.abs(G.polygonArea(inter)) > 1e-6;
    };
    for (const off of offsets) {
      const x = cam.x + off[0];
      const y = cam.y + off[1];
      const testPoly = base.map((p) => ({ x: p.x + x, y: p.y + y }));
      let bad = false;
      for (const piece of pieces.bodyGroup) {
        if (intersects(testPoly, G.rectCorners(piece.cx, piece.cy, piece.w, piece.h, piece.angle))) {
          bad = true;
          break;
        }
      }
      if (!bad) {
        for (const o of obstacles) {
          if (intersects(testPoly, G.rectCorners(o.x, o.y, o.w, o.h, o.angle))) {
            bad = true;
            break;
          }
        }
      }
      if (!bad) return { x, y };
    }
    return { x: cam.x, y: cam.y };
  }

  function uniqueName(prefix) {
    const names = new Set(obstacles.map((o) => o.name));
    let n = 1;
    while (names.has(prefix + ' ' + n)) n++;
    return prefix + ' ' + n;
  }

  function addPreset(kind) {
    const w = kind === 'car' ? 4.6 : 5.2;
    const h = kind === 'car' ? 2.0 : 2.4;
    const spot = findFreeSpot(w, h);
    const obs = addObstacle(uniqueName(kind === 'car' ? 'Машина' : 'Бокс'), spot.x, spot.y, w, h, 0);
    selectedId = obs.id;
    renderObstacleList();
    const row = obstacleList.querySelector('.obs-row[data-id="' + obs.id + '"]');
    if (row) row.scrollIntoView({ block: 'nearest' });
    invalidate();
  }

  $('btn-add-car').addEventListener('click', () => addPreset('car'));
  $('btn-add-box').addEventListener('click', () => addPreset('box'));
  $('btn-clear-obstacles').addEventListener('click', () => {
    obstacles.length = 0;
    selectedId = null;
    renderObstacleList();
    invalidate();
  });

  function handlePositions(obs) {
    const corners = G.rectCorners(obs.x, obs.y, obs.w, obs.h, obs.angle);
    const c = Math.cos(obs.angle);
    const s = Math.sin(obs.angle);
    const ly = -(obs.h / 2 + 0.9);
    return {
      corners,
      rotate: { x: obs.x - ly * s, y: obs.y + ly * c },
    };
  }

  function dist2(a, b) {
    const dx = a.x - b.x, dy = a.y - b.y;
    return dx * dx + dy * dy;
  }

  // ---------------------------------------------------------------------------
  // Мышь: выбор, перетаскивание, поворот, изменение размера, камера
  // ---------------------------------------------------------------------------

  let drag = null;

  function updateCursor(e) {
    const ppm = basePpm * cam.zoom;
    const mp = eventToWorld(e);
    const sel = findObstacle(selectedId);
    if (sel) {
      const hp = handlePositions(sel);
      const tol = 11 / ppm;
      if (dist2(mp, hp.rotate) <= tol * tol) {
        canvas.style.cursor = 'grab';
        return;
      }
      for (const c of hp.corners) {
        if (dist2(mp, c) <= tol * tol) {
          canvas.style.cursor = 'nwse-resize';
          return;
        }
      }
    }
    const cp = carPieces();
    if (G.pointInConvex(mp, G.rectCorners(cp.body.cx, cp.body.cy, cp.body.w, cp.body.h, cp.body.angle))) {
      canvas.style.cursor = 'grab';
      return;
    }
    for (let i = obstacles.length - 1; i >= 0; i--) {
      const o = obstacles[i];
      if (G.pointInConvex(mp, G.rectCorners(o.x, o.y, o.w, o.h, o.angle))) {
        canvas.style.cursor = 'grab';
        return;
      }
    }
    canvas.style.cursor = 'default';
  }

  canvas.addEventListener('pointerdown', (e) => {
    if (e.button === 1) e.preventDefault();
    if (e.button !== 0 && e.button !== 1) return;
    canvas.setPointerCapture(e.pointerId);
    const mp = eventToWorld(e);
    const ppm = basePpm * cam.zoom;

    if (e.button === 1 || e.shiftKey) {
      drag = { mode: 'pan', startX: e.clientX, startY: e.clientY, camX: cam.x, camY: cam.y };
      canvas.style.cursor = 'grabbing';
      return;
    }

    const sel = findObstacle(selectedId);
    if (sel) {
      const hp = handlePositions(sel);
      const tol = 11 / ppm;
      if (dist2(mp, hp.rotate) <= tol * tol) {
        drag = {
          mode: 'rotate', id: sel.id, center: { x: sel.x, y: sel.y },
          startAngle: Math.atan2(mp.y - sel.y, mp.x - sel.x), initAngle: sel.angle,
        };
        canvas.style.cursor = 'grabbing';
        return;
      }
      for (let i = 0; i < 4; i++) {
        if (dist2(mp, hp.corners[i]) <= tol * tol) {
          drag = { mode: 'resize', id: sel.id, fixed: hp.corners[(i + 2) % 4], angle: sel.angle };
          canvas.style.cursor = 'nwse-resize';
          return;
        }
      }
    }

    let hit = null;
    const cp = carPieces();
    if (G.pointInConvex(mp, G.rectCorners(cp.body.cx, cp.body.cy, cp.body.w, cp.body.h, cp.body.angle))) {
      selectObstacle(null);
      drag = { mode: 'car', offX: mp.x - car.x, offY: mp.y - car.y };
      car.v = 0;
      canvas.style.cursor = 'grabbing';
      return;
    }
    for (let i = obstacles.length - 1; i >= 0; i--) {
      const o = obstacles[i];
      if (G.pointInConvex(mp, G.rectCorners(o.x, o.y, o.w, o.h, o.angle))) {
        hit = o;
        break;
      }
    }
    if (hit) {
      selectObstacle(hit.id, { scroll: true });
      drag = { mode: 'move', id: hit.id, offX: mp.x - hit.x, offY: mp.y - hit.y };
      canvas.style.cursor = 'grabbing';
      return;
    }

    selectObstacle(null);
    drag = { mode: 'pan', startX: e.clientX, startY: e.clientY, camX: cam.x, camY: cam.y };
    canvas.style.cursor = 'grabbing';
  });

  canvas.addEventListener('pointermove', (e) => {
    if (!drag) {
      updateCursor(e);
      return;
    }
    const ppm = basePpm * cam.zoom;
    if (drag.mode === 'pan') {
      cam.x = drag.camX - (e.clientX - drag.startX) / ppm;
      cam.y = drag.camY - (e.clientY - drag.startY) / ppm;
      invalidate();
      return;
    }
    const mp = eventToWorld(e);
    if (drag.mode === 'car') {
      car.x = mp.x - drag.offX;
      car.y = mp.y - drag.offY;
      invalidate();
      return;
    }
    const obs = findObstacle(drag.id);
    if (!obs) {
      drag = null;
      return;
    }
    if (drag.mode === 'move') {
      obs.x = mp.x - drag.offX;
      obs.y = mp.y - drag.offY;
    } else if (drag.mode === 'rotate') {
      const ang = Math.atan2(mp.y - drag.center.y, mp.x - drag.center.x);
      obs.angle = G.wrapPi(drag.initAngle + (ang - drag.startAngle));
    } else if (drag.mode === 'resize') {
      const ux = Math.cos(drag.angle), uy = Math.sin(drag.angle);
      const vx = -Math.sin(drag.angle), vy = Math.cos(drag.angle);
      const dx = mp.x - drag.fixed.x, dy = mp.y - drag.fixed.y;
      const du = dx * ux + dy * uy;
      const dv = dx * vx + dy * vy;
      const su = du >= 0 ? 1 : -1;
      const sv = dv >= 0 ? 1 : -1;
      const nw = Math.max(MIN_OBSTACLE_SIZE, Math.abs(du));
      const nh = Math.max(MIN_OBSTACLE_SIZE, Math.abs(dv));
      obs.w = nw;
      obs.h = nh;
      obs.x = drag.fixed.x + ux * su * nw / 2 + vx * sv * nh / 2;
      obs.y = drag.fixed.y + uy * su * nw / 2 + vy * sv * nh / 2;
    }
    syncObstacleRow(obs, false);
    invalidate();
  });

  function endDrag(e) {
    if (!drag) return;
    drag = null;
    if (e && typeof e.clientX === 'number') updateCursor(e);
    else canvas.style.cursor = 'default';
  }

  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', () => {
    drag = null;
    canvas.style.cursor = 'default';
  });

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    let dy = e.deltaY;
    if (e.deltaMode === 1) dy *= 16;
    else if (e.deltaMode === 2) dy *= cssH;
    const rect = canvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const oldPpm = basePpm * cam.zoom;
    const wx = cam.x + (mx - cssW / 2) / oldPpm;
    const wy = cam.y + (my - cssH / 2) / oldPpm;
    cam.zoom = clamp(cam.zoom * Math.exp(-dy * 0.0012), 0.35, 8);
    const newPpm = basePpm * cam.zoom;
    cam.x = wx - (mx - cssW / 2) / newPpm;
    cam.y = wy - (my - cssH / 2) / newPpm;
    invalidate();
  }, { passive: false });

  // ---------------------------------------------------------------------------
  // Отрисовка
  // ---------------------------------------------------------------------------

  function strokePiece(piece, fill, stroke, lw) {
    const corners = G.rectCorners(piece.cx, piece.cy, piece.w, piece.h, piece.angle);
    ctx.beginPath();
    ctx.moveTo(corners[0].x, corners[0].y);
    for (let i = 1; i < corners.length; i++) ctx.lineTo(corners[i].x, corners[i].y);
    ctx.closePath();
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = lw;
    ctx.strokeStyle = stroke;
    ctx.stroke();
  }

  function drawGrid(view, ppm) {
    const steps = [1, 2, 5, 10, 25, 50, 100, 250, 500];
    let step = steps[steps.length - 1];
    for (const s of steps) {
      if (s * ppm >= 22) { step = s; break; }
    }
    const kx0 = Math.floor(view.xMin / step);
    const kx1 = Math.ceil(view.xMax / step);
    const ky0 = Math.floor(view.yMin / step);
    const ky1 = Math.ceil(view.yMax / step);
    const lw = 1 / ppm;

    ctx.lineWidth = lw;
    ctx.strokeStyle = COLORS.gridMinor;
    ctx.beginPath();
    for (let k = kx0; k <= kx1; k++) {
      if (k % 5 === 0) continue;
      const x = k * step;
      ctx.moveTo(x, view.yMin);
      ctx.lineTo(x, view.yMax);
    }
    for (let k = ky0; k <= ky1; k++) {
      if (k % 5 === 0) continue;
      const y = k * step;
      ctx.moveTo(view.xMin, y);
      ctx.lineTo(view.xMax, y);
    }
    ctx.stroke();

    ctx.strokeStyle = COLORS.gridMajor;
    ctx.beginPath();
    for (let k = kx0; k <= kx1; k++) {
      if (k % 5 !== 0) continue;
      const x = k * step;
      ctx.moveTo(x, view.yMin);
      ctx.lineTo(x, view.yMax);
    }
    for (let k = ky0; k <= ky1; k++) {
      if (k % 5 !== 0) continue;
      const y = k * step;
      ctx.moveTo(view.xMin, y);
      ctx.lineTo(view.xMax, y);
    }
    ctx.stroke();

    ctx.strokeStyle = COLORS.axis;
    ctx.beginPath();
    if (view.xMin <= 0 && view.xMax >= 0) {
      ctx.moveTo(0, view.yMin);
      ctx.lineTo(0, view.yMax);
    }
    if (view.yMin <= 0 && view.yMax >= 0) {
      ctx.moveTo(view.xMin, 0);
      ctx.lineTo(view.xMax, 0);
    }
    ctx.stroke();
  }

  function drawObstacles(hitIds, ppm) {
    const lwNorm = 1.5 / ppm;
    const lwSel = 2.5 / ppm;
    for (const o of obstacles) {
      const corners = G.rectCorners(o.x, o.y, o.w, o.h, o.angle);
      ctx.beginPath();
      ctx.moveTo(corners[0].x, corners[0].y);
      for (let i = 1; i < corners.length; i++) ctx.lineTo(corners[i].x, corners[i].y);
      ctx.closePath();
      ctx.fillStyle = COLORS.obstacleFill;
      ctx.fill();
      const selected = o.id === selectedId;
      const hit = hitIds.has(o.id);
      ctx.lineWidth = (selected || hit) ? lwSel : lwNorm;
      ctx.strokeStyle = hit ? COLORS.obstacleHit : selected ? COLORS.obstacleSelected : COLORS.obstacleStroke;
      ctx.stroke();

      if (o.name) {
        const fs = clamp(Math.min(o.w, o.h) * 0.45, 0.18, 0.5);
        if (fs * ppm >= 7) {
          ctx.save();
          ctx.translate(o.x, o.y);
          ctx.rotate(o.angle);
          ctx.font = '600 ' + fs + 'px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif';
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillStyle = COLORS.label;
          ctx.fillText(o.name, 0, 0, Math.max(0.05, o.w - 0.15));
          ctx.restore();
        }
      }
    }
  }

  function fillPlan(plan, group, color) {
    if (plan.mode === 'none') return;
    ctx.fillStyle = color;
    if (plan.mode === 'straight') {
      ctx.beginPath();
      for (const poly of plan.polygons) {
        if (poly.length < 3) continue;
        ctx.moveTo(poly[0].x, poly[0].y);
        for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i].x, poly[i].y);
        ctx.closePath();
      }
      ctx.fill('nonzero');
    } else if (plan.mode === 'annuli') {
      const c = plan.icr;
      ctx.beginPath();
      for (const a of plan.annuli) {
        ctx.moveTo(c.x + a.rMax, c.y);
        ctx.arc(c.x, c.y, a.rMax, 0, TAU);
        if (a.rMin > 1e-6) {
          ctx.moveTo(c.x + a.rMin, c.y);
          ctx.arc(c.x, c.y, a.rMin, 0, TAU, true);
        }
      }
      ctx.fill('evenodd');
    } else if (plan.mode === 'sampled') {
      const c = plan.icr;
      const baseCorners = group.map((p) => G.rectCorners(p.cx, p.cy, p.w, p.h, p.angle));
      ctx.beginPath();
      for (const phi of plan.offsets) {
        const cs = Math.cos(phi);
        const sn = Math.sin(phi);
        for (const corners of baseCorners) {
          for (let i = 0; i < corners.length; i++) {
            const p = corners[i];
            const dx = p.x - c.x;
            const dy = p.y - c.y;
            const x = c.x + dx * cs - dy * sn;
            const y = c.y + dx * sn + dy * cs;
            if (i === 0) ctx.moveTo(x, y);
            else ctx.lineTo(x, y);
          }
          ctx.closePath();
        }
      }
      ctx.fill('nonzero');
    }
  }

  function drawTrajectories(pieces, view, ppm) {
    const icr = G.icrOf({ x: car.x, y: car.y, theta: car.theta }, car.wheelbase, pieces.delta);
    const opts = {
      heading: car.theta,
      straightHalfLength: STRAIGHT_D,
      step: SWEEP_STEP,
      maxSamples: MAX_SAMPLES,
      analyticMaxR: Math.max(50, 60000 / (ppm * dpr)),
    };
    const groups = [
      { pieces: pieces.bodyGroup, color: COLORS.bodyTraj },
      { pieces: pieces.rearGroup, color: COLORS.rearTraj },
      { pieces: pieces.frontGroup, color: COLORS.frontTraj },
    ];
    for (const g of groups) {
      const plan = G.planTrajectory(g.pieces, icr, view, opts);
      fillPlan(plan, g.pieces, g.color);
    }
  }

  function drawCar(pieces, ppm) {
    const lw = 1.5 / ppm;
    strokePiece(pieces.body, COLORS.carBody, COLORS.carStroke, lw);
    strokePiece(pieces.mirrorL, COLORS.carBody, COLORS.carStroke, lw);
    strokePiece(pieces.mirrorR, COLORS.carBody, COLORS.carStroke, lw);

    ctx.lineWidth = 1 / ppm;
    ctx.beginPath();
    ctx.moveTo(pieces.rearL.cx, pieces.rearL.cy);
    ctx.lineTo(pieces.rearR.cx, pieces.rearR.cy);
    ctx.strokeStyle = COLORS.rearWheelStroke;
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(pieces.frontL.cx, pieces.frontL.cy);
    ctx.lineTo(pieces.frontR.cx, pieces.frontR.cy);
    ctx.strokeStyle = COLORS.frontWheelStroke;
    ctx.stroke();

    for (const w of pieces.rearGroup) {
      strokePiece(w, COLORS.rearWheel, COLORS.rearWheelStroke, 1.2 / ppm);
    }
    for (const w of pieces.frontGroup) {
      strokePiece(w, COLORS.frontWheel, COLORS.frontWheelStroke, 1.2 / ppm);
    }
  }

  function drawCollisions(hitPolys, ppm) {
    if (hitPolys.length === 0) return;
    ctx.fillStyle = COLORS.collisionFill;
    ctx.strokeStyle = COLORS.collisionStroke;
    ctx.lineWidth = 1.5 / ppm;
    for (const poly of hitPolys) {
      if (poly.length < 3) continue;
      ctx.beginPath();
      ctx.moveTo(poly[0].x, poly[0].y);
      for (let i = 1; i < poly.length; i++) ctx.lineTo(poly[i].x, poly[i].y);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
  }

  function drawHandles(ppm) {
    const sel = findObstacle(selectedId);
    if (!sel) return;
    const hp = handlePositions(sel);
    const r = 6 / ppm;
    const c = Math.cos(sel.angle);
    const s = Math.sin(sel.angle);
    const topMid = { x: sel.x + (sel.h / 2) * s, y: sel.y - (sel.h / 2) * c };
    ctx.beginPath();
    ctx.moveTo(topMid.x, topMid.y);
    ctx.lineTo(hp.rotate.x, hp.rotate.y);
    ctx.strokeStyle = COLORS.obstacleSelected;
    ctx.lineWidth = 1.5 / ppm;
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(hp.rotate.x, hp.rotate.y, r, 0, TAU);
    ctx.fillStyle = COLORS.obstacleSelected;
    ctx.fill();

    for (const p of hp.corners) {
      ctx.beginPath();
      ctx.rect(p.x - r, p.y - r, r * 2, r * 2);
      ctx.fillStyle = '#f8fafc';
      ctx.fill();
      ctx.strokeStyle = COLORS.obstacleSelected;
      ctx.lineWidth = 1.5 / ppm;
      ctx.stroke();
    }
  }

  function closestPtOnSeg(p1, p2, p) {
    const dx = p2.x - p1.x, dy = p2.y - p1.y;
    const len2 = dx * dx + dy * dy;
    if (len2 < 1e-12) return { x: p1.x, y: p1.y };
    const t = clamp(((p.x - p1.x) * dx + (p.y - p1.y) * dy) / len2, 0, 1);
    return { x: p1.x + t * dx, y: p1.y + t * dy };
  }

  function segSegClosest(a1, a2, b1, b2) {
    let best = Infinity, pa = a1, pb = b1;
    const tryPair = (p, q) => {
      const d = Math.hypot(p.x - q.x, p.y - q.y);
      if (d < best) { best = d; pa = p; pb = q; }
    };
    for (const ap of [a1, a2]) { const bp = closestPtOnSeg(b1, b2, ap); tryPair(ap, bp); }
    for (const bp of [b1, b2]) { const ap = closestPtOnSeg(a1, a2, bp); tryPair(ap, bp); }
    return { dist: best, pa, pb };
  }

  function sideToPolyClosest(s1, s2, poly) {
    let best = Infinity, bpa = s1, bpb = poly[0];
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const r = segSegClosest(s1, s2, poly[i], poly[(i + 1) % n]);
      if (r.dist < best) { best = r.dist; bpa = r.pa; bpb = r.pb; }
    }
    return { dist: best, pa: bpa, pb: bpb };
  }

  const SENSOR_RANGE = 2;

  function drawProximitySensors(pieces, ppm) {
    if (obstacles.length === 0) return;
    const bc = G.rectCorners(pieces.body.cx, pieces.body.cy, pieces.body.w, pieces.body.h, pieces.body.angle);
    // bc порядок: [rear-left, front-left, front-right, rear-right]
    const sides = [
      [bc[1], bc[2]],
      [bc[2], bc[3]],
      [bc[3], bc[0]],
      [bc[0], bc[1]],
    ];
    for (const [s1, s2] of sides) {
      let bestDist = Infinity, bestPa = null, bestPb = null;
      for (const obs of obstacles) {
        const oc = G.rectCorners(obs.x, obs.y, obs.w, obs.h, obs.angle);
        const r = sideToPolyClosest(s1, s2, oc);
        if (r.dist < bestDist) { bestDist = r.dist; bestPa = r.pa; bestPb = r.pb; }
      }
      if (bestDist > SENSOR_RANGE) continue;

      ctx.save();
      ctx.strokeStyle = 'rgba(251, 191, 36, 0.8)';
      ctx.lineWidth = 1.5 / ppm;
      ctx.setLineDash([3 / ppm, 3 / ppm]);
      ctx.beginPath();
      ctx.moveTo(bestPa.x, bestPa.y);
      ctx.lineTo(bestPb.x, bestPb.y);
      ctx.stroke();
      ctx.setLineDash([]);

      const mx = (bestPa.x + bestPb.x) / 2;
      const my = (bestPa.y + bestPb.y) / 2;
      const label = bestDist.toFixed(1) + ' м';
      const fs = clamp(14 / ppm, 0.18, 0.45);
      if (fs * ppm >= 7) {
        ctx.font = '600 ' + fs + 'px system-ui, -apple-system, "Segoe UI", Roboto, sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        const tw = ctx.measureText(label).width;
        const pad = fs * 0.35;
        ctx.fillStyle = 'rgba(11, 18, 32, 0.78)';
        ctx.fillRect(mx - tw / 2 - pad, my - fs / 2 - pad, tw + pad * 2, fs + pad * 2);
        ctx.fillStyle = 'rgba(251, 191, 36, 0.95)';
        ctx.fillText(label, mx, my);
      }
      ctx.restore();
    }
  }

  function drawRearGuideLines(pieces, ppm) {
    const bc = G.rectCorners(pieces.body.cx, pieces.body.cy, pieces.body.w, pieces.body.h, pieces.body.angle);
    // bc[0] = rear-left, bc[3] = rear-right
    const rearLeft = bc[0];
    const rearRight = bc[3];
    const bx = -Math.cos(car.theta);
    const by = -Math.sin(car.theta);
    const D = 500;

    ctx.save();
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.40)';
    ctx.lineWidth = 1 / ppm;
    ctx.setLineDash([4 / ppm, 4 / ppm]);
    ctx.beginPath();
    ctx.moveTo(rearLeft.x, rearLeft.y);
    ctx.lineTo(rearLeft.x + bx * D, rearLeft.y + by * D);
    ctx.moveTo(rearRight.x, rearRight.y);
    ctx.lineTo(rearRight.x + bx * D, rearRight.y + by * D);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
  }

  function render() {
    const ppm = basePpm * cam.zoom;
    const pieces = carPieces();

    const hitPolys = [];
    const hitIds = new Set();
    for (const obs of obstacles) {
      const oc = G.rectCorners(obs.x, obs.y, obs.w, obs.h, obs.angle);
      for (const piece of pieces.bodyGroup) {
        const inter = G.clipConvex(
          G.rectCorners(piece.cx, piece.cy, piece.w, piece.h, piece.angle), oc
        );
        if (inter.length >= 3 && Math.abs(G.polygonArea(inter)) > 1e-6) {
          hitPolys.push(inter);
          hitIds.add(obs.id);
        }
      }
    }

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = COLORS.bg;
    ctx.fillRect(0, 0, cssW, cssH);

    ctx.setTransform(
      ppm * dpr, 0, 0, ppm * dpr,
      dpr * (cssW / 2 - cam.x * ppm), dpr * (cssH / 2 - cam.y * ppm)
    );
    const view = {
      xMin: cam.x - cssW / (2 * ppm),
      xMax: cam.x + cssW / (2 * ppm),
      yMin: cam.y - cssH / (2 * ppm),
      yMax: cam.y + cssH / (2 * ppm),
    };

    drawGrid(view, ppm);
    drawObstacles(hitIds, ppm);
    drawTrajectories(pieces, view, ppm);
    drawRearGuideLines(pieces, ppm);
    drawCar(pieces, ppm);
    drawProximitySensors(pieces, ppm);
    drawCollisions(hitPolys, ppm);
    drawHandles(ppm);

    collisionBadge.hidden = hitPolys.length === 0;
    syncSteering();
    syncReadouts();
  }

  // ---------------------------------------------------------------------------
  // Главный цикл
  // ---------------------------------------------------------------------------

  let lastTime = performance.now();

  function frame(now) {
    const dt = Math.min(0.05, Math.max(0, (now - lastTime) / 1000));
    lastTime = now;
    if (stepPhysics(dt)) dirty = true;
    if (dirty) {
      dirty = false;
      render();
    }
    requestAnimationFrame(frame);
  }

  renderObstacleList();
  initPresets();
  resize();
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(resize).observe(stage);
  }
  window.addEventListener('resize', resize);
  requestAnimationFrame(frame);
})();
