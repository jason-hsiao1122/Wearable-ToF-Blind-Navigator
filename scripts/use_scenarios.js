/* Realistic-use scenarios for the head-worn TF-Luna gimbal (worn on a cap/head band, 2026-12-04).
   World: x forward along the route, y left, z up, metres; floor at z = 0 where the walk starts.
   Everything here is a simulation model with design assumptions; it does not replace bench data. */
const UseScenarios = (() => {
  const node = typeof module !== 'undefined' && typeof window === 'undefined';
  const PipelineV3 = node ? require('./pipeline_v3.js') : globalThis.PipelineV3;
  const Baseline = node ? require('./walking_scene_detection.js') : globalThis.WalkingSceneDetection;
  const DEG = Math.PI / 180;
  const clamp = (x, a, b) => Math.min(Math.max(x, a), b);

  /* ---------- Model constants (design assumptions, label them as such in reports) ---------- */
  const MODEL = {
    standS: 3.0, rampS: 0.6, tailS: 0.4,
    userHeightM: 1.70, sensorHeightM: 1.60,   // head-worn: gimbal pivot (tilt/pan axis crossing) ~10 cm below the crown
    // Beam origin vs. the pivot (TF-Luna front-face centre at theta 90): v2 carrier (2026-12-05) = PipelineV3
    // SENSOR_FWD_M / SENSOR_UP_M, turning with tilt and pan; 0, 0 = v1 carrier (sensor on the tilt axis).
    // The pipeline is given the same values (the firmware knows its own carrier).
    sensorFwdM: PipelineV3.SENSOR_FWD_M, sensorUpM: PipelineV3.SENSOR_UP_M,
    // Gait: step length grows with cadence f (steps/s): L = h * (strideB * f + strideA), solved for the walking
    // speed v = L * f (1.70 m user: 0.6 m/s -> 1.49 steps/s, 0.40 m; 1.2 m/s -> 1.84 steps/s, 0.65 m). Each
    // simulated user differs by +/- strideUserSpread. stepLengthTrueM fixes the step length instead (null = model).
    stepLengthTrueM: null, strideA: -0.39, strideB: 0.42, strideUserSpread: 0.10,
    // Head motion (the device turns with the head): yaw glances and look-down / look-up, about a neck pivot.
    headMotion: true, glanceMeanS: 5.0, glanceMinDeg: 20, glanceMaxDeg: 70, headPeakMinDps: 120, headPeakMaxDps: 280,
    glanceHoldMinS: 0.4, glanceHoldMaxS: 1.5, lookDownMeanS: 8.0, lookDownMinDeg: 15, lookDownMaxDeg: 40,
    lookUpShare: 0.25, lookUpMinDeg: 10, lookUpMaxDeg: 20, neckFwdM: 0.08, neckUpM: 0.15,
    // Cap mount: the gimbal on a cap tilts nose-down by an angle that differs every time it is put on
    // (uniform capPitchMinDeg..capPitchMaxDeg per run, or capPitchDownDeg if set) and slips by up to
    // +/- capSlipDeg during the walk. The pipeline is NOT told any of these angles.
    capPitchDownDeg: null, capPitchMinDeg: 5, capPitchMaxDeg: 25, capSlipDeg: 3,
    reactionS: 0.8, decelMps2: 1.5,          // user stop model for the lead-time requirement
    contactM: 0.15,                          // body-front/obstacle margin that counts as contact
    tfRateHz: 100, tfLatencyS: 0.010, tfFovDeg: 2.0, tfMinM: 0.20, tfMaxM: 8.0, tfMinStrength: 100,
    // Beam self-occlusion by the printed gimbal: a beam pointing more than selfOccDownDeg below the device's
    // horizontal (firmware theta > 90 + this; firmware +theta = down) hits the own turntable/base a few cm away,
    // inside the TF-Luna 0.2 m blind zone -> invalid. null = off. CAD (cad/check_beam_self_occlusion.py, CAD theta
    // has the opposite sign): v1 carrier centre ray clear down to 39 deg, whole front face down to 25 deg;
    // v2 carrier (default) whole front face clear down to 77 deg (firmware theta <= 167), i.e. never inside the
    // theta 30..150 envelope.
    selfOccDownDeg: 77,
    tfStrengthK: 7200, tfNoiseM: 0.02,
    servoTauS: 0.035, servoTauSpreadS: 0.003, servoCalSigmaDeg: 0.8, phiZeroSigmaDeg: 1.5,
    imuRateHz: 200, gyroBiasDps: 2.5, gyroNoiseDps: 0.08, accelBiasCalG: 0.006, accelBiasUncalG: 0.03,
    accelNoiseG: 0.004, mountPitchSigmaDeg: 2.0, mountRollSigmaDeg: 1.5,
    gyroScaleErr: 0.02,        // per-axis sensitivity error (MPU-6050 datasheet tolerance is +/-3%)
    gyroBiasWalkDps: 0.003,    // bias random walk, deg/s per sqrt(s) (slow drift after the start-up estimate)
    tickHz: 50, truthHz: 20, maxWaitS: 20,
    // Extra standing time after the device is ready, uniform 0..startJitterS per run (2026-12-06; 0 = old behaviour).
    startJitterS: 3.0,
    // Closed-loop user (bypass scenarios). Perceived cue azimuth error depends on the audio rendering:
    // design assumptions to be replaced by the listening test (scripts/listening_test.html).
    azSigmaOldDeg: 25, azSigmaNewDeg: 12, veerOffsetM: 0.6, laneLimitM: 0.7, veerSpeedMps: 0.35,
    lateralAccelMps2: 1.0, fwdAccelMps2: 1.0, urgentPauseS: 1.0, maxUrgentStops: 3, bodyRadiusM: 0.22, clearResumeS: 1.0,
  };

  /* ---------- Random ---------- */
  function rng(seed) {
    let a = seed >>> 0;
    const u = () => { a = (a + 0x6D2B79F5) >>> 0; let t = a; t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61); return ((t ^ (t >>> 14)) >>> 0) / 4294967296; };
    const n = () => Math.sqrt(-2 * Math.log(u() + 1e-12)) * Math.cos(2 * Math.PI * u());
    return { u, n, sym: s => (2 * u() - 1) * s };
  }

  /* ---------- Geometry ---------- */
  const box = (min, max, kind, extra = {}) => ({ min, max, kind, refl: 0.5, ...extra });

  function corridor({ x0 = -1, x1 = 14, half = 1.0, height = 2.6, ceiling = true, endWall = true, floorTo = x1 }) {
    const b = [
      box([-2, -half - 0.2, -0.2], [floorTo, half + 0.2, 0], 'floor', { refl: 0.35 }),
      box([x0, half, 0], [x1, half + 0.1, height], 'wall', { refl: 0.8 }),
      box([x0, -half - 0.1, 0], [x1, -half, height], 'wall', { refl: 0.8 }),
      box([x0 - 0.1, -half, 0], [x0, half, height], 'wall', { refl: 0.8 }),
    ];
    if (endWall) b.push(box([x1, -half, -1], [x1 + 0.1, half, height], 'wall', { refl: 0.8 }));
    if (ceiling) b.push(box([x0, -half, height], [x1, half, height + 0.1], 'ceiling', { refl: 0.8 }));
    return b;
  }

  function personBoxes(x, y, t, speed) {
    const stride = speed ? 0.17 * Math.sin(t * speed * 2 * Math.PI / 0.8) : 0;
    const b = (dx, dy, hd, hw, z0, z1) => box([x + dx - hd, y + dy - hw, z0], [x + dx + hd, y + dy + hw, z1],
      'obstacle', { refl: 0.4, target: true });
    return [b(0, 0, 0.14, 0.20, 0.83, 1.48), b(0, 0, 0.10, 0.10, 1.46, 1.72),
      b(stride, -0.10, 0.09, 0.075, 0, 0.87), b(-stride, 0.10, 0.09, 0.075, 0, 0.87),
      b(-stride * 0.6, -0.23, 0.07, 0.05, 0.86, 1.42), b(stride * 0.6, 0.23, 0.07, 0.05, 0.86, 1.42)];
  }

  const straight = s => ({ x: s, y: 0, heading: 0 });

  /* Navigation loop: rectangle W x H (corners rounded, radius R), counter-clockwise, `laps` times.
     Starts at (0,0) heading +x. Used to measure dead-reckoning drift and wall/post anchoring. */
  const LOOP = { W: 8, H: 5, R: 0.8, laps: 2 };
  const loopLen = () => 2 * (LOOP.W + LOOP.H) - 8 * LOOP.R + 2 * Math.PI * LOOP.R;
  function loopPath(s) {
    const { W, H, R } = LOOP, sides = [W - 2 * R, H - 2 * R, W - 2 * R, H - 2 * R], arc = R * Math.PI / 2;
    let u = ((s % loopLen()) + loopLen()) % loopLen();
    // Start a quarter of the first side before the first corner... simpler: start at (R,0) on the bottom side.
    let x = R, y = 0, hd = 0;
    for (let k = 0; k < 4; ++k) {
      const L = sides[k];
      if (u <= L) return { x: x + u * Math.cos(hd), y: y + u * Math.sin(hd), heading: hd };
      x += L * Math.cos(hd); y += L * Math.sin(hd); u -= L;
      if (u <= arc) {  // left turn
        const a = u / R, cx = x - R * Math.sin(hd), cy = y + R * Math.cos(hd);
        return { x: cx + R * Math.sin(hd + a), y: cy - R * Math.cos(hd + a), heading: hd + a };
      }
      const cx = x - R * Math.sin(hd), cy = y + R * Math.cos(hd);
      hd += Math.PI / 2; x = cx + R * Math.sin(hd); y = cy - R * Math.cos(hd); u -= arc;
    }
    return { x, y, heading: hd };
  }
  const loopPathRel = s => { const p = loopPath(s), p0 = loopPath(0); return { x: p.x - p0.x, y: p.y - p0.y, heading: p.heading }; };
  // Geometry in the walk frame (start = origin, initial heading +x): the rectangle spans x -R..W-R, y 0..H.
  function loopCorridor() {
    const x0 = -LOOP.R, x1 = LOOP.W - LOOP.R, y0 = 0, y1 = LOOP.H, w = 1.0, h = 2.6, t = 0.1;
    return [
      box([x0 - 3, y0 - 3, -0.2], [x1 + 3, y1 + 3, 0], 'floor', { refl: 0.35 }),
      // outer walls
      box([x0 - w - t, y0 - w - t, 0], [x1 + w + t, y0 - w, h], 'wall', { refl: 0.8 }),
      box([x0 - w - t, y1 + w, 0], [x1 + w + t, y1 + w + t, h], 'wall', { refl: 0.8 }),
      box([x0 - w - t, y0 - w, 0], [x0 - w, y1 + w, h], 'wall', { refl: 0.8 }),
      box([x1 + w, y0 - w, 0], [x1 + w + t, y1 + w, h], 'wall', { refl: 0.8 }),
      // inner block
      box([x0 + w, y0 + w, 0], [x1 - w, y1 - w, h], 'wall', { refl: 0.8 }),
      box([x0 - w, y0 - w, h], [x1 + w, y1 + w, h + 0.1], 'ceiling', { refl: 0.8 }),
    ];
  }
  function loopPosts() {  // 10 cm bollards 1.0 m tall, 1.3 m outside the path, every ~3 m
    const out = [box([-LOOP.R - 4, -4, -0.2], [LOOP.W + 4, LOOP.H + 4, 0], 'floor', { refl: 0.3 })];
    const x0 = -LOOP.R, x1 = LOOP.W - LOOP.R, y0 = 0, y1 = LOOP.H, d = 1.3;
    const pts = [];
    for (let x = x0; x <= x1 + 1e-6; x += (x1 - x0) / 3) { pts.push([x, y0 - d]); pts.push([x, y1 + d]); }
    for (let y = y0 + (y1 - y0) / 2; y < y1; y += 10) { pts.push([x0 - d, y]); pts.push([x1 + d, y]); }
    for (const [x, y] of pts) out.push(box([x - 0.05, y - 0.05, 0], [x + 0.05, y + 0.05, 1.0], 'obstacle', { refl: 0.5 }));
    return out;
  }

  /* Each scenario: static boxes, optional dynamic(t), route path(s), walk length, flags. */
  const SCENARIOS = {
    clear: { name: '淨空走廊（量誤報與地面／牆／天花板判別）', walkM: 8.0, kind: 'clear',
      build: () => corridor({ x1: 14 }) },
    dead_end: { name: '走廊盡頭牆面', kind: 'target', walkM: 9.0,
      build: () => corridor({ x1: 7.0 }).map(b => b.min[0] === 7.0 ? { ...b, target: true } : b) },
    low_box: { name: '12 cm 低箱（腳邊）', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -0.2, 0], [6.35, 0.2, 0.12], 'obstacle', { refl: 0.5, target: true })] },
    backpack: { name: '地上背包 35 cm', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -0.15, 0], [6.25, 0.2, 0.35], 'obstacle', { refl: 0.3, target: true })] },
    head_beam: { name: '頭部高度橫桿 1.55–1.75 m（下方淨空）', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -1, 1.55], [6.2, 1, 1.75], 'obstacle', { refl: 0.6, target: true })] },
    table: { name: '桌面 0.72–0.75 m、細桌腳', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -0.4, 0.72], [6.8, 0.4, 0.75], 'obstacle', { refl: 0.5, target: true }),
        ...[[6, -0.4], [6, 0.36], [6.76, -0.4], [6.76, 0.36]].map(([x, y]) =>
          box([x, y, 0], [x + 0.04, y + 0.04, 0.72], 'obstacle', { refl: 0.5, target: true }))] },
    pole: { name: '5 cm 細柱', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, 0.05, 0], [6.05, 0.10, 2.6], 'obstacle', { refl: 0.5, target: true })] },
    person: { name: '迎面行人 0.6 m/s', kind: 'target', walkM: 9,
      build: () => corridor({}), dynamic: t => personBoxes(11 - 0.6 * t, 0.05, t, 0.6) },
    stairs_down: { name: '下樓梯（每階 17 cm）', kind: 'target', walkM: 9, drop: true,
      build: () => [...corridor({ floorTo: 6 }),
        box([6, -1.2, -0.4], [6.28, 1.2, -0.17], 'floor', { refl: 0.35, target: true }),
        box([6.28, -1.2, -0.6], [6.56, 1.2, -0.34], 'floor', { refl: 0.35, target: true }),
        box([6.56, -1.2, -0.8], [14, 1.2, -0.51], 'floor', { refl: 0.35, target: true })] },
    stairs_up: { name: '上樓梯（每階 17 cm）', kind: 'target', walkM: 9,
      build: () => [...corridor({}),
        box([6, -1, 0], [6.28, 1, 0.17], 'obstacle', { refl: 0.35, target: true }),
        box([6.28, -1, 0], [6.56, 1, 0.34], 'obstacle', { refl: 0.35, target: true }),
        box([6.56, -1, 0], [8, 1, 0.51], 'obstacle', { refl: 0.35, target: true })] },
    glass_door: { name: '玻璃門（全透明，最壞情況）', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -1, 0], [6.01, 1, 2.2], 'obstacle', { glass: true, target: true })] },
    black_bin: { name: '黑色垃圾桶 60 cm（反射率 8%）', kind: 'target', walkM: 9,
      build: () => [...corridor({}), box([6, -0.2, 0], [6.4, 0.2, 0.6], 'obstacle', { refl: 0.08, target: true })] },
    l_turn: { name: 'L 型走廊右轉', kind: 'clear', walkM: 9.5,
      build: () => [
        box([-2, -9, -0.2], [7, 1.2, 0], 'floor', { refl: 0.35 }),
        box([-1, 1, 0], [7.1, 1.1, 2.6], 'wall', { refl: 0.8 }),
        box([7, -9, 0], [7.1, 1, 2.6], 'wall', { refl: 0.8 }),
        box([-1, -1.1, 0], [5, -1, 2.6], 'wall', { refl: 0.8 }),
        box([4.9, -9, 0], [5, -1, 2.6], 'wall', { refl: 0.8 }),
        box([-1.1, -1, 0], [-1, 1, 2.6], 'wall', { refl: 0.8 }),
        box([-1, -9, 2.6], [7, 1, 2.7], 'ceiling', { refl: 0.8 })],
      path: s => {
        const s1 = 5.2, R = 0.8, arc = R * Math.PI / 2;
        if (s <= s1) return { x: s, y: 0, heading: 0 };
        if (s <= s1 + arc) { const a = (s - s1) / R; return { x: s1 + R * Math.sin(a), y: -R * (1 - Math.cos(a)), heading: -a }; }
        return { x: s1 + R, y: -R - (s - s1 - arc), heading: -Math.PI / 2 };
      } },
    outdoor: { name: '戶外開放空間＋日照，路樁 0.8 m', kind: 'target', walkM: 9, outdoor: true,
      build: () => [box([-5, -20, -0.2], [30, 20, 0], 'floor', { refl: 0.25 }),
        box([6, -0.06, 0], [6.12, 0.06, 0.8], 'obstacle', { refl: 0.4, target: true })] },
    tilted_mount: { name: '頭帶戴歪：前傾 8°、側傾 4°（淨空走廊）', kind: 'clear', walkM: 8,
      mountPitchDeg: -8, mountRollDeg: 4, build: () => corridor({}) },
    no_level_cal: { name: '未做水平校正（加速度偏移 0.03 g）', kind: 'clear', walkM: 8, uncalibrated: true,
      build: () => corridor({}) },
    // Bypass tests (closed-loop user): an obstacle the user must walk around, goal at 11 m.
    box_left: { name: '左側箱子（右側可通過）', kind: 'bypass', walkM: 11, freeSide: -1,
      build: () => [...corridor({ x1: 13 }), box([5, 0.0, 0], [5.5, 1.0, 0.7], 'obstacle', { refl: 0.5, target: true })] },
    box_left_mid: { name: '偏左箱子 y 0.1–0.7（右側可通過）', kind: 'bypass', walkM: 11, freeSide: -1,
      build: () => [...corridor({ x1: 13 }), box([5, 0.1, 0], [5.4, 0.7, 0.5], 'obstacle', { refl: 0.5, target: true })] },
    box_right_mid: { name: '偏右箱子 y −0.7 至 −0.1（左側可通過）', kind: 'bypass', walkM: 11, freeSide: 1,
      build: () => [...corridor({ x1: 13 }), box([5, -0.7, 0], [5.4, -0.1, 0.5], 'obstacle', { refl: 0.5, target: true })] },
    box_right: { name: '右側箱子（左側可通過）', kind: 'bypass', walkM: 11, freeSide: 1,
      build: () => [...corridor({ x1: 13 }), box([5, -1.0, 0], [5.5, 0.0, 0.7], 'obstacle', { refl: 0.5, target: true })] },
    pillar: { name: '走廊中央柱子 30 cm（兩側可通過）', kind: 'bypass', walkM: 11,
      build: () => [...corridor({ x1: 13 }), box([5, -0.15, 0], [5.3, 0.15, 2.0], 'obstacle', { refl: 0.5, target: true })] },
    slalom: { name: 'S 形：左箱再右箱', kind: 'bypass', walkM: 11,
      build: () => [...corridor({ x1: 13 }), box([4, 0.0, 0], [4.5, 1.0, 0.7], 'obstacle', { refl: 0.5, target: true }),
        box([7.5, -1.0, 0], [8, 0.0, 0.7], 'obstacle', { refl: 0.5, target: true })] },
    // Navigation drift tests: the same two-lap rectangle walk (~49 m) with walls, with posts only, and in the open.
    loop_walls: { name: '環形走廊兩圈（有牆，約 49 m）', kind: 'nav', walkM: 2 * loopLen(), path: loopPathRel, build: loopCorridor },
    loop_posts: { name: '戶外廣場兩圈（只有路樁，約 49 m）', kind: 'nav', walkM: 2 * loopLen(), path: loopPathRel, build: loopPosts },
    loop_open: { name: '空曠廣場兩圈（沒有任何地標，約 49 m）', kind: 'nav', walkM: 2 * loopLen(), path: loopPathRel,
      build: () => [box([-6, -5, -0.2], [12, 10, 0], 'floor', { refl: 0.3 })] },
  };

  /* ---------- Kinematics ---------- */
  function rotate([x, y, z], { yaw, pitch, roll }) {
    const left = y * Math.cos(roll) - z * Math.sin(roll), up = y * Math.sin(roll) + z * Math.cos(roll);
    const fwd = x * Math.cos(pitch) - up * Math.sin(pitch);
    return [fwd * Math.cos(yaw) - left * Math.sin(yaw), fwd * Math.sin(yaw) + left * Math.cos(yaw),
      x * Math.sin(pitch) + up * Math.cos(pitch)];
  }
  const transpose = R => [0, 1, 2].map(i => [0, 1, 2].map(j => R[j][i]));
  const mul = (A, B) => [0, 1, 2].map(i => [0, 1, 2].map(j => A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j]));
  const matrix = pose => { const c = [0, 1, 2].map(i => rotate([0, 1, 2].map(j => +(i === j)), pose)); return [0, 1, 2].map(r => c.map(col => col[r])); };

  /* Head motion: minimum-jerk excursions (out, hold, back) scheduled at random. Returns angle(t) in rad. */
  function excursions(R, meanGapS, pick, startS, endS) {
    const list = [];
    for (let t = startS + R.u() * meanGapS; t < endS; ) {
      const amp = pick();
      const peak = MODEL.headPeakMinDps + R.u() * (MODEL.headPeakMaxDps - MODEL.headPeakMinDps);
      const move = 1.875 * Math.abs(amp) / (peak * DEG);  // min-jerk peak speed = 1.875 A / T
      const hold = MODEL.glanceHoldMinS + R.u() * (MODEL.glanceHoldMaxS - MODEL.glanceHoldMinS);
      list.push({ t0: t, move, hold, amp });
      t += 2 * move + hold + -Math.log(R.u() + 1e-9) * meanGapS;
    }
    const mj = u => u <= 0 ? 0 : u >= 1 ? 1 : u ** 3 * (10 - 15 * u + 6 * u * u);
    return t => {
      for (const e of list) {
        const x = t - e.t0;
        if (x < 0) break;
        if (x < 2 * e.move + e.hold) return e.amp * (x < e.move ? mj(x / e.move) : x < e.move + e.hold ? 1 : 1 - mj((x - e.move - e.hold) / e.move));
      }
      return 0;
    };
  }

  function headMotion(R, endS) {
    if (!MODEL.headMotion) return { yaw: () => 0, pitch: () => 0 };
    const start = MODEL.standS + MODEL.rampS;  // the user stands still while the IMU bias settles
    const yaw = excursions(R, MODEL.glanceMeanS,
      () => (R.u() < 0.5 ? -1 : 1) * (MODEL.glanceMinDeg + R.u() * (MODEL.glanceMaxDeg - MODEL.glanceMinDeg)) * DEG, start, endS);
    const pitch = excursions(R, MODEL.lookDownMeanS, () => R.u() < MODEL.lookUpShare
      ? -(MODEL.lookUpMinDeg + R.u() * (MODEL.lookUpMaxDeg - MODEL.lookUpMinDeg)) * DEG   // nose up = negative pitch here
      : (MODEL.lookDownMinDeg + R.u() * (MODEL.lookDownMaxDeg - MODEL.lookDownMinDeg)) * DEG, start + 1.3, endS);
    return { yaw, pitch };
  }

  // start.t: when the user starts walking (set by the run loop when the device says it is ready;
  // defaults to MODEL.standS). Head motion is scheduled relative to that start.
  function makeWalker(sc, speed, mount, headAbs = { yaw: () => 0, pitch: () => 0 }, start = { t: MODEL.standS }) {
    const path = sc.path ?? straight;
    const { rampS, sensorHeightM } = MODEL;
    const stepLengthTrueM = mount.stepM;
    const head = { yaw: t => headAbs.yaw(t - (start.t - MODEL.standS)), pitch: t => headAbs.pitch(t - (start.t - MODEL.standS)) };
    let stopAt = Infinity;
    function distance(t) {
      const standS = start.t;
      const tt = Math.min(t, stopAt) - standS;
      if (tt <= 0) return 0;
      const u = tt / rampS;
      return Math.min(sc.walkM, u < 1 ? rampS * speed * u ** 3 * (1 - u / 2) : speed * (tt - rampS / 2));
    }
    function pose(t) {
      const standS = start.t;
      const s = distance(t), p = path(s);
      const blend = clamp(Math.min((t - standS) / rampS, (sc.walkM - s) * 3), 0, 1) * (Math.min(t, stopAt) === t ? 1 : 0);
      const ph = Math.PI * s / stepLengthTrueM, breathe = 0.3 * DEG * Math.sin(2 * Math.PI * 0.25 * t);
      const sway = 0.03 * Math.sin(ph) * blend;
      const hy = head.yaw(t), hp = head.pitch(t);
      const yaw = p.heading + 2 * DEG * Math.sin(ph) * blend + hy;
      // rotate() treats positive pitch as nose-up; head look-down (hp > 0) tilts the nose down.
      // Cap slip: the mount angle drifts linearly over the walk (not known to the pipeline).
      const slip = (mount.slip ?? 0) * clamp((t - standS) / Math.max(1, sc.walkM / Math.max(speed, 0.1)), 0, 1);
      const pitch = mount.pitch - slip + 1.5 * DEG * Math.sin(2 * ph + 0.5) * blend + breathe - hp;
      // Neck pivot: the sensor sits neckFwdM ahead of and neckUpM above it; rotating the head moves it.
      // Only head rotation relative to the neutral posture moves it (the cap mount angle does not):
      // sensorHeightM is the height measured while wearing the device with the head straight.
      const off = rotate([MODEL.neckFwdM, 0, MODEL.neckUpM], { yaw, pitch: pitch - mount.pitch + slip, roll: 0 });
      const off0 = rotate([MODEL.neckFwdM, 0, MODEL.neckUpM], { yaw: p.heading, pitch: 0, roll: 0 });
      return { position: [p.x - sway * Math.sin(p.heading) + off[0] - off0[0], p.y + sway * Math.cos(p.heading) + off[1] - off0[1],
        sensorHeightM + 0.022 * Math.sin(2 * ph) * blend + off[2] - off0[2]],
      yaw, pitch, roll: mount.roll + 2 * DEG * Math.sin(ph) * blend, s, heading: p.heading, headYaw: hy, headPitch: hp };
    }
    return { pose, distance, stop: t => { stopAt = Math.min(stopAt, t); }, get stopped() { return stopAt < Infinity; } };
  }

  /* Closed-loop walker: forward speed and lateral offset are states driven by the user model (advance()).
     pose(t) extrapolates the current state with constant acceleration (IMU finite differences use t +/- 2 ms). */
  function makeClosedWalker(sc, speed, mount, headAbs, start) {
    const path = sc.path ?? straight;
    const { rampS, sensorHeightM } = MODEL;
    const stepLengthTrueM = mount.stepM;
    const head = { yaw: t => headAbs.yaw(t - (start.t - MODEL.standS)), pitch: t => headAbs.pitch(t - (start.t - MODEL.standS)) };
    const st = { t: 0, s: 0, v: 0, a: 0, y: 0, vy: 0, ay: 0 };
    let halted = false;
    function at(t) {
      const d = t - st.t;
      return { s: Math.max(0, st.s + st.v * d + 0.5 * st.a * d * d), v: Math.max(0, st.v + st.a * d),
        y: st.y + st.vy * d + 0.5 * st.ay * d * d, vy: st.vy + st.ay * d };
    }
    function advance(t, dt, vTarget, yTarget) {
      const vT = halted || t < start.t ? 0 : vTarget;
      st.a = clamp((vT - st.v) / dt, -MODEL.decelMps2, MODEL.fwdAccelMps2);
      const vyT = clamp(2 * (yTarget - st.y), -MODEL.veerSpeedMps, MODEL.veerSpeedMps);
      st.ay = clamp((vyT - st.vy) / dt, -MODEL.lateralAccelMps2, MODEL.lateralAccelMps2);
      const n = at(t + dt);
      Object.assign(st, { t: t + dt, s: Math.min(n.s, sc.walkM + 1), v: n.v, y: n.y, vy: n.vy });
    }
    function pose(t) {
      const k = at(t), s = k.s, p = path(s);
      const blend = clamp(k.v / Math.max(0.1, speed), 0, 1);
      const ph = Math.PI * s / stepLengthTrueM, breathe = 0.3 * DEG * Math.sin(2 * Math.PI * 0.25 * t);
      const sway = 0.03 * Math.sin(ph) * blend;
      const veer = Math.atan2(k.vy, Math.max(k.v, 0.2));
      const hd = p.heading + veer;
      const hy = head.yaw(t), hp = head.pitch(t);
      const yaw = hd + 2 * DEG * Math.sin(ph) * blend + hy;
      const slip = (mount.slip ?? 0) * clamp((t - start.t) / Math.max(1, sc.walkM / Math.max(speed, 0.1)), 0, 1);
      const pitch = mount.pitch - slip + 1.5 * DEG * Math.sin(2 * ph + 0.5) * blend + breathe - hp;
      const off = rotate([MODEL.neckFwdM, 0, MODEL.neckUpM], { yaw, pitch: pitch - mount.pitch + slip, roll: 0 });
      const off0 = rotate([MODEL.neckFwdM, 0, MODEL.neckUpM], { yaw: hd, pitch: 0, roll: 0 });
      const lat = k.y + sway;
      return { position: [p.x - lat * Math.sin(p.heading) + off[0] - off0[0], p.y + lat * Math.cos(p.heading) + off[1] - off0[1],
        sensorHeightM + 0.022 * Math.sin(2 * ph) * blend + off[2] - off0[2]],
      yaw, pitch, roll: mount.roll + 2 * DEG * Math.sin(ph) * blend, s, heading: hd, headYaw: hy, headPitch: hp,
      body: [p.x - k.y * Math.sin(p.heading), p.y + k.y * Math.cos(p.heading)], lane: k.y, v: k.v };
    }
    return { pose, advance, closed: true, stop: () => { halted = true; }, get stopped() { return halted; }, get state() { return st; } };
  }

  // 2-D distance from a point to a box footprint.
  const boxDist2d = (x, y, b) => Math.hypot(Math.max(b.min[0] - x, 0, x - b.max[0]), Math.max(b.min[1] - y, 0, y - b.max[1]));

  function imuTruth(walker, t) {
    const h = 0.002;
    const P0 = walker.pose(t), Pm = walker.pose(t - h), Pp = walker.pose(t + h);
    const R = matrix(P0), Rt = transpose(R);
    const dR = mul(Rt, [0, 1, 2].map(i => [0, 1, 2].map(j => (matrix(Pp)[i][j] - matrix(Pm)[i][j]) / (2 * h))));
    const w = [dR[2][1], dR[0][2], dR[1][0]].map(v => v / DEG);
    const acc = [0, 1, 2].map(i => (Pp.position[i] - 2 * P0.position[i] + Pm.position[i]) / (h * h));
    acc[2] += 9.81;
    const f = [0, 1, 2].map(i => (Rt[i][0] * acc[0] + Rt[i][1] * acc[1] + Rt[i][2] * acc[2]) / 9.81);
    return { gyro: w, accel: f };
  }

  /* ---------- Scan trajectory: arduino/tf/foot_priority_geometry.h ---------- */
  function footPriority(elapsedS) {
    const u = elapsedS / 2.0;
    const phaseTime = u < 1 ? 2.0 * u ** 3 * (1 - 0.5 * u) : elapsedS - 1.0;
    const turns = phaseTime * 1.75 / Math.PI, lobe = Math.floor(turns), fraction = turns - lobe;
    const pass = lobe + Number(fraction >= 0.5);
    const sine = Math.sin(Math.min(fraction, 1 - fraction) * Math.PI);
    const width = lobe % 3 === 2 ? 60 : 35;
    const phi = sine * (21 + (width - 21) * sine * sine);
    const cos2 = 1 - sine * sine;
    return { thetaDeg: 90 + ([90, 170, 125, 30, 170, 90][pass % 6] - 90) * cos2 * Math.sqrt(cos2),
      phiDeg: lobe % 2 === 0 ? -phi : phi };
  }
  /* Proposed v3 "walking nod" scan: the fast servo nods in elevation, the slow stepper pans.
     Both axes are chains of half-sine lobes with one shared centre speed, so speed stays continuous
     when a lobe changes width. Mirrors arduino/tf/nod_scan_geometry.h. */
  const NOD = { panLobes: [-30, 30, -55, 30, -30, 55], panSpeedDps: 60,
    tiltCenterDeg: -12.5, tiltLobes: [42.5, -42.5, 42.5, -42.5, 42.5, -67.5], tiltSpeedDps: 190, rampS: 2.0 };
  function lobeChain(lobes, speed, tau) {
    const dur = lobes.map(a => Math.PI * Math.abs(a) / speed), cycle = dur.reduce((a, b) => a + b, 0);
    let x = ((tau % cycle) + cycle) % cycle, i = 0;
    while (x >= dur[i]) { x -= dur[i]; ++i; }
    return lobes[i] * Math.sin(Math.PI * x / dur[i]);
  }
  function nodScan(elapsedS) {
    const u = elapsedS / NOD.rampS;
    const tau = u < 1 ? NOD.rampS * u ** 3 * (1 - 0.5 * u) : elapsedS - 0.5 * NOD.rampS;
    const elevation = NOD.tiltCenterDeg * Math.min(1, u) + lobeChain(NOD.tiltLobes, NOD.tiltSpeedDps, tau);
    return { thetaDeg: 90 - elevation, phiDeg: lobeChain(NOD.panLobes, NOD.panSpeedDps, tau) };
  }
  /* Formal ESP32 scan (2026-12-04): the existing precessing rosette (arduino/tf/scan_geometry.h,
     Rosette::evaluate) inside a 60 deg cone (theta 30..150 = printed gimbal travel), at pi/2 rad/s
     with a 5 s smoothstep start, as rosettePhase()/rosetteAt() in arduino/tf/esp32_point_cloud.h. */
  const ROSETTE = { radiusDeg: 60, rateRadS: Math.PI / 2, rampS: 5,
    gamma: 2 - Math.sqrt(5), betaZero: Math.PI / 2 - (2 - Math.sqrt(5)) * Math.PI / 2 };
  function rosetteScan(elapsedS) {
    const u = elapsedS / ROSETTE.rampS;
    const tau = elapsedS <= 0 ? 0 : ROSETTE.rateRadS * (u < 1 ? ROSETTE.rampS * u ** 3 * (1 - 0.5 * u) : elapsedS - 0.5 * ROSETTE.rampS);
    const q = Math.asin(Math.max(-1, Math.min(1, 0.95 * Math.sin(tau)))) / Math.asin(0.95);
    const rho = ROSETTE.radiusDeg * Math.PI / 180 * (0.45 * q + 0.55 * q ** 3);
    const beta = ROSETTE.betaZero + ROSETTE.gamma * tau;
    const nx = Math.cos(rho), ny = Math.sin(rho) * Math.cos(beta), nz = Math.sin(rho) * Math.sin(beta);
    const R = ROSETTE.radiusDeg;
    const theta = Math.acos(Math.max(-1, Math.min(1, nz))) * 180 / Math.PI, phi = Math.atan2(ny, nx) * 180 / Math.PI;
    return { thetaDeg: Math.max(90 - R, Math.min(90 + R, theta)), phiDeg: Math.max(-R, Math.min(R, phi)) };
  }
  const SCANS = { foot: footPriority, nod: nodScan, rosette: rosetteScan };
  const STEPS_PER_DEG = 4320 / 360;
  const quantPhi = phi => Math.round(phi * STEPS_PER_DEG) / STEPS_PER_DEG;

  /* ---------- Ray casting ---------- */
  function boxDistance(o, d, { min, max }) {
    let enter = -Infinity, exit = Infinity, axis = -1, enterAxis = 0;
    for (let a = 0; a < 3; a++) {
      if (Math.abs(d[a]) < 1e-12) { if (o[a] < min[a] || o[a] > max[a]) return null; continue; }
      const t1 = (min[a] - o[a]) / d[a], t2 = (max[a] - o[a]) / d[a];
      const lo = Math.min(t1, t2);
      if (lo > enter) { enter = lo; enterAxis = a; }
      exit = Math.min(exit, Math.max(t1, t2));
    }
    axis = enterAxis;
    if (exit < Math.max(enter, 0) || enter < 0) return null;
    return { t: enter, axis };
  }

  function castRay(o, d, boxes) {
    let best = null;
    for (const b of boxes) {
      if (b.glass) continue;
      const hit = boxDistance(o, d, b);
      if (hit && (!best || hit.t < best.t)) best = { ...hit, box: b };
    }
    return best;
  }

  function perpendicularBasis(d) {
    const a = Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
    let u = [d[1] * a[2] - d[2] * a[1], d[2] * a[0] - d[0] * a[2], d[0] * a[1] - d[1] * a[0]];
    const n = Math.hypot(...u); u = u.map(v => v / n);
    const v = [d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0]];
    return [u, v];
  }

  function truthKind(b, z, floorHere) {
    if (b.kind === 'floor') return z < floorHere - 0.07 ? 'drop' : z > floorHere + 0.07 ? 'obstacle' : 'ground';
    return b.kind;
  }

  // TF-Luna: 2 deg footprint as five rays; report the nearest distance shared by >= 2 rays.
  function measure(o, d, boxes, R, outdoor, floorHere) {
    const [u, v] = perpendicularBasis(d), s = Math.tan(MODEL.tfFovDeg / 2 * DEG) * 0.8;
    const rays = [d, ...[[1, 0], [-1, 0], [0, 1], [0, -1]].map(([a, b]) => {
      const r = d.map((x, i) => x + s * (a * u[i] + b * v[i])); const n = Math.hypot(...r); return r.map(x => x / n); })];
    const hits = rays.map(r => castRay(o, r, boxes)).filter(Boolean).sort((a, b) => a.t - b.t);
    if (!hits.length) return { valid: false, reason: 'out_of_range', truth: 'none' };
    let pick = hits.find(h => hits.filter(k => k.t <= h.t + 0.10).length >= 2) ?? hits[Math.floor(hits.length / 2)];
    const normal = [0, 0, 0]; normal[pick.axis] = 1;
    const cosInc = Math.abs(d[pick.axis]);
    const strength = MODEL.tfStrengthK * pick.box.refl / (pick.t * pick.t) * Math.max(0.15, cosInc) * (outdoor ? 0.35 : 1);
    const noise = MODEL.tfNoiseM * (outdoor ? 2 : 1) * (pick.t > 3 ? pick.t / 3 : 1);
    const r = Math.round((pick.t + R.n() * noise) * 100) / 100;
    const z = o[2] + d[2] * pick.t;
    const truth = truthKind(pick.box, z, floorHere);
    if (r < MODEL.tfMinM) return { valid: false, reason: 'near_blind_zone', truth };
    if (r > MODEL.tfMaxM) return { valid: false, reason: 'out_of_range', truth };
    if (strength < MODEL.tfMinStrength) return { valid: false, reason: 'weak_signal', truth };
    return { valid: true, r, strength, truth, target: !!pick.box.target };
  }

  function floorZ(boxes, x, y) {
    let z = -Infinity;
    for (const b of boxes) if (b.kind === 'floor' && x >= b.min[0] && x <= b.max[0] && y >= b.min[1] && y <= b.max[1]) z = Math.max(z, b.max[2]);
    return z;
  }

  /* Ground truth: nearest hazard inside the walking corridor (|lateral| <= 0.30 m, body heights). */
  function segmentHitsRect(ax, ay, bx, by, b) {
    let t0 = 0, t1 = 1;
    const dx = bx - ax, dy = by - ay;
    for (const [p, q] of [[-dx, ax - b.min[0]], [dx, b.max[0] - ax], [-dy, ay - b.min[1]], [dy, b.max[1] - ay]]) {
      if (Math.abs(p) < 1e-12) { if (q < 0) return false; continue; }
      const r = q / p;
      if (p < 0) t0 = Math.max(t0, r); else t1 = Math.min(t1, r);
      if (t0 > t1) return false;
    }
    return true;
  }

  function truthHazard(boxes, pose, opts = {}) {
    const x = pose.position[0], y = pose.position[1], hd = pose.heading;
    const f = [Math.cos(hd), Math.sin(hd)], l = [-Math.sin(hd), Math.cos(hd)];
    const floorHere = floorZ(boxes, x, y);
    const lo = floorHere + 0.04, hi = floorHere + MODEL.userHeightM;
    const rel = boxes.filter(b => b.kind !== 'floor' && b.kind !== 'ceiling' && b.max[2] > lo && b.min[2] < hi &&
      (!opts.targetOnly || b.target));
    for (let d = 0; d <= 3.0; d += 0.05) {
      const cx = x + f[0] * d, cy = y + f[1] * d;
      const ax = cx - l[0] * 0.30, ay = cy - l[1] * 0.30, bx = cx + l[0] * 0.30, by = cy + l[1] * 0.30;
      for (const b of rel) if (segmentHitsRect(ax, ay, bx, by, b)) return { distance: d, kind: b.kind, target: !!b.target };
      for (const k of [-0.3, 0, 0.3]) {
        const fz = floorZ(boxes, cx + l[0] * k, cy + l[1] * k);
        if (fz < floorHere - 0.07 && (!opts.targetOnly || boxes.some(b => b.target && b.kind === 'floor')))
          return { distance: d, kind: 'drop', target: true };
      }
    }
    return { distance: Infinity, kind: null, target: false };
  }

  /* ---------- Baseline: current firmware (scan_scene.h + single cue, level-base assumption) ---------- */
  function createBaseline() {
    const classifier = Baseline.createClassifier();
    let cue = null;
    return {
      sample({ tRx, valid, r, thetaDeg, phiDeg }) {
        if (!valid) return null;
        const d = PipelineV3.beamBody(thetaDeg, phiDeg);
        const o = PipelineV3.sensorOrigin(thetaDeg, phiDeg, MODEL.sensorFwdM, MODEL.sensorUpM);  // as esp32_point_cloud.h
        const p = d.map((v, i) => o[i] + v * r);
        const det = classifier.observe(p, Math.round(tRx * 1000));
        if (det.risk !== 'none' && r >= 0.2 && r <= 3.0) {
          if (!(cue && tRx - cue.t <= 0.75 && p[0] > cue.fx)) cue = { t: tRx, fx: p[0], type: det.risk, phi: Math.atan2(p[1], p[0]) / DEG };
        }
        return { surface: det.surface };
      },
      tick(now) {
        const active = cue && now - cue.t <= 0.75;
        return { cue: active ? { type: cue.type, azimuthDeg: cue.phi, distanceM: cue.fx } : { type: 'clear' } };
      },
    };
  }

  /* ---------- One run ---------- */
  const ALARM = new Set(['warning', 'urgent', 'drop', 'void']);

  // model: temporary overrides of MODEL (simulated hardware), overrides: pipeline parameters.
  function run(opts) {
    const saved = { ...MODEL };
    const m = opts.model ?? {};
    Object.assign(MODEL, m);
    // A different user: head-worn sensor 10 cm below the crown, stride ~0.41 x height.
    if (m.userHeightM !== undefined && m.sensorHeightM === undefined) MODEL.sensorHeightM = m.userHeightM - 0.10;
    try { return runOnce(opts); } finally { Object.assign(MODEL, saved); }
  }

  function runOnce({ scenario, speed, seed, pipeline = 'v3', scan = 'foot', log = false,
    overrides = {}, audio = 'old', openLoop = false, measureCueMotion = false }) {
    // 'adaptive' = the pipeline's closed-loop scan controller (rosette + focus/slow/path options via overrides).
    const adaptive = scan === 'adaptive';
    const scanFn = adaptive ? null : SCANS[scan];
    const sc = SCENARIOS[scenario];
    const R = rng(seed * 7919 + Object.keys(SCENARIOS).indexOf(scenario) * 131 + Math.round(speed * 100));
    const capR = rng(seed * 15485863 + 7);  // separate stream: keeps the other random draws unchanged
    const capDeg = MODEL.capPitchDownDeg ?? MODEL.capPitchMinDeg + capR.u() * (MODEL.capPitchMaxDeg - MODEL.capPitchMinDeg);
    const slipDeg = capR.sym(MODEL.capSlipDeg);
    // True step length for this user and speed (see strideA/strideB).
    const hU = MODEL.userHeightM * (1 + capR.sym(MODEL.strideUserSpread));
    const cadence = (-MODEL.strideA + Math.sqrt(MODEL.strideA ** 2 + 4 * MODEL.strideB * speed / hU)) / (2 * MODEL.strideB);
    const stepM = MODEL.stepLengthTrueM ?? speed / cadence;
    const mount = { pitch: ((sc.mountPitchDeg ?? 0) - capDeg + R.n() * MODEL.mountPitchSigmaDeg) * DEG, slip: slipDeg * DEG, stepM,
      roll: ((sc.mountRollDeg ?? 0) + R.n() * MODEL.mountRollSigmaDeg) * DEG };
    const closed = sc.kind === 'bypass' && !openLoop;
    const endS = MODEL.standS + sc.walkM / speed + (closed ? 20 : 3);
    // The user waits for the device's start-up cue to stop (gyro bias + floor found), at most maxWaitS.
    const start = { t: pipeline === 'v3' ? Infinity : MODEL.standS };
    let readyT = null;
    const startJitter = rng(seed * 2654435761 + 97).u() * MODEL.startJitterS;  // own stream: other draws unchanged
    const headAbs = headMotion(rng(seed * 104729 + 17), endS + MODEL.maxWaitS);
    const walker = closed ? makeClosedWalker(sc, speed, mount, headAbs, start) : makeWalker(sc, speed, mount, headAbs, start);
    // Closed-loop user state (bypass scenarios).
    const uR = rng(seed * 31337 + 11);
    const user = { vT: speed, yT: 0, mode: 'walk', modeT: 0, episode: false, lastAlarmT: -Infinity, urgentStops: 0,
      outcome: null, outcomeT: null, stops: 0, veers: 0, sideErrors: 0, minClear: Infinity };
    const cueHist = [];
    const staticBoxes = sc.build();
    // Moving objects keep their timing relative to the walk start (the start jitter delays both).
    const boxesAt = t => sc.dynamic ? [...staticBoxes, ...sc.dynamic(t - startJitter)] : staticBoxes;
    const gyroBias = [0, 1, 2].map(() => R.sym(MODEL.gyroBiasDps));
    const gR = rng(seed * 7727 + 3);  // separate stream: keeps the other random draws unchanged
    const gyroScale = [0, 1, 2].map(() => 1 + gR.sym(MODEL.gyroScaleErr));
    const accelBias = [0, 1, 2].map(() => R.sym(sc.uncalibrated ? MODEL.accelBiasUncalG : MODEL.accelBiasCalG));
    const servoTau = MODEL.servoTauS + R.sym(MODEL.servoTauSpreadS);
    const servoCal = R.n() * MODEL.servoCalSigmaDeg, phiZero = R.n() * MODEL.phiZeroSigmaDeg;
    const scanStart = R.u() * 6;  // random scan phase relative to the walk
    const pipe = pipeline === 'v3'
      ? PipelineV3.createPipeline({ sensorFwdM: MODEL.sensorFwdM, sensorUpM: MODEL.sensorUpM, ...overrides })
      : createBaseline();  // heights and stride are learned, not given
    if (pipe.start) pipe.start();

    // Closed-loop user: reacts to the cue heard reactionS ago (old/new audio differ in side information).
    // Warning: keep moving toward the chosen side while the warning lasts. Urgent: stop, then step sideways
    // on the spot until the urgent cue ends, then walk on. Drop/void: stop for good.
    function userDecide(t) {
      let heard = null;
      for (let k = cueHist.length - 1; k >= 0; --k) if (cueHist[k][0] <= t - MODEL.reactionS) { heard = cueHist[k][1]; break; }
      if (!heard) return;
      const lane = walker.state.y;
      const chooseSide = () => {
        if (audio === 'new' && heard.freeSide) return heard.freeSide;
        const sigma = audio === 'new' ? MODEL.azSigmaNewDeg : MODEL.azSigmaOldDeg;
        // The cue is head-relative; the user knows where the head points (head-on-body angle) and converts.
        const wp = walker.pose(t), headOnBody = Math.atan2(Math.sin(wp.yaw - wp.heading), Math.cos(wp.yaw - wp.heading)) / DEG;
        const az = (heard.azimuthDeg ?? 0) + headOnBody + uR.n() * sigma;
        if (Math.abs(az) < 3) return uR.u() < 0.5 ? 1 : -1;
        return az > 0 ? -1 : 1;  // obstacle heard on the left -> move right
      };
      const side = () => {
        if (!user.episodeSide) { user.episodeSide = chooseSide(); ++user.veers; }
        return user.episodeSide;
      };
      const stepToward = sd => { user.yT = clamp(lane + sd * 0.3, -MODEL.laneLimitM, MODEL.laneLimitM); };
      if (heard.type === 'drop' || heard.type === 'void') { user.vT = 0; user.mode = 'halt'; return; }
      if (user.mode === 'halt') return;
      const alarm = heard.type === 'warning' || heard.type === 'urgent';
      // A new episode after a quiet gap, or when the heard distance jumps (another obstacle).
      if (alarm && user.episodeSide && Number.isFinite(heard.distanceM) && heard.distanceM > (user.lastDist ?? Infinity) + 1.0) user.episodeSide = 0;
      if (alarm) { user.lastAlarmT = t; user.lastDist = heard.distanceM; }
      else if (t - user.lastAlarmT > MODEL.clearResumeS) { user.episodeSide = 0; user.lastDist = Infinity; }

      if (user.mode === 'pause') {
        if (t - user.modeT >= MODEL.urgentPauseS) user.mode = 'sidestep';
        return;
      }
      if (user.mode === 'sidestep') {
        if (heard.type === 'urgent') { stepToward(side()); return; }
        user.mode = 'walk'; user.vT = speed; user.yT = lane;
      }
      if (heard.type === 'urgent' && user.mode === 'walk') {
        ++user.stops; ++user.urgentStops;
        if (user.urgentStops > MODEL.maxUrgentStops) { user.vT = 0; user.mode = 'halt'; return; }
        user.vT = 0; user.mode = 'pause'; user.modeT = t; user.yT = lane;
        return;
      }
      if (heard.type === 'warning') stepToward(side());
      else user.yT = lane;  // keep the current line
    }

    const dtSim = 0.001;
    const endT = () => (Number.isFinite(start.t) ? start.t : MODEL.standS + MODEL.maxWaitS) + sc.walkM / speed + (closed ? 20 : 3);
    let thetaTrue = 90, thetaCmd = 90, nextImu = 0, nextTf = 0, nextTick = 0, nextTruth = 0, nextServo = 0;
    const phiHist = [];  // [t, phi] emitted stepper angle, for samples received later (adaptive scan)
    let scanMode = 'rosette';
    const modeTime = {};
    if (adaptive) for (let k = 0; k < scanStart / dtSim; ++k) pipe.scanStep(-scanStart + k * dtSim, dtSim);  // random phase
    const pending = [];  // TF-Luna packets in flight
    let contactT = null, firstAlarmT = null, firstTargetAlarmT = null, lastCue = null;
    const frames = [], confusion = {}, cueLog = [];
    let floorLockT = null, staleFrames = 0, alarmFrames = 0, falseFrames = 0, missFrames = 0, walkFrames = 0, dangerFrames = 0;
    let yawErrFinal = 0, posErrMax = 0, posErrSq = 0, posErrN = 0, posErrFinal = 0, anchorStats = null;
    let yawErrMax = 0, tiltErrMax = 0, approachFrames = 0, approachAlarm = 0;
    const falseSources = {}, bad = [], targetHits = [], cueTime = {};
    const cueMotion = { frames: 0, stepAbsDeg: 0, largeSteps: 0, maxOffsetDeg: 0 };
    let previousDirection = null;
    const angleDifference = (a, b) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)) / DEG);

    for (let t = 0; t <= endT(); t = Math.round((t + dtSim) * 1e6) / 1e6) {
      if (closed) {
        // User decisions every 100 ms on the cue heard reactionS ago.
        if (Math.abs(t * 10 - Math.round(t * 10)) < 1e-6 && t >= start.t && !user.outcome) userDecide(t);
        walker.advance(t, dtSim, user.vT, user.yT);
      }
      const elapsedScan = Math.max(0, t + scanStart);
      let ref;
      if (adaptive) {
        const a = pipe.scanStep(t, dtSim);
        ref = { thetaDeg: a.thetaDeg, phiDeg: a.phiDeg };
        scanMode = a.mode;
        phiHist.push([t, quantPhi(a.phiDeg)]);
        if (phiHist.length > 300) phiHist.shift();
      } else ref = scanFn(elapsedScan);
      if (t >= nextServo) { thetaCmd = ref.thetaDeg; nextServo += 0.020; if (pipe.commandTheta) pipe.commandTheta(t, thetaCmd); }
      thetaTrue += (thetaCmd - thetaTrue) * (dtSim / servoTau);
      const phiCmd = quantPhi(ref.phiDeg);

      if (t >= nextImu) {
        nextImu += 1 / MODEL.imuRateHz;
        if (pipe.imu) {
          const { gyro, accel } = imuTruth(walker, t);
          for (let i = 0; i < 3; ++i) gyroBias[i] += gR.n() * MODEL.gyroBiasWalkDps * Math.sqrt(1 / MODEL.imuRateHz);
          pipe.imu(t, gyro.map((v, i) => v * gyroScale[i] + gyroBias[i] + R.n() * MODEL.gyroNoiseDps),
            accel.map((v, i) => v + accelBias[i] + R.n() * MODEL.accelNoiseG));
        }
      }
      if (t >= nextTf) {
        nextTf += 1 / MODEL.tfRateHz;
        const pose = walker.pose(t), boxes = boxesAt(t);
        const dBody = PipelineV3.beamBody(thetaTrue + servoCal, phiCmd + phiZero);
        const dWorld = rotate(dBody, pose);
        // The beam starts at the TF-Luna face, offset from the pivot (pose.position) and turning with the gimbal.
        const oWorld = rotate(PipelineV3.sensorOrigin(thetaTrue + servoCal, phiCmd + phiZero, MODEL.sensorFwdM, MODEL.sensorUpM), pose);
        const origin = pose.position.map((v, i) => v + oWorld[i]);
        const m = MODEL.selfOccDownDeg !== null && thetaTrue + servoCal > 90 + MODEL.selfOccDownDeg
          ? { valid: false, reason: 'near_blind_zone', truth: 'self' }
          : measure(origin, dWorld, boxes, R, sc.outdoor, floorZ(boxes, pose.position[0], pose.position[1]));
        pending.push({ tRx: t + MODEL.tfLatencyS, m });
      }
      while (pending.length && pending[0].tRx <= t) {
        const { tRx, m } = pending.shift();
        let phiRx;
        if (adaptive) { phiRx = phiHist[phiHist.length - 1][1]; for (let k = phiHist.length - 1; k >= 0; --k) if (phiHist[k][0] <= tRx) { phiRx = phiHist[k][1]; break; } }
        else phiRx = quantPhi(scanFn(Math.max(0, tRx + scanStart)).phiDeg);
        const out = pipe.sample({ tRx, valid: m.valid, r: m.r, strength: m.strength, reason: m.reason, phiDeg: phiRx,
          thetaDeg: thetaCmd });
        if (m.valid && out && walker.pose(t).s > 0) {
          const key = `${m.truth}>${out.surface}`;
          confusion[key] = (confusion[key] ?? 0) + 1;
          if (log && m.target) targetHits.push({ t: tRx, r: m.r, surface: out.surface, H: out.H, elev: out.elevDeg });
          if (log && m.truth === 'ground' && (out.surface === 'obstacle' || out.surface === 'drop')) bad.push({ t: tRx, r: m.r, elev: out.elevDeg, H: out.H, surface: out.surface });
        }
      }
      if (t >= nextTick) {
        nextTick += 1 / MODEL.tickHz;
        const res = pipe.tick(t);
        lastCue = res.cue;
        if (measureCueMotion) {
          if (t > start.t + MODEL.rampS && !walker.stopped && res.pose &&
              (lastCue.type === 'warning' || lastCue.type === 'urgent')) {
            const azimuth = lastCue.azimuthDeg * DEG + res.pose.yaw;
            cueMotion.maxOffsetDeg = Math.max(cueMotion.maxOffsetDeg,
              angleDifference(lastCue.azimuthDeg * DEG, lastCue.rawAzimuthDeg * DEG));
            if (previousDirection?.type === lastCue.type) {
              const step = angleDifference(azimuth, previousDirection.azimuth);
              cueMotion.stepAbsDeg += step;
              cueMotion.largeSteps += Number(step > 5);
              ++cueMotion.frames;
            }
            previousDirection = { type: lastCue.type, azimuth };
          } else previousDirection = null;
        }
        if (closed) { cueHist.push([t, res.cue]); if (cueHist.length > 200) cueHist.shift(); }
        // The user starts walking startJitter after the device is ready (not on the same tick), so the obstacle
        // approach is not phase-locked to a deterministic scan schedule that also starts at floor lock.
        if (!Number.isFinite(start.t) && t >= MODEL.standS && (res.ready || t >= MODEL.standS + MODEL.maxWaitS)) {
          if (readyT === null) readyT = t;
          if (t >= readyT + startJitter) start.t = t;
        }
        if (t > start.t + MODEL.rampS && !walker.stopped) {
          cueTime[res.cue.type] = (cueTime[res.cue.type] ?? 0) + 1;
          modeTime[scanMode] = (modeTime[scanMode] ?? 0) + 1;
        }
        if (res.scene && Number.isFinite(res.scene.floorH) && res.scene.floorSource !== 'prior' && floorLockT === null) floorLockT = t;
        if (res.pose && t > MODEL.standS) {
          const tp = walker.pose(t);
          let dy = res.pose.yaw - (tp.yaw - walker.pose(MODEL.standS * 0.5).yaw);
          dy = Math.atan2(Math.sin(dy), Math.cos(dy));
          yawErrMax = Math.max(yawErrMax, Math.abs(dy) / DEG);
          yawErrFinal = Math.abs(dy) / DEG;
          // Position error of the dead-reckoned / anchored head position vs. truth (walk frame, start = 0).
          const p0 = walker.pose(0).position;
          const pe = Math.hypot(res.pose.x - (tp.position[0] - p0[0]), res.pose.y - (tp.position[1] - p0[1]));
          if (t > start.t) { posErrMax = Math.max(posErrMax, pe); posErrSq += pe * pe; ++posErrN; posErrFinal = pe; }
          tiltErrMax = Math.max(tiltErrMax, Math.hypot(res.pose.pitch - tp.pitch, res.pose.roll - tp.roll) / DEG);
        }
        if (log) { const tp = walker.pose(t); cueLog.push({ t, cue: res.cue, truth: { pitch: tp.pitch, roll: tp.roll, yaw: tp.yaw, heading: tp.heading, s: tp.s }, pose: res.pose ? { x: res.pose.x, y: res.pose.y, yaw: res.pose.yaw, speed: res.pose.speed, pitch: res.pose.pitch, roll: res.pose.roll } : null }); }
      }
      if (t >= nextTruth) {
        nextTruth += 1 / MODEL.truthHz;
        const pose = walker.pose(t), boxes = boxesAt(t);
        const all = truthHazard(boxes, pose);
        const target = sc.kind === 'target' ? truthHazard(boxes, pose, { targetOnly: true }) : null;
        const alarm = lastCue && ALARM.has(lastCue.type);
        const walking = t > start.t + MODEL.rampS && !walker.stopped;
        if (walking) {
          ++walkFrames;
          if (alarm) ++alarmFrames;
          if (lastCue && lastCue.type === 'stale') ++staleFrames;
          if (alarm && all.distance > 2.5) {
            ++falseFrames;
            const k = `${lastCue.type}:${lastCue.src?.kind ?? '-'}:${lastCue.band ?? '-'}`;
            falseSources[k] = (falseSources[k] ?? 0) + 1;
          }
          if (all.distance <= 1.2) { ++dangerFrames; if (!alarm) ++missFrames; }
        }
        if (alarm && firstAlarmT === null && t > start.t) firstAlarmT = t;
        const onTarget = target && alarm && target.distance <= 3.0 &&
          (!Number.isFinite(lastCue.distanceM) ||
            // drop/void returns land beyond the edge (on the lower steps); obstacles must match the target.
            ((lastCue.type === 'drop' || lastCue.type === 'void') && target.kind === 'drop'
              ? lastCue.distanceM >= target.distance - 0.6 && lastCue.distanceM <= target.distance + 1.5
              : Math.abs(lastCue.distanceM - target.distance) <= 0.6));
        if (onTarget && firstTargetAlarmT === null) firstTargetAlarmT = t;
        if (target && walking && target.distance <= 1.5) { ++approachFrames; if (onTarget) ++approachAlarm; }
        if (closed) {
          const [bx, by] = pose.body;
          for (const b of boxes) {
            if (b.kind === 'floor' || b.kind === 'ceiling' || b.max[2] < 0.1) continue;
            const d = boxDist2d(bx, by, b);
            if (b.target) user.minClear = Math.min(user.minClear, d - MODEL.bodyRadiusM);
            if (d <= MODEL.bodyRadiusM && !user.outcome) { user.outcome = 'collision'; user.outcomeT = t; walker.stop(t); }
          }
          if (!user.outcome && pose.s >= sc.walkM - 0.3) { user.outcome = 'pass'; user.outcomeT = t; walker.stop(t); }
          if (user.outcome && t > user.outcomeT + 0.5) break;
        } else if (target && contactT === null && target.distance <= MODEL.contactM) { contactT = t; walker.stop(t); }
        if (log) frames.push({ t, pose: { x: pose.position[0], y: pose.position[1], z: pose.position[2], yaw: pose.yaw },
          truth: all.distance, cue: lastCue ? lastCue.type : 'idle' });
        if (contactT !== null && t > contactT + MODEL.tailS) break;
      }
    }
    const need = MODEL.reactionS + speed / (2 * MODEL.decelMps2);
    const lead = contactT !== null && firstTargetAlarmT !== null && firstTargetAlarmT <= contactT ? contactT - firstTargetAlarmT : null;
    return { scenario, speed, seed, pipeline, scan, waitS: start.t - MODEL.standS, contactT, lead, need, ok: sc.kind === 'target' ? lead !== null && lead >= need : null,
      posErrMax, posErrFinal, posErrRms: posErrN ? Math.sqrt(posErrSq / posErrN) : null, yawErrFinal, modeTime,
      outcome: closed ? user.outcome ?? 'stopped' : null, passTime: closed && user.outcome === 'pass' ? user.outcomeT - start.t : null,
      userStops: closed ? user.stops : null, userVeers: closed ? user.veers : null, sideErrors: closed ? user.sideErrors : null,
      minClearM: closed ? user.minClear : null,
      floorLockT, walkFrames, staleFrames, alarmFrames, falseFrames, missFrames, dangerFrames, confusion, yawErrMax, tiltErrMax, cueMotion,
      approach: approachFrames ? approachAlarm / approachFrames : null, falseSources, cueTime, bad: log ? bad : undefined, targetHits: log ? targetHits : undefined,
      frames: log ? frames : undefined, cueLog: log ? cueLog : undefined };
  }

  return { MODEL, SCENARIOS, NOD, ROSETTE, SCANS, run, imuTruth, makeWalker, footPriority, rotate, castRay, truthHazard, floorZ };
})();

if (typeof module !== 'undefined') module.exports = UseScenarios;
