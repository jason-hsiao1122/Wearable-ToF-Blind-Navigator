/* v3 obstacle pipeline reference: base-mounted GY-521 pose -> gravity-aligned scene labels -> cue plan.
   Same rules as arduino/tf/body_pose.h, scene_v3.h and cue_planner.h. Units: m, s, deg at the API.
   Frames: body x forward, y left, z up (device base). Level = body with roll/pitch removed.
   Odometry = level rotated by integrated yaw and shifted by step dead reckoning. */
const PipelineV3 = (() => {
  const DEG = Math.PI / 180;
  const clamp = (x, a, b) => Math.min(Math.max(x, a), b);
  // Printed gimbal v2 carrier (cad/build_gimbal.py lu_fwd 15, lu_raise 38; 2026-12-05): the TF-Luna front-face
  // centre sits SENSOR_FWD_M ahead of and SENSOR_UP_M above the tilt/pan axis crossing (pivot) at theta 90;
  // both offsets turn with tilt and pan. Points and heights are relative to the pivot (sensorHeightM = pivot
  // height). Same constants as SceneV3::SENSOR_FWD_M / SENSOR_UP_M in arduino/tf/scene_v3.h.
  const SENSOR_FWD_M = 0.02175;  // 15 mm carrier offset + 6.75 mm to the TF-Luna front face
  const SENSOR_UP_M = 0.038;

  const DEFAULTS = {
    // Per-user settings entered before use (design inputs, not measured by the device).
    // Per-user values are LEARNED by default (NaN): the floor anchors the sensor height, the head-worn
    // user height is that plus crownM, and the step length follows the measured cadence f (steps/s):
    // L = height * (strideB * f + strideA) (design model; 1.70 m: 1.5 steps/s -> 0.40 m, 1.85 -> 0.65 m).
    // A number here is an optional override, not a requirement.
    sensorHeightM: NaN,    // gimbal pivot (tilt/pan axis crossing) above the floor, head straight
    sensorFwdM: SENSOR_FWD_M, sensorUpM: SENSOR_UP_M,  // beam origin vs. the pivot at theta 90 (0, 0 = v1 carrier)
    userHeightM: NaN,
    stepLengthM: NaN,
    crownM: 0.10, strideA: -0.39, strideB: 0.42, strideMinM: 0.25, strideMaxM: 0.95, defaultUserHeightM: 1.70, maxSpeedMps: 1.8,
    // Floor anchor: every floorUpdateS the densest height mode of recent steep floor returns corrects the sensor
    // height. floorTiltMaxDeg > 0 also corrects residual pitch/roll from the floor plane (see tiltWindowS); 0 = off.
    floorUpdateS: 0.25, floorWindowS: 2.0, floorMinPoints: 15, floorGain: 0.5, floorTiltMaxDeg: 10,
    // Height tracking limits: at most floorStepM per update (cap slip is slow; head pitching is handled
    // by the neck model), inliers must be the majority of the window and spread in 2-D (a floor patch).
    floorStepM: 0.02, floorInlierShare: 0.5, floorFitSpreadM: 0.05,
    // Only steep beams anchor the floor height: at shallow angles the 2 deg footprint returns a range
    // biased short (nearer edge), making the floor look a few cm high. Simulation finding; verify.
    floorAnchorMinDepDeg: 50,
    floorBootWindowS: 4.0, floorBootSpreadM: 0.05, floorMinM: 0.8, floorMaxM: 2.2,
    // Relock (standing still, floor off by > floorSearchM): 2-D spread like the bootstrap (a wall foot is a line;
    // the near-ring patch is ~0.4 x 0.15 m). Was 0.10 m, which the arc-shaped near ring never reached (2026-12-09).
    floorRelockSpreadM: 0.05,
    // Residual attitude error (2026-12-10 hallway log: the floor rose 2-9 deg ahead, drifting over 2 min). A RANSAC plane
    // through the near AND far floor returns of the last tiltWindowS corrects pitch/roll, slowly after tiltFastS so a step
    // or box ahead cannot be learned as a slope.
    tiltUpdateS: 0.5, tiltWindowS: 12, tiltSampleS: 0.05, tiltMaxPoints: 200, tiltMinPoints: 60, tiltInlierM: 0.05,
    tiltInlierShare: 0.6, tiltNearM: 1.3, tiltFarM: 1.6, tiltMinEach: 10, tiltGain: 0.3, tiltFastS: 15, tiltFastDps: 1.5, tiltSlowDps: 0.3, tiltDeadDeg: 1.5,
    // Relock gate (2026-12-09 night log): worn or held, the head turns 5-18 deg/s and the IMU-still gate never
    // opened. The caller passes max(stillFor, standFor) (no step for floorRelockStillS is enough). The moderately
    // steep beams of the last floorRelockAgreeS must agree with the new height (rejects a table / own body in the
    // near ring). Thresholds from that one log; verify.
    floorRelockAgreeS: 3.0, floorRelockAgreeM: 0.12, floorRelockAgreeShare: 0.3, floorRelockAgreeMin: 15,
    // GY-521 pose
    accelTauS: 2.0, accelTauStillS: 0.5, accelGateDeg: 3.0, stillGyroDps: 2.0, stillAccelG: 0.04, stillShakeG: 0.02,
    stillHoldS: 0.5, biasReadySamples: 400, biasWindowSamples: 1600,  // 2 s to ready, 8 s window at 200 Hz
    stepThresholdG: 0.08, stepMinS: 0.30, stepTimeoutS: 1.2,
    // Walking heading vs head yaw (device worn on the head): the heading follows the head only for
    // small offsets; a larger offset is treated as a glance for up to glanceMaxS, then as a real turn.
    // When the offset first exceeds headingTrackDeg, a slow recent peak yaw rate (< glanceRateDps) means a
    // walking turn (heading follows at once); a fast one means a glance (heading waits up to glanceMaxS).
    headingTrackDeg: 15, headingTauS: 0.8, glanceMaxS: 2.0, turnTauS: 0.5, glanceRateDps: 100,
    // Head-worn: the sensor sits neckFwdM ahead of and neckUpM above the neck pivot (design values), so
    // looking down lowers it. The neutral pitch is captured when the gyro bias first becomes ready
    // (the user stands with the head straight at the start).
    neckFwdM: 0.08, neckUpM: 0.15,
    // Timing (design assumptions; replace with bench measurements)
    sensorLatencyS: 0.010, servoLagS: 0.045,
    // Scene
    groundTolM: 0.04, rangeTolSlope: 0.015, dropM: 0.07, floorSearchM: 0.15, floorRelockStillS: 1.5,
    ceilingMinM: 2.0, headMarginM: 0.10,
    wallFitRadiusM: 0.9, wallMinLengthM: 0.8, wallMaxRmsM: 0.05, wallMinHeightM: 0.4, wallMinPoints: 10,
    historyPoints: 500, historyAgeMovingS: 3, historyAgeStillS: 6,
    voidMaxExpectedM: 3.0, voidMinDepressionDeg: 20, healthAlpha: 0.02, healthMin: 0.6, voidFloorRatio: 3, groundRecentPoints: 300,
    // Risk
    pathHalfWidthM: 0.30, sideLookM: 1.8, ttcWarnS: 8, ttcUrgentS: 3, minSpeedMps: 0.4,
    holdObstacleS: 3.0, holdDropS: 4.0, holdVoidS: 1.5, dropLookM: 3.0, dropUrgentM: 1.2,  // dropLookM 2.5 -> 3.0 with the corridor scan (2026-12-06)
    footBandM: 0.30, floorClearRadiusM: 0.10, clearHeightTolM: 0.10, servoLagUncS: 0.005, voidSupport: 3, supportWindowS: 1.0, supportRadiusM: 0.30,
    poseUncBaseM: 0.05, poseUncPerM: 0.10, maxHazards: 600,
    // Landmark anchoring (walls = lines, narrow vertical posts = points) against heading/position drift.
    // A landmark is refined while new, frozen once the user has walked anchorMatureM away, then used to
    // correct the pose with small gains. Without landmarks nothing is corrected and the uncertainty grows.
    anchorEnabled: true, anchorMatureM: 2.0, anchorMaxLandmarks: 48, anchorGainYaw: 0.15, anchorGainPos: 0.15,
    anchorPeriodS: 0.2, anchorAngleGateDeg: 8, anchorDistGateM: 0.3, anchorMaxYawStepDeg: 1.0, anchorMaxPosStepM: 0.05,
    uncBaseM: 0.05, uncPerM: 0.05, uncMaxM: 3.0, uncYawPerMDeg: 0.3,
    postRadiusM: 0.12, postMinPoints: 4, postMinHeightM: 0.3, postMaxSpreadM: 0.08, postClearM: 0.6, postWindowS: 6,
    // Indoors most walls are parallel or perpendicular: once a reference wall is frozen, every wall within
    // manhattanTolDeg of a multiple of 90 deg corrects the heading. Disabled automatically when more than
    // manhattanMaxOff of recent wall fits are off-grid (irregular spaces).
    manhattan: true, manhattanTolDeg: 15, manhattanGain: 0.1, manhattanMaxOff: 0.4, manhattanInitFits: 30,
    // Step-length scale from re-observed walls ahead (range change vs odometer), limited to +/- 20 %.
    // OFF: in simulation it did not reduce the error (12 seeds, 49 m loop); kept for bench tests.
    strideScaleGain: 0, strideScaleMin: 0.7, strideScaleMax: 1.3, strideCalMinM: 1.5,
    // Adaptive scan (scan controller): base = precessing rosette (60 deg cone, pi/2 rad/s). Options:
    //  focus: when an obstacle/drop is in the path within focusRangeM, a small fast rosette (focusRadiusDeg)
    //         centred on it for focusS, then back to the base (cooldown focusCooldownS).
    //  slow:  base rosette phase rate x slowFactor while the beam is within slowConeDeg of a hazard.
    //  path:  when the walking-path floor has not been seen for pathStaleS, a pathS sweep across the floor
    //         pathNearM..pathFarM ahead along the walking heading (head pitch compensated).
    // Axis limits (design values matching the current rosette's demand; untested under load):
    //  head:  when the head-height zone ahead has not been seen for headStaleS, a headS level sweep (+/-headHalfDeg
    //         around the walking heading, elevation headLoDeg..headHiDeg) is inserted.
    // Formal (firmware scan_controller.h): rosette + path + head checks. focus/slow: options, no gain in simulation.
    scanFocus: false, scanSlow: false, scanPath: true, scanHead: true,
    headStaleS: 1.2, headS: 0.5, headCooldownS: 1.0, headHalfDeg: 25, headLoDeg: -3, headHiDeg: 12,
    rosetteRadiusDeg: 60, rosetteRateRadS: 1.05, rosetteRampS: 5,
    focusRangeM: 2.8, focusS: 1.5, focusCooldownS: 1.0, focusRadiusDeg: 12, focusRateRadS: 2 * Math.PI,
    slowConeDeg: 15, slowFactor: 0.5,
    pathStaleS: 1.2, pathS: 0.7, pathCooldownS: 1.0, pathNearM: 1.0, pathFarM: 2.4, pathHalfDeg: 30,
    phiMaxDps: 60, phiMaxDps2: 440, thetaMaxDps: 300, thetaMaxDps2: 3000, followGain: 25,
    // Axis envelope for the corridor scan (firmware theta: +down). v2 carrier beam clears the gimbal to theta 167;
    // 150 = current firmware limit until the SG90 travel on the printed bracket is measured.
    thetaMinDeg: 30, thetaMaxDeg: 150, phiLimDeg: 60,
    // Corridor scan (scanPattern 'corridor', formal since 2026-12-06; 'rosette' = previous rosette + path/head checks).
    // Task-driven passes in the level frame, locked to the walking heading (head yaw, roll and pitch compensated).
    // The slow stepper only crosses the corridor; the fast servo picks the distance/height band and weaves in it.
    //  far:   floor ring at min(corrFarMaxM, corrFarBaseM + corrFarPerMps * v), +/- corrRingHalfWidthM wide: every
    //         floor-standing object, step or drop must cross it. Distance weave +/- corrWeave at corrWeaveHz.
    //  upper: body/head band, level elevation weaving corrUpperLoDeg..corrUpperHiDeg (people, table tops, overhangs).
    //  near:  steep floor ring at corrNearM, never shallower than corrNearMinDepDeg (urgent zone; feeds the floor
    //         anchor and relock, which need > 50 deg beams, also when the assumed floor height is wrong).
    //  long:  sparse look-ahead floor sweep (2026-12-10): corrLongFarM straight ahead, curving back to corrLongNearM at
    //         the pass edges so the beam stays on the corridor floor. Floor returns this far are weak and oblique.
    //  wide:  far ring over +/- corrWideDeg (free side, turns, walls for the landmark anchor).
    // Deadline scheduler: region k must be revisited within R_k(v); the most overdue region (time since its last pass
    // / R_k) runs next, so under overload every region is late by the same ratio. With Dn = corrContactM +
    // v (corrReactionS + v / 2 corrDecelMps2) the stopping distance: R_far = (far - Dn) / v / corrFarVisits,
    // R_upper = (corrUpperLookM - Dn) / v / 2, R_near = corrNearRevisitS, R_wide = corrWideRevisitS,
    // R_long = corrLongRevisitS (min corrMinRevisitS).
    scanPattern: 'corridor', corrTasks: ['far', 'upper', 'near', 'wide', 'long'],
    corrFarBaseM: 1.43, corrFarPerMps: 1.0, corrFarMaxM: 3.2, corrNearM: 1.15, corrNearMinDepDeg: 55, corrRingHalfWidthM: 0.6,
    corrNarrowM: 2.0,  // near/upper pan width = corridor half-width at this distance (same pan time as the far ring)
    corrWeave: 0.23, corrWeaveHz: 2.5, corrUpperLoDeg: -24, corrUpperHiDeg: 9, corrUpperHz: 2.1, corrWideDeg: 45,
    corrRasterHz: 0, corrShoulderWide: true,
    corrSlow: {
      corrShoulderWide: false, corrFarBaseM: 1.3, corrWeave: 0.12, corrWeaveHz: 3.0,
      corrUpperLoDeg: -18, corrUpperHiDeg: 8, corrUpperHz: 2.5, corrUpperLookM: 2.3,
    },
    corrPanDps: 58, corrPanDps2: 400, corrMinSpeedMps: 0.6,
    corrContactM: 0.15, corrReactionS: 0.8, corrDecelMps2: 1.5, corrMinRevisitS: 0.4,
    corrFarMinRevisitS: null,
    corrFarVisits: 3, corrUpperLookM: 2.25, corrNearRevisitS: 4.0, corrWideRevisitS: 5.0,
    corrLongNearM: 3.0, corrLongFarM: 5.5, corrLongRevisitS: 2.0,
    // Path coverage ('stale' cue) counts floor returns up to pathSeenMaxM ahead (NaN = dropLookM); the far ring sits
    // up to 2.5 m ahead at 1.2 m/s.
    pathSeenMaxM: 3.2,
    // Cue upgrades: free side (corridors shifted +/- sideOffsetM checked for obstacles/drops and for recent
    // floor returns) and looming (warning/urgent pitch rises up to loomSemitones as the obstacle nears).
    sideOffsetM: 0.6, sideSeenS: 2.0, sideMinFloorHits: 3, loomSemitones: 4, loomDistanceM: 1.8,
    fovHalfDeg: 1.0,  // TF-Luna 2 deg field of view (datasheet)
    // Cues
    sensorTimeoutS: 0.30, imuTimeoutS: 0.10, coverageStaleS: 2.5, heartbeatS: 3.0, cueMinHoldS: 0.30,
  };

  /* ---------- GY-521 on the base ---------- */
  function createBodyPose(P) {
    let g = [0, 0, 1], bias = [0, 0, 0], biasReady = false, stillFor = 0, initialized = false;
    let dist = 0;  // odometer, m
    let yaw = 0, x = 0, y = 0, speed = 0, lastStepT = -Infinity, intervals = [], vertLp = 0, armed = true;
    let t = 0, badAccelFor = 0, biasCount = 0, accMean = [0, 0, 1], accDir = [0, 0, 1];
    let biasPrev = [0, 0, 0], stillRun = null, pitch0 = NaN, heading = 0, awayFor = 0, yawRatePeak = 0, turning = false;
    const history = [];

    function attitude() {
      return { roll: Math.atan2(g[1], g[2]), pitch: Math.atan2(g[0], Math.hypot(g[1], g[2])) };
    }

    function update(time, gyroDps, accelG) {
      const dt = initialized ? clamp(time - t, 0, 0.05) : 0;
      t = time;
      const am = Math.hypot(accelG[0], accelG[1], accelG[2]);
      badAccelFor = am < 0.3 || am > 3 ? badAccelFor + dt : 0;
      if (!initialized) {
        if (am < 0.5) return;
        g = accelG.map(v => v / am);
        accMean = accelG.slice();
        accDir = g.slice();
        initialized = true;
      }
      // Gravity seen from the rotating base: dg/dt = -w x g.
      const w = gyroDps.map((v, i) => (v - bias[i]) * DEG);
      const c = [w[1] * g[2] - w[2] * g[1], w[2] * g[0] - w[0] * g[2], w[0] * g[1] - w[1] * g[0]];
      g = g.map((v, i) => v - c[i] * dt);
      // Complementary correction; walking sway and bob are slow (~1–2 Hz) horizontal accelerations,
      // so the accelerometer gets a long time constant while moving and a short one when still.
      // Innovation gate: a start/stop push tilts the accelerometer vector by several degrees for
      // ~0.5 s; ignore it and coast on the gyro instead of dragging the gravity estimate.
      const cosInnov = am > 0.5 ? (accelG[0] * g[0] + accelG[1] * g[1] + accelG[2] * g[2]) / am : 1;
      const innovDeg = Math.acos(clamp(cosInnov, -1, 1)) / DEG;
      const trust = Math.max(0, 1 - Math.abs(am - 1) / 0.15) * (stillFor >= P.stillHoldS ? 1 : Math.max(0.05, 1 - innovDeg / P.accelGateDeg));
      const tau = stillFor >= P.stillHoldS ? P.accelTauStillS : P.accelTauS;
      const k = Math.min(1, dt / tau * trust);
      if (am > 0.5) g = g.map((v, i) => v + k * (accelG[i] / am - v));
      const n = Math.hypot(g[0], g[1], g[2]);
      g = g.map(v => v / n);

      // Stillness: gyro near the bias and the accelerometer vector close to its 1 s mean
      // (a start-up push changes the direction before it changes the magnitude).
      accMean = accMean.map((m, i) => m + (accelG[i] - m) * Math.min(1, dt / 1.0));
      const residual = Math.hypot(...gyroDps.map((v, i) => v - bias[i]));
      const shake = Math.hypot(...accelG.map((v, i) => v - accMean[i]));
      const calm = Math.abs(am - 1) < P.stillAccelG && shake < P.stillShakeG &&
        residual < P.stillGyroDps + (biasReady ? 0 : 6);
      stillFor = calm ? stillFor + dt : 0;
      const still = stillFor >= P.stillHoldS;
      // Gyro bias while still: mean gyro minus the real rotation seen as the change of the smoothed
      // gravity direction (chest breathing tilts the base slowly; that motion must not become bias).
      // omega_perp * T = -(g_start x g_end); the vertical (yaw) part is unobservable and keeps the mean.
      accDir = accDir.map((d, i) => d + (accelG[i] / am - d) * Math.min(1, dt / 0.25));
      if (still) {
        if (!stillRun) stillRun = { start: accDir.slice(), sum: [0, 0, 0], n: 0, T: 0 };
        stillRun.n += 1; stillRun.T += dt;
        stillRun.sum = stillRun.sum.map((s, i) => s + gyroDps[i]);
        if (stillRun.n >= 100 && stillRun.n <= P.biasWindowSamples) {
          const a = stillRun.start, b = accDir;
          const cross = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
          const candidate = stillRun.sum.map((s, i) => s / stillRun.n + cross[i] / stillRun.T / DEG);
          const wPrev = biasCount / (biasCount + stillRun.n);
          bias = candidate.map((c, i) => wPrev * biasPrev[i] + (1 - wPrev) * c);
          if (stillRun.n >= P.biasReadySamples) {
            if (!biasReady) pitch0 = attitude().pitch;  // neutral head posture
            biasReady = true;
          }
        }
      } else if (stillRun) {
        if (stillRun.n >= 100) { biasPrev = bias.slice(); biasCount = Math.min(biasCount + stillRun.n, P.biasWindowSamples); }
        stillRun = null;
      }

      const yawRate = w[0] * g[0] + w[1] * g[1] + w[2] * g[2];
      yaw += yawRate * dt;
      // Recent peak yaw rate (~0.4 s memory): glances peak well above walking turns.
      yawRatePeak = Math.max(Math.abs(yawRate), yawRatePeak * Math.exp(-dt / 0.4));
      // Walking heading: glances (head turned away briefly) do not move it; turns and sustained offsets do.
      const dev = Math.atan2(Math.sin(yaw - heading), Math.cos(yaw - heading));
      if (Math.abs(dev) < P.headingTrackDeg * DEG) { heading += dev * Math.min(1, dt / P.headingTauS); awayFor = 0; turning = false; }
      else {
        if (awayFor === 0) turning = yawRatePeak < P.glanceRateDps * DEG;
        awayFor += dt;
        if (turning || awayFor > P.glanceMaxS) heading += dev * Math.min(1, dt / P.turnTauS);
      }

      // Pedometer: one vertical specific-force peak per step.
      const vert = (accelG[0] * g[0] + accelG[1] * g[1] + accelG[2] * g[2]) - 1;
      vertLp += (vert - vertLp) * Math.min(1, dt / 0.05);
      // Head-worn: nods and look-downs add extra vertical peaks. A peak much sooner than the usual step
      // interval (< 0.6 x median of the last 4) is ignored; speed uses the median interval.
      const median = a => { const b = [...a].sort((u, v) => u - v); return b.length % 2 ? b[b.length >> 1] : (b[b.length / 2 - 1] + b[b.length / 2]) / 2; };
      if (armed && vertLp > P.stepThresholdG && time - lastStepT > P.stepMinS) {
        const interval = time - lastStepT;
        armed = false;
        if (!(intervals.length >= 2 && interval < 0.6 * median(intervals))) {
          if (interval < 1.5) intervals = [...intervals.slice(-3), interval];
          lastStepT = time;
        }
      } else if (vertLp < 0) armed = true;
      if (still || time - lastStepT > P.stepTimeoutS || !intervals.length) {
        speed = Math.max(0, speed - 1.5 * dt);
        if (still) { speed = 0; intervals = []; }
      } else {
        const interval = median(intervals);
        const h = Number.isFinite(P.userHeightM) ? P.userHeightM : P.userHeightAutoM ?? P.defaultUserHeightM;
        const stepM = Number.isFinite(P.stepLengthM) ? P.stepLengthM :
          clamp(h * (P.strideB / interval + P.strideA), P.strideMinM, P.strideMaxM);
        speed = Math.min(P.maxSpeedMps, (P.strideScale ?? 1) * stepM / interval);
      }
      x += speed * Math.cos(heading) * dt;
      y += speed * Math.sin(heading) * dt;
      dist += speed * dt;

      const { roll, pitch } = attitude();
      history.push({ t: time, roll, pitch, yaw, heading, x, y, speed });
      while (history.length && time - history[0].t > 0.6) history.shift();
    }

    function poseAt(time) {
      for (let i = history.length - 1; i >= 0; --i) if (history[i].t <= time) return history[i];
      return history[0] ?? null;
    }

    function state() {
      const { roll, pitch } = attitude();
      return { t, roll, pitch, pitch0, yaw, heading, x, y, speed, dist, still: stillFor >= P.stillHoldS, stillFor, standFor: t - lastStepT,
        biasReady, initialized, ok: initialized && badAccelFor < 0.5, bias: bias.slice() };
    }

    // Landmark correction: rotate by dyaw about the current position, then translate by (dx, dy).
    // The short pose history is moved the same way so samples being aligned stay consistent.
    function correct(dyaw, dx, dy) {
      const c = Math.cos(dyaw), s = Math.sin(dyaw), cx = x, cy = y;
      const move = h => {
        const rx = h.x - cx, ry = h.y - cy;
        h.x = cx + rx * c - ry * s + dx; h.y = cy + rx * s + ry * c + dy; h.yaw += dyaw; h.heading += dyaw;
      };
      for (const h of history) move(h);
      x += dx; y += dy; yaw += dyaw; heading += dyaw;
    }
    return { update, poseAt, state, correct };
  }

  // Body vector -> level frame (roll about x, then pitch about y, nose-up positive).
  function levelFromBody([x, y, z], roll, pitch) {
    const y1 = y * Math.cos(roll) - z * Math.sin(roll), z1 = y * Math.sin(roll) + z * Math.cos(roll);
    return [x * Math.cos(pitch) - z1 * Math.sin(pitch), y1, x * Math.sin(pitch) + z1 * Math.cos(pitch)];
  }

  function beamBody(thetaDeg, phiDeg) {
    const th = thetaDeg * DEG, ph = phiDeg * DEG;
    return [Math.sin(th) * Math.cos(ph), Math.sin(th) * Math.sin(ph), Math.cos(th)];
  }

  // Beam origin (TF-Luna front-face centre) vs. the pivot, body frame (as SceneV3::sensorOrigin).
  // Forward unit = the beam; "up" unit = the carrier's up, (-cos th cos ph, -cos th sin ph, sin th).
  function sensorOrigin(thetaDeg, phiDeg, fwdM = SENSOR_FWD_M, upM = SENSOR_UP_M) {
    const th = thetaDeg * DEG, ph = phiDeg * DEG;
    const horiz = fwdM * Math.sin(th) - upM * Math.cos(th);
    return [horiz * Math.cos(ph), horiz * Math.sin(ph), fwdM * Math.cos(th) + upM * Math.sin(th)];
  }

  /* ---------- Scene classification in the level / odometry frames ---------- */
  function createScene(P) {
    let floorH = P.sensorHeightM, floorSupport = 0, floorSource = Number.isFinite(floorH) ? 'prior' : 'none';
    let floorObs = [], lastFloorFit = -Infinity, pitchCorr = 0, rollCorr = 0;  // floor anchor state
    let tiltObs = [], lastTiltFit = -Infinity, lastTiltSample = -Infinity, tiltFirst = null, tiltSeed = 1;
    const headroom = () => (Number.isFinite(P.userHeightM) ? P.userHeightM : floorH + P.crownM) + P.headMarginM;

    // Floor anchor: robust plane fit to recent floor-band returns. Densest height mode first (wall feet
    // and low objects are a minority), then least squares on points within 5 cm of it.
    function fitFloor(now) {
      floorObs = floorObs.filter(o => now - o.t <= P.floorWindowS);
      const n = floorObs.length;
      if (n < P.floorMinPoints) return;
      let best = 0, mode = 0;
      for (const o of floorObs) {
        let k = 0;
        for (const q of floorObs) k += Math.abs(q.e - o.e) <= 0.02;
        if (k > best) { best = k; mode = o.e; }
      }
      const pts = floorObs.filter(o => Math.abs(o.e - mode) <= 0.05);
      if (pts.length < P.floorMinPoints || pts.length < P.floorInlierShare * n) return;
      if (spread2d(pts) < P.floorFitSpreadM ** 2) return;
      // Height step from the MEDIAN inlier residual (where the floor is actually seen).
      const sorted = pts.map(o => o.e).sort((u, v) => u - v);
      const c = clamp(P.floorGain * sorted[sorted.length >> 1], -P.floorStepM, P.floorStepM);
      floorH -= c;
      for (const o of floorObs) o.e -= c;
    }

    // Attitude correction: plane z = c + a x + b y in the uncorrected level frame (see tiltWindowS).
    function fitTilt(now) {
      const dt = Math.min(1, now - lastTiltFit);
      lastTiltFit = now;
      tiltObs = tiltObs.filter(o => now - o.t <= P.tiltWindowS);
      const n = tiltObs.length, maxSlope = Math.tan(P.floorTiltMaxDeg * DEG);
      if (n < P.tiltMinPoints) return;
      const solve = pts => {  // least squares plane
        const m = pts.length;
        let mx = 0, my = 0, mz = 0, xx = 0, yy = 0, xy = 0, xz = 0, yz = 0;
        for (const o of pts) { mx += o.x; my += o.y; mz += o.z; }
        mx /= m; my /= m; mz /= m;
        for (const o of pts) { const x = o.x - mx, y = o.y - my, z = o.z - mz; xx += x * x; yy += y * y; xy += x * y; xz += x * z; yz += y * z; }
        const det = xx * yy - xy * xy;
        if (det < 1e-4) return null;
        const a = (xz * yy - yz * xy) / det, b = (yz * xx - xz * xy) / det;
        return { a, b, c: mz - a * mx - b * my };
      };
      const inliers = f => tiltObs.filter(o => Math.abs(o.z - f.c - f.a * o.x - f.b * o.y) <= P.tiltInlierM);
      let best = null, count = 0;
      for (let k = 0; k < 48; ++k) {
        const pick = () => { tiltSeed = (Math.imul(tiltSeed, 1664525) + 1013904223) >>> 0; return tiltObs[(tiltSeed >>> 16) % n]; };
        const f = solve([pick(), pick(), pick()]);
        if (!f || Math.abs(f.a) > maxSlope || Math.abs(f.b) > maxSlope) continue;
        const m = inliers(f).length;
        if (m > count) { count = m; best = f; }
      }
      if (!best) return;
      const pts = inliers(best), near = pts.filter(o => Math.hypot(o.x, o.y) < P.tiltNearM).length;
      const far = pts.filter(o => Math.hypot(o.x, o.y) > P.tiltFarM).length;
      if (pts.length < P.tiltMinPoints || pts.length < P.tiltInlierShare * n || near < P.tiltMinEach || far < P.tiltMinEach) return;
      best = solve(pts);
      if (!best) return;
      tiltFirst ??= now;
      const lim = P.floorTiltMaxDeg * DEG, step = (now - tiltFirst < P.tiltFastS ? P.tiltFastDps : P.tiltSlowDps) * DEG * dt;
      // Slopes within tiltDeadDeg are left alone: oblique beams read the floor slightly high anyway, and learning that
      // would hide low boxes.
      const target = slope => { const e = -Math.atan(slope); return Math.sign(e) * Math.max(0, Math.abs(e) - P.tiltDeadDeg * DEG); };
      const move = (from, slope) => clamp(from + clamp(P.tiltGain * (target(slope) - from), -step, step), -lim, lim);
      const dp = move(pitchCorr, best.a) - pitchCorr, dr = move(rollCorr, best.b) - rollCorr;
      pitchCorr += dp; rollCorr += dr;
      for (const o of floorObs) o.e += dp * o.x + dr * o.y;
    }
    let ceilH = NaN;
    let floorCand = [], ceilCand = [], floorFar = [];
    const hist = [];
    let hazards = [];
    let lastPathSeen = -Infinity, lastHeadSeen = -Infinity, events = [], floorHealth = 1;
    let groundRecent = [];  // recent floor returns, for the local hole test

    function cluster(values, tol, minCount) {
      let best = null;
      for (const v of values) {
        const members = values.filter(o => Math.abs(o.z - v.z) <= tol);
        if (members.length >= minCount && (!best || members.length > best.length)) best = members;
      }
      return best;
    }

    function lowestCluster(values, tol, minCount) {
      let best = null, bestZ = Infinity;
      for (const v of values) {
        if (v.z >= bestZ || -v.z < P.floorMinM || -v.z > P.floorMaxM) continue;
        const members = values.filter(o => Math.abs(o.z - v.z) <= tol);
        if (members.length < minCount || spread2d(members) < P.floorBootSpreadM ** 2) continue;
        const z = members.reduce((a, m) => a + m.z, 0) / members.length;
        if (z < bestZ) { bestZ = z; best = members; }
      }
      return best;
    }

    function spread2d(members) {
      const n = members.length;
      const mx = members.reduce((a, m) => a + m.x, 0) / n, my = members.reduce((a, m) => a + m.y, 0) / n;
      let xx = 0, yy = 0, xy = 0;
      for (const m of members) { xx += (m.x - mx) ** 2; yy += (m.y - my) ** 2; xy += (m.x - mx) * (m.y - my); }
      xx /= n; yy /= n; xy /= n;
      const tr = xx + yy, det = xx * yy - xy * xy;
      return tr / 2 - Math.sqrt(Math.max(0, tr * tr / 4 - det));  // minor eigenvalue
    }

    function isWall(ox, oy, H, t, moving) {
      const age = moving ? P.historyAgeMovingS : P.historyAgeStillS;
      const pts = [];
      for (const h of hist) {
        if (t - h.t > age) continue;
        if ((h.x - ox) ** 2 + (h.y - oy) ** 2 <= P.wallFitRadiusM ** 2) pts.push(h);
      }
      pts.push({ x: ox, y: oy, H, t });
      if (pts.length < P.wallMinPoints) return false;
      const n = pts.length;
      const mx = pts.reduce((a, p) => a + p.x, 0) / n, my = pts.reduce((a, p) => a + p.y, 0) / n;
      let xx = 0, yy = 0, xy = 0;
      for (const p of pts) { xx += (p.x - mx) ** 2; yy += (p.y - my) ** 2; xy += (p.x - mx) * (p.y - my); }
      xx /= n; yy /= n; xy /= n;
      const angle = 0.5 * Math.atan2(2 * xy, xx - yy), ux = Math.cos(angle), uy = Math.sin(angle);
      let lo = Infinity, hi = -Infinity, perp2 = 0, hLo = Infinity, hHi = -Infinity;
      for (const p of pts) {
        const a = (p.x - mx) * ux + (p.y - my) * uy, b = -(p.x - mx) * uy + (p.y - my) * ux;
        lo = Math.min(lo, a); hi = Math.max(hi, a); perp2 += b * b;
        hLo = Math.min(hLo, p.H); hHi = Math.max(hHi, p.H);
      }
      const rms = Math.sqrt(perp2 / n);
      const own = Math.abs(-(ox - mx) * uy + (oy - my) * ux);
      const ok = hi - lo >= P.wallMinLengthM && rms <= P.wallMaxRmsM && hHi - hLo >= P.wallMinHeightM &&
        own <= 2 * rms + 0.03;
      return ok ? { ux, uy, mx, my, lo, hi, rms, n } : null;  // line fit, odometry frame
    }

    // Narrow vertical object (post, pole, tree trunk): tight horizontal cluster with height, isolated.
    function postFit(ox, oy, t) {
      let n = 0, sx = 0, sy = 0, hLo = Infinity, hHi = -Infinity, ring = 0;
      for (const h of hist) {
        if (t - h.t > P.postWindowS) continue;
        const d2 = (h.x - ox) ** 2 + (h.y - oy) ** 2;
        if (d2 <= P.postRadiusM ** 2) { ++n; sx += h.x; sy += h.y; hLo = Math.min(hLo, h.H); hHi = Math.max(hHi, h.H); }
        else if (d2 <= P.postClearM ** 2) ++ring;
      }
      if (n < P.postMinPoints || hHi - hLo < P.postMinHeightM || ring > 0.3 * n) return null;
      const cx = sx / n, cy = sy / n;
      let v = 0;
      for (const h of hist) if (t - h.t <= P.postWindowS && (h.x - ox) ** 2 + (h.y - oy) ** 2 <= P.postRadiusM ** 2) v += (h.x - cx) ** 2 + (h.y - cy) ** 2;
      return Math.sqrt(v / n) <= P.postMaxSpreadM ? { x: cx, y: cy, n } : null;
    }

    // Apply a pose correction to the recent scene memory (same rigid motion as the pose).
    function transform(cx, cy, dyaw, dx, dy) {
      const c = Math.cos(dyaw), s = Math.sin(dyaw);
      const move = o => { const rx = o.x - cx, ry = o.y - cy; o.x = cx + rx * c - ry * s + dx; o.y = cy + rx * s + ry * c + dy; };
      for (const list of [hist, hazards, groundRecent, floorCand, ceilCand]) for (const o of list) move(o);
    }

    function addHazard(kind, ox, oy, H, t, hd = NaN) {
      hazards.push({ kind, x: ox, y: oy, H, t, hd });
      if (hazards.length > P.maxHazards) hazards.splice(0, hazards.length - P.maxHazards);
    }

    // A newer floor return at the same spot outranks an older low (foot-band) return there.
    function clearFootAt(ox, oy, t) {
      hazards = hazards.filter(h => h.kind !== 'obstacle' || h.t >= t || !(h.H < P.footBandM) ||
        (h.x - ox) ** 2 + (h.y - oy) ** 2 > P.floorClearRadiusM ** 2);
    }

    // A newer beam that passes a stored point (or lands on floor there) means it has moved away.
    // ol: beam origin vs. the pivot (level frame); distances and beam heights are taken from that origin.
    function clearAlongBeam(pose, dl, ol, reachH, t, dz = 0) {
      const az = Math.atan2(dl[1], dl[0]) + pose.yaw, tanE = dl[2] / Math.hypot(dl[0], dl[1]);
      const cy = Math.cos(pose.yaw), sy = Math.sin(pose.yaw);
      const bx = pose.x + ol[0] * cy - ol[1] * sy, by = pose.y + ol[0] * sy + ol[1] * cy;
      hazards = hazards.filter(h => {
        if (h.kind !== 'obstacle' || h.t >= t) return true;
        const dx = h.x - bx, dy = h.y - by, d = Math.hypot(dx, dy);
        if (d >= reachH - 0.2 || d < 0.2) return true;
        let da = Math.atan2(dy, dx) - az;
        da = Math.atan2(Math.sin(da), Math.cos(da));
        if (Math.abs(da) > 1.5 * DEG + 0.03 / d) return true;
        const beamH = floorH + dz + ol[2] + d * tanE;
        return Math.abs(beamH - h.H) > P.clearHeightTolM;
      });
    }

    function observe(s, pose, still, stillFor, poseReady = true) {
      // s: { t, valid, r, thetaDeg, phiDeg, reason }  (t already latency-corrected)
      const dl = levelFromBody(beamBody(s.thetaDeg, s.phiDeg), pose.roll + rollCorr, pose.pitch + pitchCorr);
      const ol = levelFromBody(sensorOrigin(s.thetaDeg, s.phiDeg, P.sensorFwdM, P.sensorUpM), pose.roll + rollCorr, pose.pitch + pitchCorr);
      const elev = Math.asin(clamp(dl[2], -1, 1)) / DEG;
      const c = Math.cos(pose.yaw), sn = Math.sin(pose.yaw);
      const toOdo = (fx, ly) => [pose.x + fx * c - ly * sn, pose.y + fx * sn + ly * c];
      const floorKnown = Number.isFinite(floorH);
      const out = { surface: 'unknown', elevDeg: elev, point: null, H: NaN };
      // Head-height coverage: a near-level beam (valid or not: no return = open) within +/-20 deg of the
      // walking heading looks at what the head would hit.
      const azH = Math.atan2(dl[1], dl[0]) + (pose.yaw - (pose.heading ?? pose.yaw));
      if (Math.abs(Math.atan2(Math.sin(azH), Math.cos(azH))) <= 20 * DEG && elev >= -3 && elev <= 12) lastHeadSeen = s.t;

      // Return health: share of steep downward beams (floor expected within voidMaxExpectedM) that
      // gave any valid return. Low everywhere = sunlight / dark floor / dirty window, not a hole.
      // Sensor height change from neck rotation (head looking down/up): heights use the neutral posture.
      const dz = s.dz ?? 0;
      const oz = dz + ol[2];  // beam origin height vs. the neutral pivot height
      const expR = floorKnown && elev < -P.voidMinDepressionDeg ? (floorH + oz) / Math.sin(-elev * DEG) : Infinity;
      if (expR <= P.voidMaxExpectedM && s.reason !== 'near_blind_zone') {
        floorHealth += P.healthAlpha * ((s.valid ? 1 : 0) - floorHealth);
      }

      if (!s.valid) {
        // Missing floor: a steep downward beam should have hit the floor at short range.
        if (s.reason !== 'near_blind_zone') {
          if (expR <= P.voidMaxExpectedM) {
            const fx = ol[0] + expR * dl[0], ly = ol[1] + expR * dl[1];
            const [ox, oy] = toOdo(fx, ly);
            addHazard('void', ox, oy, 0, s.t, Math.hypot(fx, ly));
            out.surface = 'void';
          }
        }
        return out;
      }

      const p = dl.map((v, i) => ol[i] + v * s.r);
      p[2] += dz;  // z relative to the neutral pivot height from here on
      const horiz = Math.hypot(p[0], p[1]);
      const [ox, oy] = toOdo(p[0], p[1]);
      out.point = p;
      out.world = [ox, oy];  // odometry frame (demo map stream)
      // Walking path counts as seen only when this beam reaches the floor inside the corridor ahead
      // (0.5 m .. dropLookM, +/- pathHalfWidthM); otherwise the 'clear' heartbeat would claim a path
      // that the scan has not looked at. Without a floor estimate, fall back to a forward cone.
      if (floorKnown) {
        if (elev < -5) {
          // Floor point of this beam, in the walking-heading frame (the head may be turned away).
          const k = (floorH + oz) / Math.sin(-elev * DEG), hx = ol[0] + dl[0] * k, hy = ol[1] + dl[1] * k, rel = pose.yaw - (pose.heading ?? pose.yaw);
          const fx = hx * Math.cos(rel) - hy * Math.sin(rel), ly = hx * Math.sin(rel) + hy * Math.cos(rel);
          if (fx >= 0.5 && fx <= (Number.isFinite(P.pathSeenMaxM) ? P.pathSeenMaxM : P.dropLookM) && Math.abs(ly) <= P.pathHalfWidthM) lastPathSeen = s.t;
        }
      } else if (Math.abs(Math.atan2(dl[1], dl[0])) <= 20 * DEG && elev > -60 && elev < 10) lastPathSeen = s.t;

      if (P.floorTiltMaxDeg > 0 && floorKnown && poseReady && elev < -20 && horiz > 0.6 && horiz < 2.8 &&
          Math.abs(p[2] + floorH) < 0.12 + 0.10 * horiz && s.t - lastTiltSample >= P.tiltSampleS) {
        lastTiltSample = s.t;
        const d0 = levelFromBody(beamBody(s.thetaDeg, s.phiDeg), pose.roll, pose.pitch);
        const o0 = levelFromBody(sensorOrigin(s.thetaDeg, s.phiDeg, P.sensorFwdM, P.sensorUpM), pose.roll, pose.pitch);
        tiltObs.push({ t: s.t, x: o0[0] + d0[0] * s.r, y: o0[1] + d0[1] * s.r, z: dz + o0[2] + d0[2] * s.r });
        if (tiltObs.length > P.tiltMaxPoints) tiltObs.shift();
        if (s.t - lastTiltFit >= P.tiltUpdateS) fitTilt(s.t);
      }

      // Floor: bootstrap, track and (only while standing still) relock.
      if (elev < -10) {
        if (elev < -P.floorAnchorMinDepDeg) floorCand.push({ z: p[2], t: s.t, x: ox, y: oy });
        else { floorFar.push({ z: p[2], t: s.t }); if (floorFar.length > 96) floorFar.shift(); }
        floorCand = floorCand.filter(f => s.t - f.t <= P.floorBootWindowS);
        if (!floorKnown && poseReady) {
          // Bootstrap (only once the gyro bias, hence the attitude, has settled): the LOWEST height cluster that spreads in both horizontal directions, at a
          // plausible head-worn height. Two parallel walls also give a 2-D spread at one height, but
          // the floor is below them; nothing is below the floor where the user starts.
          const best = floorCand.length >= 12 && lowestCluster(floorCand, 0.04, 8);
          const h = best ? -best.reduce((a, b) => a + b.z, 0) / best.length : NaN;
          if (best) {
            floorH = h;
            floorSource = 'scan'; events.push({ t: s.t, type: 'floor_locked', floorH });
          }
        } else if (Math.abs(p[2] + floorH) < P.floorSearchM) {
          // Floor anchor input (fitted every floorUpdateS in fitFloor).
          if (elev < -P.floorAnchorMinDepDeg) floorObs.push({ e: p[2] + floorH, x: p[0], y: p[1], t: s.t });
          ++floorSupport;
          if (s.t - lastFloorFit >= P.floorUpdateS) { lastFloorFit = s.t; fitFloor(s.t); }
        } else if (stillFor >= P.floorRelockStillS) {
          const recent = floorCand.filter(f => s.t - f.t <= 1.5);
          const best = recent.length >= 12 && cluster(recent, 0.04, 10);
          // A floor patch spreads in both horizontal directions; a band of wall-foot hits is a line.
          if (best && spread2d(best) >= P.floorRelockSpreadM ** 2) {
            const h = -best.reduce((a, b) => a + b.z, 0) / best.length;
            const far = floorFar.filter(f => s.t - f.t <= P.floorRelockAgreeS);
            const agree = far.filter(f => Math.abs(f.z + h) <= P.floorRelockAgreeM).length;
            if (Math.abs(h - floorH) > P.floorSearchM && agree >= P.floorRelockAgreeMin && agree >= P.floorRelockAgreeShare * far.length) {
              events.push({ t: s.t, type: 'floor_relocked', from: floorH, to: h });
              floorH = h; floorSource = 'relock'; floorObs = [];
              hazards = hazards.filter(hz => hz.kind !== 'drop' && hz.kind !== 'void');
            }
          }
        }
      }
      if (!Number.isFinite(floorH)) {
        // Without a floor only returns near sensor height can be treated as obstacles.
        if (Math.abs(p[2]) <= 0.5 && horiz > 0.1) { out.surface = 'obstacle'; addHazard('obstacle', ox, oy, NaN, s.t); }
        return out;
      }

      const H = p[2] + floorH;
      out.H = H;
      // Height tolerance: base + range-proportional (2 deg footprint, calibration) + tilt-speed term
      // (residual servo-lag uncertainty times the current commanded tilt rate).
      const tiltSlip = Math.abs(s.thetaRateDps ?? 0) * DEG * P.servoLagUncS;
      const tol = P.groundTolM + (P.rangeTolSlope + tiltSlip) * s.r;
      // Oblique floor hits: the beam footprint (half-angle fovHalfDeg) spans r*tan(d)/tan|e| of floor, so the
      // reported range can read the floor up to r*sin(d)*cos(e) high. Allowed on the upper side only.
      const footprint = elev < 0 ? s.r * Math.sin(P.fovHalfDeg * DEG) * Math.cos(elev * DEG) : 0;
      const head = headroom();

      // Ceiling: upward, above head, horizontally spread (not a single wall line).
      if (elev > 15 && H > Math.max(P.ceilingMinM, head)) {
        ceilCand.push({ z: H, t: s.t, x: ox, y: oy });
        ceilCand = ceilCand.filter(f => s.t - f.t <= 6);
        if (!Number.isFinite(ceilH)) {
          const best = ceilCand.length >= 6 && cluster(ceilCand, 0.05, 6);
          if (best && spread2d(best) >= 0.10 ** 2) {
            ceilH = best.reduce((a, b) => a + b.z, 0) / best.length;
            events.push({ t: s.t, type: 'ceiling_locked', ceilH });
          }
        } else if (Math.abs(H - ceilH) < 0.15) ceilH += 0.05 * (H - ceilH);
      }

      if (H >= -tol && H <= tol + footprint) {
        out.surface = 'ground';
        clearAlongBeam(pose, dl, ol, Math.hypot(dl[0], dl[1]) * s.r, s.t, dz);
        clearFootAt(ox, oy, s.t);
        groundRecent.push({ x: ox, y: oy, t: s.t, hd: horiz });
        if (groundRecent.length > P.groundRecentPoints) groundRecent.shift();
      } else if (H < -(P.dropM + (P.rangeTolSlope + tiltSlip) * s.r)) {
        out.surface = 'drop';
        addHazard('drop', ox, oy, H, s.t);
      } else if (H < 0) {
        out.surface = 'ground';  // slightly below the floor band but not a confirmed drop
      } else if (Number.isFinite(ceilH) && H > head && Math.abs(H - ceilH) <= 0.08 + 0.01 * s.r) {
        out.surface = 'ceiling';
      } else {
        clearAlongBeam(pose, dl, ol, Math.hypot(dl[0], dl[1]) * s.r, s.t, dz);
        const moving = !still;
        const wf = H > head ? null : isWall(ox, oy, H, s.t, moving);
        out.surface = H > head ? 'overhead' : (wf ? 'wall' : 'obstacle');
        if (wf) out.wallFit = wf;
        else if (out.surface === 'obstacle' && H > P.footBandM) { const pf = postFit(ox, oy, s.t); if (pf) out.postFit = pf; }
        hist.push({ x: ox, y: oy, H, t: s.t });
        if (hist.length > P.historyPoints) hist.shift();
        if (out.surface !== 'overhead') addHazard(out.surface, ox, oy, H, s.t);
      }
      return out;
    }

    function support(h) {
      let n = 0;
      for (const o of hazards) {
        if (o.kind !== h.kind && !(o.kind !== 'drop' && o.kind !== 'void' && h.kind !== 'drop' && h.kind !== 'void')) continue;
        if (Math.abs(o.t - h.t) <= P.supportWindowS && (o.x - h.x) ** 2 + (o.y - h.y) ** 2 <= P.supportRadiusM ** 2) ++n;
      }
      return n;  // includes h itself
    }

    // A hole or edge fails every nearby downward beam; scattered weak returns (sunlight, dark mats)
    // leave floor hits in the same neighbourhood.
    function localFloorHits(h) {
      let n = 0;
      for (const g of groundRecent) {
        if (Math.abs(g.t - h.t) <= P.supportWindowS && (g.x - h.x) ** 2 + (g.y - h.y) ** 2 <= P.supportRadiusM ** 2) ++n;
      }
      return n;
    }

    // Floor visible at this horizontal distance in other directions? If not, the miss is a range
    // limit (sunlight, dark floor) rather than a hole, and is reported through floorHealth instead.
    function floorSeenAtRange(h) {
      let n = 0;
      for (const g of groundRecent) if (Math.abs(g.t - h.t) <= 2.0 && Math.abs(g.hd - h.hd) <= 0.3 && ++n >= 3) return true;
      return false;
    }

    function assess(now, pose) {
      const best = {};
      // Path checks use the walking heading; the cue azimuth is relative to the head (earphones).
      const heading = pose.heading ?? pose.yaw;
      const c = Math.cos(heading), sn = Math.sin(heading);
      const speed = Math.max(pose.speed, P.minSpeedMps);
      const head = headroom();
      for (const h of hazards) {
        const age = now - h.t;
        const hold = h.kind === 'drop' ? P.holdDropS : h.kind === 'void' ? P.holdVoidS : P.holdObstacleS;
        if (age > hold || age < -0.05) continue;
        const dx = h.x - pose.x, dy = h.y - pose.y;
        const fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
        const unc = P.poseUncBaseM + P.poseUncPerM * pose.speed * age;
        if (Math.abs(ly) > P.pathHalfWidthM + unc) continue;
        // Single-return noise near the floor: foot-band obstacles, drops and voids need a second return.
        const need = h.kind === 'void' ? P.voidSupport : (h.kind === 'drop' || (Number.isFinite(h.H) && h.H < P.footBandM)) ? 2 : 1;
        if (need > 1 && support(h) < need) continue;
        if (h.kind === 'void' && (localFloorHits(h) * P.voidFloorRatio > support(h) || !floorSeenAtRange(h))) continue;
        const ttcS = Math.max(0, fx) / speed;
        let level;
        if (h.kind === 'drop' || h.kind === 'void') {
          if (fx <= 0 || fx > P.dropLookM) continue;
          level = fx <= P.dropUrgentM ? 2 : 1;
        } else {
          if (fx < -0.1 || (Number.isFinite(h.H) && h.H > head)) continue;
          level = ttcS <= P.ttcUrgentS ? 2 : ttcS <= P.ttcWarnS ? 1 : 0;
          if (!level) continue;
        }
        const key = h.kind === 'wall' ? 'obstacle' : h.kind;
        if (!best[key] || fx < best[key].fx) {
          const headRel = Math.atan2(ly, Math.max(fx, 0.05)) - (pose.yaw - heading);
          best[key] = { kind: h.kind, fx, ly, x: h.x, y: h.y, H: h.H, level, age, ttcS,
            azimuthDeg: Math.atan2(Math.sin(headRel), Math.cos(headRel)) / DEG,
            band: !Number.isFinite(h.H) ? 'body' : h.H < 0.35 ? 'foot' : h.H > 1.3 ? 'head' : 'body' };
        }
      }
      hazards = hazards.filter(h => now - h.t <= Math.max(P.holdDropS, P.holdVoidS, P.holdObstacleS));
      // Free side: which shifted corridor (left/right of the walking path) is both seen and empty.
      let freeSide = 0;
      if (best.obstacle || best.drop) {
        const side = off => {
          let blocked = false, seen = 0;
          for (const h of hazards) {
            if (now - h.t > P.holdObstacleS) continue;
            const dx = h.x - pose.x, dy = h.y - pose.y, fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
            if (fx < -0.1 || fx > P.sideLookM + 0.5 || Math.abs(ly - off) > P.pathHalfWidthM) continue;
            if (Number.isFinite(h.H) && h.H > head) continue;
            if (h.kind === 'void') continue;
            blocked = true; break;
          }
          for (const g of groundRecent) {
            if (now - g.t > P.sideSeenS) continue;
            const dx = g.x - pose.x, dy = g.y - pose.y, fx = dx * c + dy * sn, ly = -dx * sn + dy * c;
            if (fx >= 0.4 && fx <= P.sideLookM && Math.abs(ly - off) <= P.pathHalfWidthM) ++seen;
          }
          return !blocked && seen >= P.sideMinFloorHits;
        };
        const left = side(P.sideOffsetM), right = side(-P.sideOffsetM);
        const hz = best.obstacle ?? best.drop;
        freeSide = left && right ? (hz.ly > 0 ? -1 : 1) : left ? 1 : right ? -1 : 0;
      }
      return { obstacle: best.obstacle ?? null, drop: best.drop ?? null, void: best.void ?? null, freeSide,
        coverageAgeS: now - lastPathSeen, headCoverageAgeS: now - lastHeadSeen, degraded: floorHealth < P.healthMin, floorHealth };
    }

    function reset(keepPrior = true) {
      floorH = keepPrior ? P.sensorHeightM : NaN; ceilH = NaN; floorSupport = 0; floorObs = []; lastFloorFit = -Infinity;
      pitchCorr = rollCorr = 0; tiltObs = []; lastTiltFit = lastTiltSample = -Infinity; tiltFirst = null;
      floorSource = Number.isFinite(floorH) ? 'prior' : 'none';
      floorCand = []; ceilCand = []; floorFar = []; hist.length = 0; hazards = []; lastPathSeen = -Infinity; lastHeadSeen = -Infinity; events = []; floorHealth = 1; groundRecent = [];
    }

    return { observe, assess, reset, transform,
      state: () => ({ floorH, ceilH, floorSupport, floorSource, hazards: hazards.length,
        pitchCorrDeg: pitchCorr / DEG, rollCorrDeg: rollCorr / DEG, userHeightM: Number.isFinite(P.userHeightM) ? P.userHeightM : floorH + P.crownM }),
      takeEvents: () => { const e = events; events = []; return e; } };
  }

  /* ---------- Cue planning ---------- */
  const PRIORITY = { idle: 0, clear: 1, stale: 2, warning: 3, void: 4, urgent: 5, drop: 6, fault: 7 };
  const CUE_AZIMUTH_SMOOTH_S = 0.16;
  const wrapCueDeg = degrees => Math.atan2(Math.sin(degrees * DEG), Math.cos(degrees * DEG)) / DEG;
  const BAND_PITCH = { foot: 330, body: 523, head: 880 };

  function createCuePlanner(P) {
    let current = { type: 'idle' }, since = -Infinity, lastCueS = -Infinity, lastYawDeg = 0;
    const smoothS = P.azimuthSmoothS ?? CUE_AZIMUTH_SMOOTH_S;
    function plan(now, st) {
      let next;
      const r = st.risks ?? {};
      if (!st.scanning) next = { type: 'idle' };
      else if (st.fault) next = { type: 'fault', reason: st.fault };
      else if (r.drop) next = { type: 'drop', src: r.drop };
      else if (r.obstacle?.level === 2) next = { type: 'urgent', src: r.obstacle };
      else if (r.void && !r.degraded) next = { type: 'void', src: r.void };
      else if (r.obstacle) next = { type: 'warning', src: r.obstacle };
      else if (r.degraded) next = { type: 'stale', reason: 'weak_returns' };
      else if (r.coverageAgeS > P.coverageStaleS) next = { type: 'stale', reason: 'no_recent_path_scan' };
      else next = { type: 'clear' };

      const yawDeg = (st.yaw ?? 0) / DEG;
      if (PRIORITY[next.type] < PRIORITY[current.type] && now - since < P.cueMinHoldS) {
        if (!(smoothS > 0 && Number.isFinite(current.distanceM))) return current;
        const azimuthDeg = wrapCueDeg(current.azimuthDeg + lastYawDeg - yawDeg);
        return { ...current, azimuthDeg, pan: clamp(azimuthDeg / 60, -1, 1),
          rawAzimuthDeg: wrapCueDeg(current.rawAzimuthDeg + lastYawDeg - yawDeg) };
      }
      if (next.type !== current.type) since = now;
      const s = next.src;
      const fx = s ? s.fx : NaN;
      next.rawAzimuthDeg = next.azimuthDeg = s ? s.azimuthDeg : 0;
      next.distanceM = fx;
      next.band = s?.band ?? 'body';
      const dt = now - lastCueS;
      const delta = wrapCueDeg(next.rawAzimuthDeg + yawDeg - current.rawAzimuthDeg - lastYawDeg);
      if (smoothS > 0 && next.type === current.type && next.band === current.band &&
          (next.type === 'warning' || next.type === 'urgent') && dt > 0 && dt <= 0.15 &&
          Math.abs(delta) <= 18 && Math.abs(fx - current.distanceM) <= 0.25) {
        const error = wrapCueDeg(next.rawAzimuthDeg + yawDeg - current.azimuthDeg - lastYawDeg);
        const remaining = error * Math.exp(-dt / smoothS);
        next.azimuthDeg = wrapCueDeg(next.rawAzimuthDeg - clamp(remaining, -8, 8));
      }
      next.pan = clamp(next.azimuthDeg / 60, -1, 1);
      next.pitchHz = BAND_PITCH[next.band];
      // Looming: warning/urgent pitch rises (up to loomSemitones) as the obstacle gets closer.
      if ((next.type === 'warning' || next.type === 'urgent') && Number.isFinite(fx)) {
        next.loomSemitones = Math.round(P.loomSemitones * clamp(1 - fx / P.loomDistanceM, 0, 1));
        next.pitchHz *= 2 ** (next.loomSemitones / 12);
      }
      // Free side (+1 left, -1 right, 0 unknown/none) for the side hint after each warning pulse.
      next.freeSide = (next.type === 'warning' || next.type === 'urgent' || next.type === 'drop') ? r.freeSide ?? 0 : 0;
      next.intervalS = {
        idle: Infinity, clear: P.heartbeatS, stale: 1.2, fault: 1.2, void: 0.8, drop: 0.45,
        urgent: 0.12 + 0.06 * Math.min(1, s?.ttcS / P.ttcUrgentS),
        warning: 0.22 + 0.40 * clamp((s?.ttcS - P.ttcUrgentS) / (P.ttcWarnS - P.ttcUrgentS), 0, 1),
      }[next.type];
      current = next;
      lastCueS = now;
      lastYawDeg = yawDeg;
      return next;
    }
    return { plan };
  }

  /* ---------- Adaptive scan controller ---------- */
  const ROS_GAMMA = 2 - Math.sqrt(5), ROS_BETA0 = Math.PI / 2 - ROS_GAMMA * Math.PI / 2;
  // Precessing rosette (scan_geometry.h Rosette::evaluate) at phase tau; radiusDeg cone around +x.
  function rosetteAt(tau, radiusDeg) {
    const q = Math.asin(clamp(0.95 * Math.sin(tau), -1, 1)) / Math.asin(0.95);
    const rho = radiusDeg * DEG * (0.45 * q + 0.55 * q ** 3), beta = ROS_BETA0 + ROS_GAMMA * tau;
    const nx = Math.cos(rho), ny = Math.sin(rho) * Math.cos(beta), nz = Math.sin(rho) * Math.sin(beta);
    return { theta: Math.acos(clamp(nz, -1, 1)) / DEG, phi: Math.atan2(ny, nx) / DEG };
  }
  // Level-frame direction -> body (inverse of levelFromBody: undo pitch, then roll).
  function bodyFromLevel([x, y, z], roll, pitch) {
    const x1 = x * Math.cos(pitch) + z * Math.sin(pitch), z1 = -x * Math.sin(pitch) + z * Math.cos(pitch);
    return [x1, y * Math.cos(roll) + z1 * Math.sin(roll), -y * Math.sin(roll) + z1 * Math.cos(roll)];
  }
  // Body direction -> (theta, phi), pulled inside the radiusDeg cone around +x if needed.
  function anglesInCone(d, radiusDeg) {
    let [x, y, z] = d; const n = Math.hypot(x, y, z); x /= n; y /= n; z /= n;
    const alpha = Math.acos(clamp(x, -1, 1)), lim = (radiusDeg - 1) * DEG;
    if (alpha > lim) { const k = Math.sin(lim) / Math.max(1e-6, Math.hypot(y, z)); x = Math.cos(lim); y *= k; z *= k; }
    return { theta: Math.acos(clamp(z, -1, 1)) / DEG, phi: Math.atan2(y, x) / DEG };
  }

  function createScanController(P) {
    let tau = 0, elapsed = 0, mode = 'rosette', modeT0 = -Infinity, focusEnd = -Infinity, pathEnd = -Infinity, headEnd = -Infinity;
    let focusTau = 0, focusDir = null, prevRef = null;
    const ax = { th: { x: 90, v: 0 }, ph: { x: 0, v: 0 } };
    let ctx = null;  // latest {pose, risks, floorH, coverageAgeS, hazardDirs}
    // Corridor scan state: current pass (heading-relative level azimuth, trapezoid in time) and last pass per region.
    let pass = null, corrAz = 0, corrDir = 1, lastWideSide = 0, fastSweep = false;
    const slow = P.corrSlow && { ...P, ...P.corrSlow };
    const lastVisit = {};

    // Trapezoidal move a0 -> a1 (deg) with vmax/amax: duration T and position at time u since the pass start.
    function trapezoid(a0, a1, vmax, amax) {
      const D = Math.abs(a1 - a0), sg = Math.sign(a1 - a0) || 1;
      const ta = Math.min(vmax / amax, Math.sqrt(D / amax)), va = amax * ta, tc = va ? Math.max(0, (D - va * ta) / va) : 0;
      const T = 2 * ta + tc;
      const at = u => {
        u = clamp(u, 0, T);
        const s = u < ta ? 0.5 * amax * u * u : u < ta + tc ? 0.5 * va * ta + va * (u - ta)
          : D - 0.5 * amax * (T - u) ** 2;
        return a0 + sg * s;
      };
      return { T, at };
    }
    // Revisit deadline R_k (s) of a region at walking speed v (see DEFAULTS).
    function revisitS(kind, v, far, settings) {
      const dn = P.corrContactM + v * (P.corrReactionS + v / (2 * P.corrDecelMps2));
      if (kind === 'far') return Math.max(P.corrFarMinRevisitS ?? P.corrMinRevisitS, (far - dn) / v / P.corrFarVisits);
      if (kind === 'upper') return Math.max(P.corrMinRevisitS, (settings.corrUpperLookM - dn) / v / 2);
      if (kind === 'long') return P.corrLongRevisitS;
      return kind === 'near' ? P.corrNearRevisitS : P.corrWideRevisitS;
    }
    // Next pass: the most overdue region; it sweeps from where the last pass ended to the other side.
    function newPass(t, speed) {
      const v = Math.max(speed, P.corrMinSpeedMps);
      fastSweep = v >= (fastSweep ? 0.95 : 1.05);
      const settings = slow && !fastSweep ? slow : P;
      const far = Math.min(P.corrFarMaxM, settings.corrFarBaseM + P.corrFarPerMps * v);
      const wideSide = Math.sign(corrAz) || corrDir;
      let kind = P.corrTasks[0], worst = -Infinity;
      for (const k of P.corrTasks) {
        if (k === 'wide' && settings.corrShoulderWide && wideSide === lastWideSide) continue;
        const late = (t - (lastVisit[k] ?? -1e9)) / revisitS(k, v, far, settings);
        if (late > worst) { worst = late; kind = k; }
      }
      lastVisit[kind] = t;
      const d = kind === 'near' ? P.corrNearM : far;
      const half = kind === 'wide' ? P.corrWideDeg
        : Math.atan2(P.corrRingHalfWidthM, kind === 'far' ? far : P.corrNarrowM) / DEG;  // near/upper: width at corrNarrowM
      const extendWide = kind === 'wide' && settings.corrShoulderWide;
      if (extendWide) lastWideSide = wideSide;
      corrDir = extendWide ? wideSide : -corrDir;
      pass = { kind, d, half, t0: t, settings, ...trapezoid(corrAz, corrDir * half, P.corrPanDps, P.corrPanDps2) };
    }
    // Level-frame reference direction of the corridor scan at time t.
    function corridorRef(t, pose, fh) {
      if (!pass || t - pass.t0 >= pass.T) newPass(t, pose.speed ?? 0);
      corrAz = pass.at(t - pass.t0);
      const hd = Math.atan2(Math.sin(pose.heading - pose.yaw), Math.cos(pose.heading - pose.yaw));
      const az = hd + corrAz * DEG;
      const S = pass.settings;
      let el;
      if (pass.kind === 'upper') {
        const m = 0.5 * (S.corrUpperHiDeg + S.corrUpperLoDeg), a = 0.5 * (S.corrUpperHiDeg - S.corrUpperLoDeg);
        el = (m + a * Math.sin(2 * Math.PI * S.corrUpperHz * t)) * DEG;
      } else if (pass.kind === 'long') {
        // Farthest straight ahead on every pass, whatever azimuth the pass starts from.
        const edge = Math.min(1, Math.abs(corrAz) / pass.half);
        el = -Math.atan2(fh, P.corrLongNearM + (P.corrLongFarM - P.corrLongNearM) * (0.5 + 0.5 * Math.cos(Math.PI * edge)));
      } else {
        // Near: ring distance capped so its centre is corrNearMinDepDeg below level; the weave keeps a 2-D floor patch.
        const base = pass.kind === 'near' ? Math.min(pass.d, fh / Math.tan(P.corrNearMinDepDeg * DEG)) : pass.d;
        const d = base * (1 + S.corrWeave * Math.sin(2 * Math.PI * S.corrWeaveHz * t));
        const groundEl = -Math.atan2(fh, d);
        if (pass.kind === 'far' && P.corrRasterHz > 0) {
          const fraction = 0.5 + 0.5 * Math.sin(2 * Math.PI * P.corrRasterHz * t);
          el = groundEl + fraction * (P.corrUpperHiDeg * DEG - groundEl);
        } else el = groundEl;
      }
      const lvl = [Math.cos(el) * Math.cos(az), Math.cos(el) * Math.sin(az), Math.sin(el)];
      return boxAngles(bodyFromLevel(lvl, pose.roll, pose.pitch));
    }
    // Body direction -> (theta, phi) clamped to the axis envelope (not a cone).
    function boxAngles([x, y, z]) {
      const n = Math.hypot(x, y, z);
      return { theta: clamp(Math.acos(clamp(z / n, -1, 1)) / DEG, P.thetaMinDeg, P.thetaMaxDeg),
        phi: clamp(Math.atan2(y, x) / DEG, -P.phiLimDeg, P.phiLimDeg) };
    }

    function follow(a, ref, refV, vmax, amax, dt, lo, hi) {
      const dv = amax * dt;
      const lowerSpeed = Math.sqrt(dv * dv + 2 * amax * Math.max(0, a.x - lo)) - dv;
      const upperSpeed = Math.sqrt(dv * dv + 2 * amax * Math.max(0, hi - a.x)) - dv;
      const vCmd = clamp(refV + P.followGain * (ref - a.x), -Math.min(vmax, lowerSpeed), Math.min(vmax, upperSpeed));
      a.v += clamp(vCmd - a.v, -dv, dv);
      a.x = clamp(a.x + a.v * dt, lo, hi);
    }
    // Direction (body frame) toward a world point from the head.
    function dirTo(wx, wy, wz, pose) {
      const dx = wx - pose.x, dy = wy - pose.y, c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
      const lx = dx * c + dy * s, ly = -dx * s + dy * c;  // level frame aligned with head yaw
      return bodyFromLevel([lx, ly, wz], pose.roll, pose.pitch);
    }

    function step(t, dt) {
      elapsed += dt;
      const u = elapsed / P.rosetteRampS, ramp = u >= 1 ? 1 : u * u * (3 - 2 * u);
      let rate = P.rosetteRateRadS * ramp;
      const pose = ctx?.pose, risks = ctx?.risks;
      const fh = ctx?.floorH;

      // Corridor scan: replaces the rosette and its path/head checks once the pose and floor are known.
      if (P.scanPattern === 'corridor' && pose && Number.isFinite(fh)) {
        if (mode !== 'corridor') { mode = 'corridor'; pass = null; corrAz = clamp(ax.ph.x, -P.corrWideDeg, P.corrWideDeg); }
        const ref = corridorRef(t, pose, fh);
        const passMode = `corridor:${pass.kind}`;
        const refVth = prevRef?.mode === passMode ? (ref.theta - prevRef.theta) / dt : 0;
        const refVph = prevRef?.mode === passMode ? (ref.phi - prevRef.phi) / dt : 0;
        prevRef = { ...ref, mode: passMode };
        follow(ax.th, ref.theta, clamp(refVth, -P.thetaMaxDps, P.thetaMaxDps), P.thetaMaxDps, P.thetaMaxDps2, dt, P.thetaMinDeg, P.thetaMaxDeg);
        follow(ax.ph, ref.phi, clamp(refVph, -P.phiMaxDps, P.phiMaxDps), P.phiMaxDps, P.phiMaxDps2, dt, -P.phiLimDeg, P.phiLimDeg);
        return { thetaDeg: ax.th.x, phiDeg: ax.ph.x, mode: `corridor:${pass.kind}` };
      }
      if (mode === 'corridor') mode = 'rosette';  // floor lost: back to the rosette until it relocks
      // Mode selection (only once the pose and floor are available).
      if (pose && Number.isFinite(fh)) {
        const hz = risks && (risks.drop ?? risks.obstacle);
        if (P.scanFocus && mode !== 'focus' && hz && hz.fx <= P.focusRangeM && t - focusEnd >= P.focusCooldownS) {
          const c = Math.cos(pose.heading), s = Math.sin(pose.heading);
          focusDir = { x: pose.x + hz.fx * c - hz.ly * s, y: pose.y + hz.fx * s + hz.ly * c, z: (Number.isFinite(hz.H) ? hz.H : 0.8) - fh };
          mode = 'focus'; modeT0 = t;
        } else if (mode === 'rosette') {
          // Floor and head-height checks: the staler one goes first.
          const pathDue = P.scanPath && ctx.coverageAgeS > P.pathStaleS && t - pathEnd >= P.pathCooldownS;
          const headDue = P.scanHead && ctx.headCoverageAgeS > P.headStaleS && t - headEnd >= P.headCooldownS;
          if (pathDue && (!headDue || ctx.coverageAgeS >= ctx.headCoverageAgeS)) { mode = 'path'; modeT0 = t; }
          else if (headDue) { mode = 'head'; modeT0 = t; }
        }
      }
      if (mode === 'head' && t - modeT0 >= P.headS) { mode = 'rosette'; headEnd = t; }
      if (mode === 'focus' && t - modeT0 >= P.focusS) { mode = 'rosette'; focusEnd = t; }
      if (mode === 'path' && t - modeT0 >= P.pathS) { mode = 'rosette'; pathEnd = t; }

      // Reference direction for the current mode.
      let ref;
      if (mode === 'focus') {
        focusTau += P.focusRateRadS * dt;
        const c = anglesInCone(dirTo(focusDir.x, focusDir.y, focusDir.z, pose), P.rosetteRadiusDeg - P.focusRadiusDeg);
        const o = rosetteAt(focusTau, P.focusRadiusDeg);  // small pattern around +x, add as offsets
        ref = { theta: c.theta + (o.theta - 90), phi: c.phi + o.phi };
      } else if (mode === 'path') {
        const v = (t - modeT0) / P.pathS;                      // 0..1 across the sweep
        const hd = Math.atan2(Math.sin(pose.heading - pose.yaw), Math.cos(pose.heading - pose.yaw));
        const azim = hd + (-P.pathHalfDeg + 2 * P.pathHalfDeg * v) * DEG;
        const dist = P.pathNearM + (P.pathFarM - P.pathNearM) * (0.5 - 0.5 * Math.cos(2 * Math.PI * v));
        const lvl = [dist * Math.cos(azim), dist * Math.sin(azim), -fh];
        ref = anglesInCone(bodyFromLevel(lvl, pose.roll, pose.pitch), P.rosetteRadiusDeg);
      } else if (mode === 'head') {
        const v = (t - modeT0) / P.headS;
        const hd = Math.atan2(Math.sin(pose.heading - pose.yaw), Math.cos(pose.heading - pose.yaw));
        const azim = hd + (P.headHalfDeg - 2 * P.headHalfDeg * v) * DEG;
        const el = (P.headLoDeg + (P.headHiDeg - P.headLoDeg) * (0.5 - 0.5 * Math.cos(2 * Math.PI * v))) * DEG;
        ref = anglesInCone(bodyFromLevel([Math.cos(el) * Math.cos(azim), Math.cos(el) * Math.sin(azim), Math.sin(el)], pose.roll, pose.pitch), P.rosetteRadiusDeg);
      } else {
        if (P.scanSlow && ctx?.hazardDirs?.length) {
          const cur = rosetteAt(tau, P.rosetteRadiusDeg);
          for (const d of ctx.hazardDirs) {
            if (Math.hypot(cur.theta - d.theta, cur.phi - d.phi) <= P.slowConeDeg) { rate *= P.slowFactor; break; }
          }
        }
        tau += rate * dt;
        ref = rosetteAt(tau, P.rosetteRadiusDeg);
      }
      ref.theta = clamp(ref.theta, 90 - P.rosetteRadiusDeg, 90 + P.rosetteRadiusDeg);
      ref.phi = clamp(ref.phi, -P.rosetteRadiusDeg, P.rosetteRadiusDeg);
      // Reference rates (feed-forward); zero across a mode switch so the follower takes over.
      const refVth = prevRef && prevRef.mode === mode ? (ref.theta - prevRef.theta) / dt : 0;
      const refVph = prevRef && prevRef.mode === mode ? (ref.phi - prevRef.phi) / dt : 0;
      prevRef = { ...ref, mode };
      follow(ax.th, ref.theta, clamp(refVth, -P.thetaMaxDps, P.thetaMaxDps), P.thetaMaxDps, P.thetaMaxDps2, dt, P.thetaMinDeg, P.thetaMaxDeg);
      follow(ax.ph, ref.phi, clamp(refVph, -P.phiMaxDps, P.phiMaxDps), P.phiMaxDps, P.phiMaxDps2, dt, -P.phiLimDeg, P.phiLimDeg);
      return { thetaDeg: ax.th.x, phiDeg: ax.ph.x, mode };
    }
    function update(c) {
      // Directions (body) of current hazards in the path, for the slow-down option.
      const dirs = [];
      if (c.pose && Number.isFinite(c.floorH) && c.risks) {
        const co = Math.cos(c.pose.heading), si = Math.sin(c.pose.heading);
        for (const h of [c.risks.obstacle, c.risks.drop]) {
          if (!h) continue;
          const wx = c.pose.x + h.fx * co - h.ly * si, wy = c.pose.y + h.fx * si + h.ly * co;
          dirs.push(anglesInCone(dirTo(wx, wy, (Number.isFinite(h.H) ? h.H : 0.8) - c.floorH, c.pose), 90));
        }
      }
      ctx = { ...c, hazardDirs: dirs };
    }
    return { step, update, get mode() { return mode; } };
  }

  /* ---------- Landmark anchoring (walls and posts) ---------- */
  function createAnchor(P) {
    const lines = [], posts = [];
    let unc = P.uncBaseM, distAtCorr = 0, corrections = 0, lastCorrT = -Infinity, state = 'none';
    let gridAngle = null, gridSum = [0, 0], gridN = 0, gridRes = 0, gridRecent = [], lastGridT = -Infinity;
    const wrapHalf = a => { a = Math.atan2(Math.sin(a), Math.cos(a)); return a > Math.PI / 2 ? a - Math.PI : a <= -Math.PI / 2 ? a + Math.PI : a; };

    function addLandmark(list, item) {
      list.push(item);
      if (lines.length + posts.length > P.anchorMaxLandmarks) {
        const all = [...lines, ...posts].sort((a, b) => a.lastT - b.lastT);  // drop the least recently seen
        const victim = all[0], L = lines.includes(victim) ? lines : posts;
        L.splice(L.indexOf(victim), 1);
      }
    }

    // Returns {dyaw, dx, dy} to apply, or null. fit: scene wall/post fit in odometry coordinates.
    function update(t, st, fit, isPost) {
      unc = Math.min(P.uncMaxM, P.uncBaseM + P.uncPerM * (st.dist - distAtCorr) + unc * 0);  // grows with distance
      if (!P.anchorEnabled) return null;
      const gate = P.anchorDistGateM + Math.min(0.8, P.uncPerM * (st.dist - distAtCorr));
      const angGate = (P.anchorAngleGateDeg + P.uncYawPerMDeg * (st.dist - distAtCorr)) * DEG;
      if (isPost) {
        let best = null, bd = Infinity;
        for (const L of posts) { const d = Math.hypot(fit.x - L.x, fit.y - L.y); if (d < bd) { bd = d; best = L; } }
        if (!best || bd > gate) { addLandmark(posts, { x: fit.x, y: fit.y, d0: st.dist, n: 1, lastT: t, t0: t }); return null; }
        best.lastT = t;
        if (st.dist - best.d0 < P.anchorMatureM || t - best.t0 < 2) {  // still new: refine (static objects only)
          best.x += (fit.x - best.x) / (best.n + 1); best.y += (fit.y - best.y) / (best.n + 1); best.n = Math.min(best.n + 1, 50);
          return null;
        }
        if (t - lastCorrT < P.anchorPeriodS) return null;
        const ex = fit.x - best.x, ey = fit.y - best.y, e = Math.hypot(ex, ey);
        const k = Math.min(1, P.anchorMaxPosStepM / Math.max(1e-6, P.anchorGainPos * e)) * P.anchorGainPos;
        return applied(t, st, { dyaw: 0, dx: -k * ex, dy: -k * ey, kind: 'post' });
      }
      // Wall line: direction sign-normalised (lines have no direction).
      let ux = fit.ux, uy = fit.uy;
      if (ux < 0 || (ux === 0 && uy < 0)) { ux = -ux; uy = -uy; }
      // Manhattan heading anchor (independent of landmark matching, so it also works on a new corridor side).
      // Reference: circular mean of 4x the wall angles over the first manhattanInitFits long fits.
      let gridCorr = 0;
      const wallAng = Math.atan2(uy, ux);
      if (P.manhattan && fit.hi - fit.lo >= 1.0) {
        if (gridAngle === null) {
          gridSum[0] += Math.cos(4 * wallAng); gridSum[1] += Math.sin(4 * wallAng);
          if (++gridN >= P.manhattanInitFits) gridAngle = Math.atan2(gridSum[1], gridSum[0]) / 4;
        } else {
          const a = wallAng - gridAngle;
          const off = Math.atan2(Math.sin(4 * a), Math.cos(4 * a)) / 4;  // residual to the nearest multiple of 90 deg
          const onGrid = Math.abs(off) <= P.manhattanTolDeg * DEG;
          gridRecent.push(onGrid); if (gridRecent.length > 50) gridRecent.shift();
          const offShare = gridRecent.filter(v => !v).length / gridRecent.length;
          if (onGrid) gridRes += (off - gridRes) * 0.2;  // smoothed residual over ~5 fits
          if (onGrid && offShare < P.manhattanMaxOff && t - lastGridT >= P.anchorPeriodS) {
            lastGridT = t;
            gridCorr = -clamp(P.manhattanGain * gridRes, -P.anchorMaxYawStepDeg * DEG, P.anchorMaxYawStepDeg * DEG);
            gridRes += gridCorr;  // the residual shrinks by what is corrected now
          }
        }
      }
      let best = null, bScore = Infinity, bDa = 0, bDp = 0;
      for (const L of lines) {
        const da = wrapHalf(Math.atan2(uy, ux) - Math.atan2(L.uy, L.ux));
        if (Math.abs(da) > angGate) continue;
        const nx = -L.uy, ny = L.ux, dp = (fit.mx - L.cx) * nx + (fit.my - L.cy) * ny;
        const along = (fit.mx - L.cx) * L.ux + (fit.my - L.cy) * L.uy;
        if (Math.abs(dp) > gate || along < L.lo - 1.5 || along > L.hi + 1.5) continue;
        const score = Math.abs(dp) / gate + Math.abs(da) / angGate;
        if (score < bScore) { bScore = score; best = L; bDa = da; bDp = dp; }
      }
      if (!best) {
        addLandmark(lines, { ux, uy, cx: fit.mx, cy: fit.my, lo: fit.lo, hi: fit.hi, d0: st.dist, n: 1, lastT: t, t0: t });
        return gridCorr ? applied(t, st, { dyaw: gridCorr, dx: 0, dy: 0, kind: 'grid' }, false) : null;
      }
      best.lastT = t;
      strideFromRange(best, fit, st);
      const along = (fit.mx - best.cx) * best.ux + (fit.my - best.cy) * best.uy;
      if (st.dist - best.d0 < P.anchorMatureM) {  // still new: refine the line, extend its extent
        const w = 1 / (best.n + 1), a = Math.atan2(best.uy, best.ux) + w * bDa;
        best.ux = Math.cos(a); best.uy = Math.sin(a);
        best.cx += w * bDp * -best.uy; best.cy += w * bDp * best.ux;
        best.lo = Math.min(best.lo, along + fit.lo); best.hi = Math.max(best.hi, along + fit.hi);
        best.n = Math.min(best.n + 1, 50);
        return gridCorr ? applied(t, st, { dyaw: gridCorr, dx: 0, dy: 0, kind: 'grid' }, false) : null;
      }
      best.lo = Math.min(best.lo, along + fit.lo); best.hi = Math.max(best.hi, along + fit.hi);
      if (t - lastCorrT < P.anchorPeriodS) return gridCorr ? applied(t, st, { dyaw: gridCorr, dx: 0, dy: 0, kind: 'grid' }, false) : null;
      const maxYaw = P.anchorMaxYawStepDeg * DEG;
      const dyaw = gridCorr || -clamp(P.anchorGainYaw * bDa, -maxYaw, maxYaw);
      const dpos = -clamp(P.anchorGainPos * bDp, -P.anchorMaxPosStepM, P.anchorMaxPosStepM);
      return applied(t, st, { dyaw, dx: dpos * -best.uy, dy: dpos * best.ux, kind: 'wall' });
    }

    // Step-length scale from a wall the user walks toward: the measured distance to it (independent of the
    // pose drift: observed points and the pose move together) shrinks by the TRUE distance walked, the
    // odometer by the estimated one. Least-squares slope over >= strideCalMinM of walking.
    function strideFromRange(L, fit, st) {
      const nx = -L.uy, ny = L.ux, facing = nx * Math.cos(st.heading) + ny * Math.sin(st.heading);
      if (Math.abs(facing) < 0.8) { L.rv = []; return; }
      const r = (fit.mx - st.x) * nx + (fit.my - st.y) * ny;  // range to the wall along its normal
      (L.rv ??= []).push([st.dist, r]);
      while (L.rv.length && st.dist - L.rv[0][0] > 6) L.rv.shift();
      if (L.rv.length < 8 || st.dist - L.rv[0][0] < P.strideCalMinM) return;
      let sd = 0, sr = 0, sdd = 0, sdr = 0;
      for (const [d, rr] of L.rv) { sd += d; sr += rr; sdd += d * d; sdr += d * rr; }
      const n = L.rv.length, den = sdd / n - (sd / n) ** 2;
      if (den < 0.3) return;
      const slope = (sdr / n - sd / n * sr / n) / den;  // d(range)/d(odometer) = -(true/odo) * facing
      const ratio = -slope / facing;
      if (!(ratio > 0.6 && ratio < 1.5)) return;
      const cur = P.strideScale ?? 1;
      P.strideScale = clamp(cur + P.strideScaleGain * (cur * ratio - cur), P.strideScaleMin, P.strideScaleMax);
      L.rv = L.rv.slice(-4);  // use fresh samples for the next estimate
    }

    function applied(t, st, c, positional = true) {
      if (!positional) { ++corrections; state = c.kind; return c; }
      lastCorrT = t; ++corrections;
      // Each correction shrinks the accumulated uncertainty a little (walls: perpendicular only).
      distAtCorr = Math.min(st.dist, distAtCorr + 0.25 * (st.dist - distAtCorr));
      state = c.kind;
      return c;
    }

    return {
      update,
      status: (t, st) => ({ unc: Math.min(P.uncMaxM, P.uncBaseM + P.uncPerM * (st.dist - distAtCorr)),
        state: t - lastCorrT < 3 ? state : 'none', lines: lines.length, posts: posts.length, corrections }),
      landmarks: () => ({ lines: lines.filter(L => L.n >= 1).map(L => ({ ...L })), posts: posts.map(p => ({ ...p })) }),
    };
  }

  /* ---------- Whole pipeline ---------- */
  function createPipeline(overrides = {}) {
    const P = { ...DEFAULTS, ...overrides };
    const pose = createBodyPose(P), scene = createScene(P), cues = createCuePlanner(P), anchor = createAnchor(P);
    const scanner = createScanController(P);
    const thetaCmd = [];
    let lastSensorT = -Infinity, lastImuT = -Infinity, scanning = false, motorFault = null;

    // Commanded tilt, linearly interpolated between the 20 ms servo updates; servoLagS is the total
    // measured delay from this interpolated command to the real angle (ZOH half-period + servo lag).
    function thetaAt(t) {
      if (!thetaCmd.length) return { theta: 90, rate: 0 };
      for (let i = thetaCmd.length - 1; i > 0; --i) {
        const a = thetaCmd[i - 1], b = thetaCmd[i];
        if (a.t <= t) {
          const rate = (b.theta - a.theta) / (b.t - a.t);
          return { theta: t >= b.t ? b.theta : a.theta + rate * (t - a.t), rate };
        }
      }
      return { theta: thetaCmd[0].theta, rate: 0 };
    }
    return {
      P,
      imu(t, gyroDps, accelG) { lastImuT = t; pose.update(t, gyroDps, accelG); },
      commandTheta(t, theta) { thetaCmd.push({ t, theta }); while (thetaCmd.length > 64) thetaCmd.shift(); },
      start() { scanning = true; scene.reset(true); },
      stop() { scanning = false; },
      motorFault(reason) { motorFault = reason; },
      // phiDeg: from emitted half-steps at receive time; theta from command history shifted by servo lag.
      sample({ tRx, valid, r, phiDeg, reason }, trace) {
        lastSensorT = tRx;
        const t = tRx - P.sensorLatencyS;
        const th = thetaAt(t - P.servoLagS);
        if (trace) { trace.sampleTimeS = t; trace.thetaDeg = th.theta; }
        const ps = pose.poseAt(t);
        if (!ps) return null;
        const st = pose.state();
        const q = Number.isFinite(st.pitch0) ? ps.pitch - st.pitch0 : 0;  // head pitch from neutral, nose-up +
        const dz = P.neckFwdM * Math.sin(q) + P.neckUpM * (Math.cos(q) - 1);
        const out = scene.observe({ t, valid, r, thetaDeg: th.theta, thetaRateDps: th.rate, phiDeg, reason, dz }, ps, st.still, Math.max(st.stillFor, st.standFor), st.biasReady);
        const fit = out?.wallFit ?? out?.postFit;
        if (fit && st.biasReady) {
          const c = anchor.update(t, st, fit, !out.wallFit);
          if (c) {
            const cur = pose.state();
            pose.correct(c.dyaw, c.dx, c.dy);
            scene.transform(cur.x, cur.y, c.dyaw, c.dx, c.dy);
          }
        }
        return out;
      },
      anchorLandmarks: () => anchor.landmarks(),
      // Adaptive scan: call every servo/stepper tick with the elapsed time; returns the commanded angles.
      scanStep: (t, dt) => scanner.step(t, dt),
      tick(now) {
        // Learned user height (floor anchor + crown) feeds the cadence-based step length.
        const fh = scene.state().floorH;
        if (Number.isFinite(fh)) P.userHeightAutoM = fh + P.crownM;  // step-length model input
        const st = pose.state();
        // Startup: stand still (head straight) until the gyro bias is estimated and the floor is found.
        const ready = st.biasReady && Number.isFinite(scene.state().floorH);
        const fault = motorFault ? 'motor' : now - lastSensorT > P.sensorTimeoutS ? 'sensor_timeout' :
          (!st.ok || now - lastImuT > P.imuTimeoutS) ? 'imu' : !ready ? 'startup_stand_still' : null;
        const risks = scene.assess(now, st);
        const fs = scene.state();  // aim with the floor-corrected attitude, as the points are classified
        scanner.update({ pose: { ...st, pitch: st.pitch + fs.pitchCorrDeg * DEG, roll: st.roll + fs.rollCorrDeg * DEG }, risks, floorH: fs.floorH, coverageAgeS: risks.coverageAgeS, headCoverageAgeS: risks.headCoverageAgeS });
        return { cue: cues.plan(now, { scanning, fault, risks, yaw: st.yaw }), risks, pose: st, scene: scene.state(), ready, scanMode: scanner.mode,
          anchor: anchor.status(now, st),
          events: scene.takeEvents() };
      },
    };
  }

  return { SENSOR_FWD_M, SENSOR_UP_M, sensorOrigin, DEFAULTS, PRIORITY, BAND_PITCH, createPipeline, createBodyPose, createScene, createCuePlanner, createScanController, rosetteAt,
    levelFromBody, beamBody };
})();

if (typeof module !== 'undefined') module.exports = PipelineV3;
