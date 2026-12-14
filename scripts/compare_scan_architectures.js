/* Compare scan/scene/cue architectures on the use scenarios (worker threads, one task per scenario x speed x config).
   Usage: node scripts/compare_scan_architectures.js [seeds=12] [configs.json] [out.csv]
   configs.json: [{ "id": "...", "scan": "adaptive", "overrides": {...}, "model": {...} }, ...]
   Without a file, compares the formal rosette+checks against the corridor scan.
   Prints "timely cue rate" for target scenarios and false-alarm / stale share for the clear ones.
   Simulation only (use_scenarios.js model assumptions). */
const { Worker, isMainThread, parentPort, workerData } = require('node:worker_threads');
const os = require('node:os');
const fs = require('node:fs');
const path = require('node:path');

if (!isMainThread) {
  const U = require('./use_scenarios.js');
  const SEED0 = Number(process.env.SEED0 ?? 0);  // seed offset: SEED0=100 validates on unseen seeds
  parentPort.on('message', task => {
    if (task === null) { process.exit(0); }
    const { scenario, speed, cfg, seeds } = task;
    const rows = [];
    for (let seed = SEED0 + 1; seed <= SEED0 + seeds; ++seed) {
      const r = U.run({ scenario, speed, seed, pipeline: 'v3', scan: cfg.scan ?? 'adaptive',
        overrides: cfg.overrides ?? {}, model: cfg.model ?? {}, measureCueMotion: true });
      rows.push({ ok: r.ok, lead: r.lead, walk: r.walkFrames, falseF: r.falseFrames, stale: r.staleFrames, danger: r.dangerFrames,
        miss: r.missFrames, wait: r.waitS, approach: r.approach, motion: r.cueMotion });
    }
    parentPort.postMessage({ scenario, speed, id: cfg.id, rows });
  });
} else {
  const SEEDS = Number(process.argv[2] ?? 12);
  const CONFIGS = process.argv[3] ? JSON.parse(fs.readFileSync(process.argv[3], 'utf8')) : [
    { id: 'rosette_previous', scan: 'adaptive', overrides: { scanPattern: 'rosette', dropLookM: 2.5, pathSeenMaxM: 2.5 } },
    { id: 'corridor', scan: 'adaptive', overrides: { scanPattern: 'corridor' } },
  ];
  const OUT = process.argv[4] ?? null;
  const U = require('./use_scenarios.js');
  const SPEEDS = [0.6, 0.9, 1.2];
  const scen = Object.entries(U.SCENARIOS).filter(([, s]) => s.kind === 'target' || s.kind === 'clear').map(([k]) => k);
  const tasks = [];
  for (const scenario of scen) for (const speed of SPEEDS) for (const cfg of CONFIGS) tasks.push({ scenario, speed, cfg, seeds: SEEDS });
  const results = {};
  const n = Math.max(1, Math.min(os.cpus().length - 1, tasks.length));
  let next = 0, done = 0;
  const t0 = Date.now();
  const finish = () => {
    const key = (s, v, id) => `${s}|${v}|${id}`;
    const lines = [], csv = ['scenario,kind,speed,config,ok_rate,false_share,stale_share,miss_share,wait_s,timely_count,trials,cue_transitions,sum_abs_bearing_step_deg,bearing_steps_over_5_deg,max_bearing_offset_deg'];
    const head = ['scenario', 'v', ...CONFIGS.map(c => c.id)];
    lines.push(head.join('\t'));
    const totals = Object.fromEntries(CONFIGS.map(c => [c.id, { ok: 0, n: 0, f: 0, w: 0 }]));
    for (const scenario of scen) {
      const kind = U.SCENARIOS[scenario].kind;
      for (const speed of SPEEDS) {
        const cells = CONFIGS.map(c => {
          const rows = results[key(scenario, speed, c.id)];
          const walk = rows.reduce((a, r) => a + r.walk, 0), danger = rows.reduce((a, r) => a + r.danger, 0);
          const falseS = walk ? rows.reduce((a, r) => a + r.falseF, 0) / walk : 0;
          const staleS = walk ? rows.reduce((a, r) => a + r.stale, 0) / walk : 0;
          const missS = danger ? rows.reduce((a, r) => a + r.miss, 0) / danger : 0;
          const wait = rows.reduce((a, r) => a + r.wait, 0) / rows.length;
          const ok = kind === 'target' ? rows.filter(r => r.ok).length : null;
          const T = totals[c.id];
          if (kind === 'target' && scenario !== 'glass_door') { T.ok += ok; T.n += rows.length; }
          T.f += falseS; T.w += 1;
          const transitions = rows.reduce((a, r) => a + r.motion.frames, 0);
          const directionStep = rows.reduce((a, r) => a + r.motion.stepAbsDeg, 0);
          const largeSteps = rows.reduce((a, r) => a + r.motion.largeSteps, 0);
          const maxOffset = Math.max(...rows.map(r => r.motion.maxOffsetDeg));
          csv.push([scenario, kind, speed, c.id, ok === null ? '' : (ok / rows.length).toFixed(3), falseS.toFixed(3),
            staleS.toFixed(3), missS.toFixed(3), wait.toFixed(2), ok, rows.length, transitions,
            directionStep.toFixed(6), largeSteps, maxOffset.toFixed(6)].join(','));
          return kind === 'target' ? `${ok}/${rows.length} f${Math.round(falseS * 100)}` : `f${Math.round(falseS * 100)}% s${Math.round(staleS * 100)}%`;
        });
        lines.push([scenario, speed, ...cells].join('\t'));
      }
    }
    lines.push(['TOTAL ok (excl. glass)', '', ...CONFIGS.map(c => `${totals[c.id].ok}/${totals[c.id].n} (${(100 * totals[c.id].ok / totals[c.id].n).toFixed(1)}%) meanFalse ${(100 * totals[c.id].f / totals[c.id].w).toFixed(1)}%`)].join('\t'));
    console.log(lines.join('\n'));
    if (OUT) fs.writeFileSync(OUT, csv.join('\n') + '\n');
    console.error(`${tasks.length} tasks in ${((Date.now() - t0) / 1000).toFixed(0)} s`);
  };
  for (let i = 0; i < n; ++i) {
    const w = new Worker(__filename, { workerData: {} });
    const feed = () => { if (next < tasks.length) w.postMessage(tasks[next++]); else w.postMessage(null); };
    w.on('message', m => {
      results[`${m.scenario}|${m.speed}|${m.id}`] = m.rows;
      if (++done === tasks.length) finish();
      feed();
    });
    w.on('error', e => { console.error(e); process.exit(1); });
    feed();
  }
}
