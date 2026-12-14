/* Beam self-occlusion study, printed gimbal v1 vs. v2 carrier (cad/build_gimbal.py).
   A beam pointing more than X deg below the device horizontal hits the own turntable/base -> reading in the
   0.2 m blind zone (invalid). v1 carrier (TF-Luna on the tilt axis): centre ray clear down to 39 deg, whole
   front face down to 25 deg. v2 carrier (2026-12-05, TF-Luna 38 mm up / 21.75 mm ahead of the tilt axis):
   whole front face clear down to 77 deg (firmware theta 167), never reached in the theta 30..150 envelope.
   Writes outputs/use-scenarios/self-occlusion.csv. Usage: node scripts/simulate_self_occlusion.js [seeds=12]
   SIMULATION only, under the model assumptions in use_scenarios.js. */
const fs = require('node:fs');
const path = require('node:path');
const U = require('./use_scenarios.js');

const SEEDS = Number(process.argv[2] ?? 12);
const SPEED = 0.6;
const V1 = { sensorFwdM: 0, sensorUpM: 0 };  // v1 carrier: beam starts on the tilt axis
const VARIANTS = [
  { id: 'none', label: 'v1 無遮擋（原模擬）', model: { ...V1, selfOccDownDeg: null } },
  { id: 'down39', label: 'v1 往下超過 39° 被擋（細光束）', model: { ...V1, selfOccDownDeg: 39 } },
  { id: 'down25', label: 'v1 往下超過 25° 被擋（整個正面，保守）', model: { ...V1, selfOccDownDeg: 25 } },
  { id: 'v2', label: 'v2 載台：往下 77° 內不擋＋感測器偏移', model: {} },  // use_scenarios.js defaults = v2
];
const SCANS = ['adaptive', 'rosette'];
const SKIP = new Set(['loop_walls', 'loop_posts', 'loop_open', 'box_left', 'box_right', 'box_left_mid', 'box_right_mid', 'pillar', 'slalom']);

const rows = [];
const t0 = Date.now();
for (const scenario of Object.keys(U.SCENARIOS).filter(s => !SKIP.has(s))) {
  for (const scan of SCANS) {
    for (const v of VARIANTS) {
      let ok = 0, n = 0, fa = 0, st = 0, walk = 0, wait = 0, noLock = 0;
      for (let seed = 1; seed <= SEEDS; ++seed) {
        const r = U.run({ scenario, speed: SPEED, seed, pipeline: 'v3', scan, model: v.model });
        if (r.ok !== null) { ++n; ok += r.ok; }
        fa += r.falseFrames; st += r.staleFrames; walk += r.walkFrames;
        wait += r.waitS ?? 0; if (!Number.isFinite(r.floorLockT)) ++noLock;
      }
      rows.push([scenario, U.SCENARIOS[scenario].kind, scan, v.id, n ? (ok / n).toFixed(3) : '',
        walk ? (fa / walk).toFixed(3) : '', walk ? (st / walk).toFixed(3) : '', (wait / SEEDS).toFixed(2), noLock].join(','));
    }
  }
  process.stderr.write(`${scenario} done (${((Date.now() - t0) / 1000).toFixed(0)} s)\n`);
}
const out = path.join(__dirname, '..', 'outputs', 'use-scenarios', 'self-occlusion.csv');
fs.writeFileSync(out, 'scenario,kind,scan,variant,ok_rate,false_alarm_share,stale_share,mean_ready_wait_s,runs_without_floor_lock\n' + rows.join('\n') + '\n');
console.log(`wrote ${out}`);
