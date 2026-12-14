/* Option study: gimbal base pitched nose-down on the cap (head-worn, rosette scan, v3 pipeline).
   Writes outputs/use-scenarios/cap-pitch.csv. Usage: node scripts/simulate_cap_pitch.js [seeds=12]
   SIMULATION only, under the model assumptions in use_scenarios.js. */
const fs = require('node:fs');
const path = require('node:path');
const U = require('./use_scenarios.js');

const SEEDS = Number(process.argv[2] ?? 12);
const PITCHES = [0, 15, 20, 30];
const SPEEDS = [0.6, 0.9];
const rows = [];
const t0 = Date.now();
for (const pitch of PITCHES) {
  for (const scenario of Object.keys(U.SCENARIOS)) {
    for (const speed of SPEEDS) {
      let ok = 0, n = 0, fa = 0, st = 0, walk = 0, miss = 0, danger = 0;
      for (let seed = 1; seed <= SEEDS; ++seed) {
        const r = U.run({ scenario, speed, seed, pipeline: 'v3', scan: 'adaptive', model: { capPitchDownDeg: pitch } });
        if (r.ok !== null) { ++n; ok += r.ok; }
        fa += r.falseFrames; st += r.staleFrames; walk += r.walkFrames; miss += r.missFrames; danger += r.dangerFrames;
      }
      rows.push([pitch, scenario, U.SCENARIOS[scenario].kind, speed, n ? (ok / n).toFixed(3) : '',
        walk ? (fa / walk).toFixed(3) : '', walk ? (st / walk).toFixed(3) : '', danger ? (miss / danger).toFixed(3) : ''].join(','));
    }
  }
  process.stderr.write(`pitch ${pitch} done (${((Date.now() - t0) / 1000).toFixed(0)} s)\n`);
}
const out = path.join(__dirname, '..', 'outputs', 'use-scenarios', 'cap-pitch.csv');
fs.writeFileSync(out, 'cap_pitch_down_deg,scenario,kind,speed_mps,ok_rate,false_alarm_share,stale_share,miss_share\n' + rows.join('\n') + '\n');
console.log(`wrote ${out}`);
