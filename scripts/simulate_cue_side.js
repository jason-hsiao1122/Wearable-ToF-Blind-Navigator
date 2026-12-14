/* Audio evaluation: at the first heard warning about an obstacle, does the user pick the free side?
   Open-loop walk straight at the obstacle; for each run take the first warning/urgent cue (heard after the
   reaction time) and compute the probability of a correct side decision:
     old audio: side from the heard azimuth (head-relative, converted with the head-on-body angle) with a
                perception error N(0, azSigmaOldDeg);
     new audio: the free-side hint if the device gives one, otherwise as above with N(0, azSigmaNewDeg).
   Writes outputs/use-scenarios/cue-side.csv. SIMULATION; the perception errors are design assumptions to be
   replaced by scripts/listening_test.html results. Usage: node scripts/simulate_cue_side.js [seeds=12] */
const fs = require('node:fs');
const path = require('node:path');
const U = require('./use_scenarios.js');

const SEEDS = Number(process.argv[2] ?? 12);
const SCENES = ['box_left', 'box_right', 'box_left_mid', 'box_right_mid'];
const SCANS = { rosette: ['rosette', {}], dual_check: ['adaptive', { scanPath: true, scanHead: true }] };
const Phi = x => 0.5 * (1 + Math.tanh(0.7978845608 * (x + 0.044715 * x ** 3)));  // normal CDF approximation
const rows = [];
for (const scenario of SCENES) {
  const truth = U.SCENARIOS[scenario].freeSide;
  for (const [scanName, [scan, ov]] of Object.entries(SCANS)) {
    for (const speed of [0.6, 0.9]) {
      let n = 0, pOld = 0, pNew = 0, hint = 0, hintRight = 0, lead = 0;
      for (let seed = 1; seed <= SEEDS; ++seed) {
        const r = U.run({ scenario, speed, seed, pipeline: 'v3', scan, overrides: ov, openLoop: true, log: true });
        const first = r.cueLog.find(c => c.cue.type === 'warning' || c.cue.type === 'urgent');
        if (!first) continue;
        // Heard reactionS later: use the cue state at that time (same episode).
        const heardT = first.t + U.MODEL.reactionS;
        const heard = r.cueLog.find(c => c.t >= heardT && (c.cue.type === 'warning' || c.cue.type === 'urgent')) ?? first;
        const headOnBody = Math.atan2(Math.sin(heard.truth.yaw - heard.truth.heading), Math.cos(heard.truth.yaw - heard.truth.heading)) * 180 / Math.PI;
        const az = heard.cue.azimuthDeg + headOnBody;  // obstacle direction relative to the body
        // Correct move = truth side; obstacle heard on the left (az > 0) -> move right (-1).
        const pCorrect = sigma => truth === -1 ? Phi(az / sigma) : Phi(-az / sigma);
        ++n;
        pOld += pCorrect(U.MODEL.azSigmaOldDeg);
        if (heard.cue.freeSide) { ++hint; if (heard.cue.freeSide === truth) ++hintRight; pNew += heard.cue.freeSide === truth ? 1 : 0; }
        else pNew += pCorrect(U.MODEL.azSigmaNewDeg);
        lead += heard.cue.distanceM;
      }
      const f = v => (n ? v / n : NaN).toFixed(3);
      rows.push([scenario, scanName, speed, n, f(pOld), f(pNew), f(hint), hint ? (hintRight / hint).toFixed(3) : '', f(lead)].join(','));
      process.stderr.write(`${scenario} ${scanName} ${speed}: old ${f(pOld)} new ${f(pNew)} hint ${f(hint)}\n`);
    }
  }
}
const out = path.join(__dirname, '..', 'outputs', 'use-scenarios', 'cue-side.csv');
fs.writeFileSync(out, 'scenario,scan,speed_mps,runs,p_correct_old_audio,p_correct_new_audio,free_side_hint_share,free_side_hint_correct,heard_distance_m\n' + rows.join('\n') + '\n');
console.log(`wrote ${out}`);
