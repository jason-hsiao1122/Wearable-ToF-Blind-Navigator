/* Where do the target scenarios lose their lead time? For each run: when the beam first returned from the
   target, when the scene first labelled a target return as a hazard, when the first on-target cue sounded,
   and the contact time. Splits each miss into scan (never/late hit), scene (hit but not labelled) or cue.
   Usage: node scripts/diagnose_miss_causes.js [seeds=12] [scan=adaptive] [speeds=0.6,0.9,1.2]
   Simulation only (use_scenarios.js model assumptions). */
const U = require('./use_scenarios.js');
const SEEDS = Number(process.argv[2] ?? 12);
const SCAN = process.argv[3] ?? 'adaptive';
const SPEEDS = (process.argv[4] ?? '0.6,0.9,1.2').split(',').map(Number);
const overrides = process.argv[5] ? JSON.parse(process.argv[5]) : {};
const HAZ = new Set(['obstacle', 'wall', 'drop', 'void']);

const targets = Object.entries(U.SCENARIOS).filter(([, s]) => s.kind === 'target').map(([k]) => k);
console.log('scenario,speed,ok,hit_late_or_never,hit_not_labelled,labelled_not_cued,median_first_hit_lead_s,need_s');
for (const scenario of targets) {
  for (const speed of SPEEDS) {
    let ok = 0, scan = 0, scene = 0, cue = 0; const hitLeads = [];
    let need = 0;
    for (let seed = 1; seed <= SEEDS; ++seed) {
      const r = U.run({ scenario, speed, seed, pipeline: 'v3', scan: SCAN, log: true, overrides });
      need = r.need;
      if (r.ok) { ++ok; continue; }
      const contact = r.contactT ?? Infinity;
      const hits = r.targetHits.filter(h => h.t <= contact);
      const firstHit = hits.length ? hits[0].t : Infinity;
      const firstLab = hits.find(h => HAZ.has(h.surface))?.t ?? Infinity;
      hitLeads.push(contact - firstHit);
      if (contact - firstHit < r.need) ++scan;
      else if (contact - firstLab < r.need) ++scene;
      else ++cue;
    }
    hitLeads.sort((a, b) => a - b);
    const med = hitLeads.length ? hitLeads[Math.floor(hitLeads.length / 2)] : '';
    console.log([scenario, speed, `${ok}/${SEEDS}`, scan, scene, cue, med === Infinity ? 'inf' : med === '' ? '' : (+med).toFixed(2), need.toFixed(2)].join(','));
  }
}
