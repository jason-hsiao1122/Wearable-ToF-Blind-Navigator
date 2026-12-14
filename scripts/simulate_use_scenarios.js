/* Batch simulation of realistic use: current firmware vs v3 pipeline, two scan patterns.
   Writes outputs/use-scenarios/{runs.csv,summary.csv,sensitivity.csv,summary.json}.
   Usage: node scripts/simulate_use_scenarios.js [seeds=12]
   All numbers are SIMULATION results under the model assumptions in use_scenarios.js. */
const fs = require('node:fs');
const path = require('node:path');
const U = require('./use_scenarios.js');

const SEEDS = Number(process.argv[2] ?? 12);
const SPEEDS = [0.6, 0.9, 1.2];
const CONFIGS = [
  { id: 'fw_foot', pipeline: 'v2', scan: 'foot', label: '舊韌體＋腳邊優先掃描（已取消，對照用）' },
  { id: 'v3_rosette', pipeline: 'v3', scan: 'rosette', label: 'v3 流程＋純玫瑰瓣（前一版）' },
  { id: 'v3_adaptive', pipeline: 'v3', scan: 'adaptive', overrides: { scanPattern: 'rosette', dropLookM: 2.5, pathSeenMaxM: NaN },
    label: 'v3 流程＋玫瑰瓣＋地面/頭部補掃（前一版正式，2026-12-04）' },
  { id: 'v3_corridor', pipeline: 'v3', scan: 'adaptive', label: 'v3 流程＋走廊掃描（正式版，2026-12-06）' },
  { id: 'v3_nod', pipeline: 'v3', scan: 'nod', label: 'v3 流程＋點頭掃描（超出列印機構 ±60°，僅對照）' },
];
const SENS_SCENARIOS = ['clear', 'l_turn', 'low_box', 'backpack', 'table', 'head_beam', 'stairs_down', 'stairs_up'];
const SENSITIVITY = [
  { id: 'nominal', label: '標準（伺服延遲已校正、輸入正確架設高度）', model: {}, overrides: {} },
  { id: 'servo_lag_uncal', label: '伺服延遲未實測（±10 ms）', model: { servoTauSpreadS: 0.010 }, overrides: {} },
  { id: 'no_height_prior', label: '未輸入架設高度（由掃描自行找地面）', model: {}, overrides: { sensorHeightM: NaN } },
  { id: 'height_prior_off', label: '架設高度輸入錯 10 cm', model: {}, overrides: { sensorHeightM: 1.70 } },
  { id: 'head_still', label: '頭不轉、不低頭（對照）', model: { headMotion: false }, overrides: {} },
  { id: 'tf_50hz', label: 'TF-Luna 50 Hz', model: { tfRateHz: 50 }, overrides: {} },
];

const outDir = path.join(__dirname, '..', 'outputs', 'use-scenarios');
fs.mkdirSync(outDir, { recursive: true });

function aggregate(runs) {
  const target = runs.filter(r => r.ok !== null);
  const leads = target.map(r => r.lead).filter(v => v !== null).sort((a, b) => a - b);
  const sum = k => runs.reduce((a, r) => a + r[k], 0);
  const walk = sum('walkFrames'), danger = sum('dangerFrames');
  const appr = runs.filter(r => r.approach !== null);
  return {
    n: runs.length,
    okRate: target.length ? target.filter(r => r.ok).length / target.length : null,
    anyWarnRate: target.length ? target.filter(r => r.lead !== null && r.lead > 0).length / target.length : null,
    leadMedianS: leads.length ? leads[Math.floor(leads.length / 2)] : null,
    falseAlarmShare: walk ? sum('falseFrames') / walk : null,
    staleShare: walk ? sum('staleFrames') / walk : null,
    missShare: danger ? sum('missFrames') / danger : null,
    approachCoverage: appr.length ? appr.reduce((a, r) => a + r.approach, 0) / appr.length : null,
    posErrRms: runs.reduce((a, r) => a + (r.posErrRms ?? 0), 0) / runs.length,
    posErrFinal: runs.reduce((a, r) => a + (r.posErrFinal ?? 0), 0) / runs.length,
    yawErrFinal: runs.reduce((a, r) => a + (r.yawErrFinal ?? 0), 0) / runs.length,
    needS: runs[0]?.need ?? null,
  };
}

const fmt = v => v === null || v === undefined || Number.isNaN(v) ? '' : typeof v === 'number' ? +v.toFixed(3) : v;
const t0 = Date.now();
const runRows = [], summary = [];
for (const [scenario, sc] of Object.entries(U.SCENARIOS)) {
  for (const speed of SPEEDS) {
    for (const cfg of CONFIGS) {
      const runs = [];
      for (let seed = 1; seed <= SEEDS; ++seed) {
        const r = U.run({ scenario, speed, seed, pipeline: cfg.pipeline, scan: cfg.scan, overrides: cfg.overrides ?? {} });
        runs.push(r);
        runRows.push([scenario, speed, cfg.id, seed, r.contactT, r.lead, r.need, r.ok, r.walkFrames, r.alarmFrames,
          r.falseFrames, r.staleFrames, r.dangerFrames, r.missFrames, r.approach, r.tiltErrMax, r.yawErrMax].map(fmt).join(','));
      }
      summary.push({ scenario, name: sc.name, kind: sc.kind, speed, config: cfg.id, ...aggregate(runs) });
    }
  }
  process.stderr.write(`${scenario} done (${((Date.now() - t0) / 1000).toFixed(0)} s)\n`);
}

const sensitivity = [];
for (const v of SENSITIVITY) {
  for (const scenario of SENS_SCENARIOS) {
    const runs = [];
    for (let seed = 1; seed <= SEEDS; ++seed) {
      runs.push(U.run({ scenario, speed: 0.6, seed, pipeline: 'v3', scan: 'adaptive', model: v.model, overrides: v.overrides }));
    }
    sensitivity.push({ variant: v.id, label: v.label, scenario, speed: 0.6, ...aggregate(runs) });
  }
  process.stderr.write(`sensitivity ${v.id} done\n`);
}

fs.writeFileSync(path.join(outDir, 'runs.csv'),
  'scenario,speed_mps,config,seed,contact_s,lead_s,need_s,ok,walk_frames,alarm_frames,false_frames,stale_frames,' +
  'danger_frames,miss_frames,approach_coverage,tilt_err_max_deg,yaw_err_max_deg\n' + runRows.join('\n') + '\n');
const cols = ['n', 'okRate', 'anyWarnRate', 'leadMedianS', 'needS', 'falseAlarmShare', 'staleShare', 'missShare', 'approachCoverage',
  'posErrRms', 'posErrFinal', 'yawErrFinal'];

// Landmark anchoring on/off on the long walks (walls, posts only, open space), 0.6 m/s, v3 + rosette.
const anchorRows = [];
for (const scenario of ['loop_walls', 'loop_posts', 'loop_open', 'l_turn']) {
  for (const [variant, overrides] of [['anchor_off', { anchorEnabled: false }], ['anchor_on', {}]]) {
    const runs = [];
    for (let seed = 1; seed <= SEEDS; ++seed) runs.push(U.run({ scenario, speed: 0.6, seed, pipeline: 'v3', scan: 'adaptive', overrides }));
    const a = aggregate(runs);
    anchorRows.push([variant, scenario, ...['posErrRms', 'posErrFinal', 'yawErrFinal', 'falseAlarmShare', 'staleShare'].map(c => fmt(a[c]))].join(','));
  }
  process.stderr.write(`anchor ${scenario} done\n`);
}
fs.writeFileSync(path.join(outDir, 'anchor.csv'), 'variant,scenario,pos_err_rms_m,pos_err_final_m,yaw_err_final_deg,false_alarm_share,stale_share\n' +
  anchorRows.join('\n') + '\n');
fs.writeFileSync(path.join(outDir, 'summary.csv'), ['scenario,kind,speed_mps,config,' + cols.join(','),
  ...summary.map(s => [s.scenario, s.kind, s.speed, s.config, ...cols.map(c => fmt(s[c]))].join(','))].join('\n') + '\n');
fs.writeFileSync(path.join(outDir, 'sensitivity.csv'), ['variant,scenario,speed_mps,' + cols.join(','),
  ...sensitivity.map(s => [s.variant, s.scenario, s.speed, ...cols.map(c => fmt(s[c]))].join(','))].join('\n') + '\n');
fs.writeFileSync(path.join(outDir, 'summary.json'), JSON.stringify({
  generated: new Date().toISOString(), seeds: SEEDS, speeds: SPEEDS, configs: CONFIGS, model: U.MODEL, nod: U.NOD, rosette: U.ROSETTE,
  scenarios: Object.fromEntries(Object.entries(U.SCENARIOS).map(([k, v]) => [k, { name: v.name, kind: v.kind }])),
  summary, sensitivity, sensitivityVariants: SENSITIVITY.map(({ id, label }) => ({ id, label })),
}, null, 1));
console.log(`wrote ${outDir} in ${((Date.now() - t0) / 1000).toFixed(0)} s`);
