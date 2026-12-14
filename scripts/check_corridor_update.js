const assert = require('node:assert/strict');
const { spawnSync } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const P = require('./pipeline_v3');
const DepthGrid = require('./depth_grid');

const rows = [
  [0, 0, 1, 1.5, 0],
  [0.02, 0, 1, 1.49, 5], [0.04, 0, 1, 1.48, -4],
  [0.06, 40, 1, 1.47, -44], // same world bearing despite a head turn
  [0.08, 40, 2, 0.5, 20],   // new urgent obstacle
  [0.10, 40, 3, 0.7, -4], [0.12, 40, 4, 0, 0],
  [0.14, 60, 1, 1.2, -20], [0.50, 60, 0, 0, 0],
  [0.52, -179, 1, 1.4, -2], [0.54, 179, 1, 1.4, 2],
];
const approach = [
  [8.01, 'clear', 3], [8, 'warning', 0.62], [6, 'warning', 0.46],
  [3.01, 'warning', 0.2208], [3, 'urgent', 0.18], [2, 'urgent', 0.16],
  [1, 'urgent', 0.14],
];
// State 5 feeds a real scene return at 0.5 m/s instead of supplying a preclassified hazard.
rows.push(...approach.map(([ttcS], i) => [1 + i, 0, 5, 0.5 * ttcS, 0]));
const smooth = P.createCuePlanner(P.DEFAULTS);
const original = P.createCuePlanner({ ...P.DEFAULTS, azimuthSmoothS: 0 });
const evaluate = planner => rows.map(([t, yaw, state, distance, azimuth]) => {
  if (state === 5) {
    const scene = P.createScene({ ...P.DEFAULTS, sensorFwdM: 0, sensorUpM: 0 });
    const pose = { x: 0, y: 0, yaw: 0, roll: 0, pitch: 0, speed: 0.5 };
    scene.observe({ t, valid: true, r: distance, thetaDeg: 90, phiDeg: 0 }, pose, false, 0);
    return planner.plan(t, { scanning: true, risks: scene.assess(t, pose) });
  }
  const risk = { level: state === 2 ? 2 : 1, band: 'body', fx: distance, azimuthDeg: azimuth,
    ttcS: state === 2 ? 2 : 4, x: distance, y: 0.25, H: 0.85 };
  return planner.plan(t, { scanning: state !== 0, yaw: yaw * Math.PI / 180, fault: state === 4 ? 'imu' : null,
    risks: state === 3 ? { drop: risk } : state === 1 || state === 2 ? { obstacle: risk } : {} });
});
const old = evaluate(original), updated = evaluate(smooth);
updated.forEach((cue, i) => {
  assert.equal(cue.type, old[i].type);
  assert.equal(cue.distanceM, old[i].distanceM);
  assert.equal(cue.intervalS, old[i].intervalS);
  assert(Math.abs(Math.atan2(Math.sin((cue.azimuthDeg - cue.rawAzimuthDeg) * Math.PI / 180),
    Math.cos((cue.azimuthDeg - cue.rawAzimuthDeg) * Math.PI / 180)) * 180 / Math.PI) <= 8.000001);
});
assert(Math.abs(updated[1].azimuthDeg) < 1 && Math.abs(updated[2].azimuthDeg) < 1);
assert(updated[3].azimuthDeg < -40 && updated[3].azimuthDeg > -42);
assert.equal(updated[4].azimuthDeg, 20);
assert.equal(updated[5].azimuthDeg, -4);
assert.equal(updated[6].type, 'fault');
assert.equal(updated[8].type, 'idle');
approach.forEach(([, type, intervalS], i) => {
  const cue = updated[updated.length - approach.length + i];
  assert.equal(cue.type, type);
  assert(Math.abs(cue.intervalS - intervalS) < 0.000001);
});

const grid = DepthGrid.create();
const index = DepthGrid.indexOf(30, 60);
assert.equal(index, 0);
assert.equal(DepthGrid.indexOf(150, -60), 575);
assert.equal(DepthGrid.indexOf(NaN, 0), -1);
const mapped = 'M,100,1,0,0,g,1,10,30,60,1.20,120,1,ok,90'.split(',');
const missing = 'R,101,,,,v,1,11,30,60,,90,0,weak_signal,91'.split(',');
grid.observe(mapped);
assert.equal(grid.cells[index].r, 1.2);
assert.equal(grid.cells[index].stamp, 90);
grid.observe(missing);
grid.observe(mapped);
assert.equal(grid.cells[index].r, null);
assert.equal(grid.cells[index].reason, 'weak_signal');
grid.observe('M,99,1,0,0,g'.split(','));
assert.equal(grid.cells[index].id, 11);
mapped[6] = '2';
mapped[9] = '-60';
grid.observe(mapped);
assert.equal(grid.cells[index], null);
assert.equal(grid.cells[23].id, 10);

const work = fs.mkdtempSync(path.join(os.tmpdir(), 'corridor-cue-check-'));
const program = path.join(work, 'check-corridor-cues.exe');
const run = (cmd, args, input) => {
  const result = spawnSync(cmd, args, { input, encoding: 'utf8' });
  assert.equal(result.status, 0, result.error?.message ?? result.stderr);
  return result.stdout;
};
try {
  run('g++', ['-std=c++11', '-O2', path.join(__dirname, 'check_corridor_cues.cpp'), '-o', program]);
  const output = run(program, [], rows.map(row => row.join(' ')).join('\n') + '\n').trim().split(/\r?\n/);
  assert.equal(output.length, rows.length);
  output.forEach((row, i) => {
    const [type, ...fields] = row.split(' ');
    const js = updated[i];
    assert.equal(type, js.type);
    [js.rawAzimuthDeg, js.azimuthDeg, js.distanceM, js.intervalS,
      js.src?.x ?? NaN, js.src?.y ?? NaN, js.src?.H ?? NaN].forEach((expected, j) => {
      const actual = Number(fields[j]);
      assert(Number.isNaN(expected) ? Number.isNaN(actual) : expected === Infinity ?
        fields[j] === 'inf' : Math.abs(actual - expected) < 0.001, row);
    });
  });
  console.log(`Direction, priority, depth grid and ${rows.length} JS/C++ cue rows passed, including TTC thresholds and cadence.`);
} finally {
  fs.rmSync(program, { force: true });
  fs.rmdirSync(work);
}
