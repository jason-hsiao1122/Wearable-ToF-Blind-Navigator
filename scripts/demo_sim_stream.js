/* Demo data source WITHOUT hardware: runs a use-scenario through the same v3 pipeline and prints the
   firmware's map-stream lines in real time, so scripts/demo_map_server.py --sim can feed the viewer.
   Lines: M,ms,X,Y,Z,code   P,ms,x,y,zs,yaw,pitch,roll,heading,speed,cue,reason,floorH,unc,anchor,scan,side,targetX,targetY,targetZ
          W,x1,y1,x2,y2 / Q,x,y / WEND   (frozen wall and post landmarks, every 2 s)
          B,minx,miny,minz,maxx,maxy,maxz,kind   (scenario geometry, simulation only)
   Usage: node scripts/demo_sim_stream.js [scenario=clear,dead_end,...] [speed=0.6] [scan=adaptive]
   SIMULATION: points come from the simulated TF-Luna/IMU model, not from hardware. */
const P = require('./pipeline_v3.js');
const U = require('./use_scenarios.js');

const scenarios = (process.argv[2] ?? 'box_left,loop_walls,stairs_down,slalom,loop_posts').split(',');
const speed = Number(process.argv[3] ?? 0.6);
const scan = process.argv[4] ?? 'adaptive';
const CODES = { unknown: 'u', ground: 'g', drop: 'd', ceiling: 'c', overhead: 'o', wall: 'w', obstacle: 'b', void: 'v' };

function record(scenario, seed) {
  const lines = [];
  const orig = P.createPipeline;
  P.createPipeline = (o) => {
    const pipe = orig(o);
    const sample = pipe.sample, tick = pipe.tick;
    let lastPose = -1, lastLm = -1;
    const KIND = { wall: 'w', grid: 'g', post: 'p' };
    pipe.sample = (a) => {
      const out = sample(a);
      if (out && out.point && out.world && Number.isFinite(out.H)) {
        lines.push([a.tRx, `M,${Math.round(a.tRx * 1000)},${out.world[0].toFixed(3)},${out.world[1].toFixed(3)},${out.H.toFixed(3)},${CODES[out.surface] ?? 'u'}`]);
      }
      return out;
    };
    pipe.tick = (now) => {
      const r = tick(now);
      for (const e of r.events) lines.push([now, `FLOOR,${e.type},${JSON.stringify(e)}`]);
      if (now - lastPose >= 0.05 && Number.isFinite(r.scene.floorH)) {
        lastPose = now;
        const q = Number.isFinite(r.pose.pitch0) ? r.pose.pitch - r.pose.pitch0 : 0;
        const zs = r.scene.floorH + 0.08 * Math.sin(q) + 0.15 * (Math.cos(q) - 1);
        const d = v => (v * 180 / Math.PI).toFixed(1);
        const { x: targetX = NaN, y: targetY = NaN, H: targetZ = NaN } = r.cue.src ?? {};
        lines.push([now, `P,${Math.round(now * 1000)},${r.pose.x.toFixed(3)},${r.pose.y.toFixed(3)},${zs.toFixed(3)},${d(r.pose.yaw)},` +
          `${d(r.pose.pitch)},${d(r.pose.roll)},${d(r.pose.heading)},${r.pose.speed.toFixed(2)},${r.cue.type},${r.cue.reason || '-'},${r.scene.floorH.toFixed(3)},` +
          `${r.anchor.unc.toFixed(2)},${KIND[r.anchor.state] ?? '-'},${({ rosette: 'r', corridor: 'c', path: 'p', head: 'h' })[r.scanMode] ?? '-'},${r.cue.freeSide ?? 0},` +
          `${targetX.toFixed(3)},${targetY.toFixed(3)},${targetZ.toFixed(3)}`]);
      }
      if (now - lastLm >= 2 && Number.isFinite(r.scene.floorH)) {
        lastLm = now;
        const lm = pipe.anchorLandmarks();
        for (const L of lm.lines) {
          if (r.pose.dist - L.d0 < pipe.P.anchorMatureM) continue;
          lines.push([now, `W,${(L.cx + L.ux * L.lo).toFixed(2)},${(L.cy + L.uy * L.lo).toFixed(2)},${(L.cx + L.ux * L.hi).toFixed(2)},${(L.cy + L.uy * L.hi).toFixed(2)}`]);
        }
        for (const q of lm.posts) lines.push([now, `Q,${q.x.toFixed(2)},${q.y.toFixed(2)}`]);
        lines.push([now, 'WEND']);
      }
      return r;
    };
    return pipe;
  };
  try { U.run({ scenario, speed, seed, pipeline: 'v3', scan, audio: 'new' }); } finally { P.createPipeline = orig; }
  return lines;
}

process.stdout.on('error', e => { if (e.code === 'EPIPE') process.exit(0); throw e; });  // reader closed
const sleep = ms => new Promise(r => setTimeout(r, ms));
(async () => {
  for (let round = 0; ; ++round) {
    for (const scenario of scenarios) {
      const sc = U.SCENARIOS[scenario];
      if (!sc) { console.error(`unknown scenario ${scenario}`); continue; }
      const lines = record(scenario, 1 + round);
      console.log(`RESET,${scenario},${sc.name}`);
      for (const b of sc.build()) console.log(`B,${[...b.min, ...b.max].map(v => v.toFixed(2)).join(',')},${b.kind}`);
      const t0 = Date.now();
      for (const [t, line] of lines) {
        const wait = t * 1000 - (Date.now() - t0);
        if (wait > 2) await sleep(wait);
        console.log(line);
      }
      await sleep(1500);
    }
  }
})();
