/* Browser port of arduino/tf/scan_scene.h for level, pose-compensated points. */
const WalkingSceneDetection = (() => {
  const PATH = { halfWidthM: 0.35, clearanceM: 1.85, warningM: 1.50, urgentM: 0.80, cueAgeS: 0.75 };
  const GROUND_TOLERANCE = 0.05, CEILING_TOLERANCE = 0.06;
  const MIN_PLANE_OFFSET = 0.15, HISTORY_AGE_MS = 11000, HISTORY_POINTS = 1100;

  function pathRisk(groundZ, worldZ, sensorZ, forward, left) {
    const aboveFloor = !Number.isFinite(groundZ) || worldZ > groundZ + GROUND_TOLERANCE;
    const withinHeight = Number.isFinite(groundZ) ? worldZ - groundZ <= PATH.clearanceM :
      Math.abs(worldZ - sensorZ) <= MIN_PLANE_OFFSET;
    if (!aboveFloor || !withinHeight || forward <= 0 || forward > PATH.warningM ||
        Math.abs(left) > PATH.halfWidthM) return 'none';
    return forward <= PATH.urgentM ? 'urgent' : 'warning';
  }

  function createClassifier() {
    const history = [];
    let next = 0, groundZ = NaN, ceilingZ = NaN;

    function horizontalZ([x, y, z], [sx, sy], timeMs, tolerance, ground) {
      let n = 1, minX = x, maxX = x, minY = y, maxY = y;
      let sumZ = z, sumX = 0, sumY = 0, xx = 0, yy = 0, xy = 0;
      let nearest = (x - sx) ** 2 + (y - sy) ** 2;
      for (const [ox, oy, oz, at] of history) {
        if (timeMs - at > HISTORY_AGE_MS || Math.abs(oz - z) > tolerance) continue;
        const dx = ox - x, dy = oy - y;
        ++n;
        sumZ += oz;
        sumX += dx;
        sumY += dy;
        xx += dx * dx;
        yy += dy * dy;
        xy += dx * dy;
        minX = Math.min(minX, ox);
        maxX = Math.max(maxX, ox);
        minY = Math.min(minY, oy);
        maxY = Math.max(maxY, oy);
        nearest = Math.min(nearest, (ox - sx) ** 2 + (oy - sy) ** 2);
      }
      if (n < 8 || maxX - minX < 0.32 || maxY - minY < 0.24 || (ground && nearest > 0.60 ** 2)) return NaN;
      const limit = 0.055 ** 2;
      xx = xx / n - (sumX / n) ** 2 - limit;
      yy = yy / n - (sumY / n) ** 2 - limit;
      xy = xy / n - sumX * sumY / (n * n);
      return xx >= 0 && yy >= 0 && xx * yy >= xy * xy ? sumZ / n : NaN;
    }

    function wallAt([x, y, z], timeMs) {
      const binWidth = 0.16, center = 7, extent = binWidth * center;
      const alongX = [], alongY = [];
      function add(bins, offset, height) {
        const index = Math.trunc(offset / binWidth + center + 0.5);
        const bin = bins[index] ??= { min: height, max: height, n: 0 };
        bin.min = Math.min(bin.min, height);
        bin.max = Math.max(bin.max, height);
        ++bin.n;
      }
      function coversWall(bins) {
        let first = center, last = center;
        while (bins[first - 1]) --first;
        while (bins[last + 1]) ++last;
        if (last - first < 5) return false;
        const supported = bins.slice(first, last + 1);
        return supported.reduce((n, bin) => n + bin.n, 0) >= 8 &&
          Math.max(...supported.map(bin => bin.max)) - Math.min(...supported.map(bin => bin.min)) >= 0.25;
      }
      add(alongX, 0, z);
      add(alongY, 0, z);
      for (const [ox, oy, oz, at] of history) {
        if (timeMs - at > HISTORY_AGE_MS || oz <= groundZ + GROUND_TOLERANCE ||
            Math.abs(oz - ceilingZ) <= CEILING_TOLERANCE) continue;
        const dx = ox - x, dy = oy - y;
        if (Math.abs(dy) <= 0.06 && Math.abs(dx) <= extent) add(alongX, dx, oz);
        if (Math.abs(dx) <= 0.06 && Math.abs(dy) <= extent) add(alongY, dy, oz);
      }
      return coversWall(alongX) || coversWall(alongY);
    }

    function observe(point, timeMs, sensor = [0, 0, 0], heading = 0) {
      const [x, y, z] = point;
      const relativeZ = z - sensor[2];
      if (!Number.isFinite(groundZ) && relativeZ <= -MIN_PLANE_OFFSET) {
        groundZ = horizontalZ(point, sensor, timeMs, GROUND_TOLERANCE, true);
      }
      if (!Number.isFinite(ceilingZ) && relativeZ >= MIN_PLANE_OFFSET) {
        ceilingZ = horizontalZ(point, sensor, timeMs, CEILING_TOLERANCE, false);
      }
      let surface = 'unknown';
      if (Math.abs(z - groundZ) <= GROUND_TOLERANCE) surface = 'ground';
      else if (Math.abs(z - ceilingZ) <= CEILING_TOLERANCE) surface = 'ceiling';
      else if (z > groundZ || (!Number.isFinite(groundZ) && relativeZ > -MIN_PLANE_OFFSET)) {
        surface = wallAt(point, timeMs) ? 'wall' : 'obstacle';
      }
      const dx = x - sensor[0], dy = y - sensor[1];
      const forward = dx * Math.cos(heading) + dy * Math.sin(heading);
      const left = -dx * Math.sin(heading) + dy * Math.cos(heading);
      const risk = surface === 'ground' || surface === 'unknown' ? 'none' :
        pathRisk(groundZ, z, sensor[2], forward, left);
      history[next] = [x, y, z, timeMs];
      next = (next + 1) % HISTORY_POINTS;
      return { surface, risk, groundZ, ceilingZ };
    }

    return { observe };
  }

  return { PATH, pathRisk, createClassifier };
})();

if (typeof module !== 'undefined') module.exports = WalkingSceneDetection;
