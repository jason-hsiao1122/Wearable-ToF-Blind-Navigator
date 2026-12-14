const DepthGrid = (() => {
  const SIZE = 24;
  const CELL_DEG = 5;
  const STALE_MS = 2500;
  const indexOf = (theta, phi) => {
    if (!Number.isFinite(theta) || !Number.isFinite(phi) || theta < 30 || theta > 150 || Math.abs(phi) > 60) return -1;
    const col = Math.min(SIZE - 1, Math.floor((60 - phi) / CELL_DEG));
    const row = Math.min(SIZE - 1, Math.floor((theta - 30) / CELL_DEG));
    return row * SIZE + col;
  };

  function create() {
    const cells = Array(SIZE * SIZE).fill(null);
    let scanId = null;
    const clear = () => { cells.fill(null); scanId = null; };
    function observe(fields) {
      if (fields.length < 15 || fields.slice(6, 10).some(field => !field) || !fields[14]) return;
      const scan = Number(fields[6]), id = Number(fields[7]), stamp = Number(fields[14]);
      const theta = Number(fields[8]), phi = Number(fields[9]);
      const index = indexOf(theta, phi);
      if (index < 0 || !Number.isSafeInteger(scan) || !Number.isSafeInteger(id) || !Number.isFinite(stamp)) return;
      if (scanId !== scan) { clear(); scanId = scan; }
      if (cells[index] && id <= cells[index].id) return;
      const valid = fields[12] === '1' && fields[10] !== '' && Number.isFinite(Number(fields[10]));
      cells[index] = { id, stamp, theta, phi, valid, r: valid ? Number(fields[10]) : null,
        code: fields[5], reason: fields[13], strength: fields[11] };
    }
    return { cells, clear, observe };
  }
  return { SIZE, STALE_MS, indexOf, create };
})();

if (typeof module !== 'undefined') module.exports = DepthGrid;
