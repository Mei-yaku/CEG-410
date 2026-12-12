// Truss analysis by the method of joints.
// Sign convention: member force positive = tension, negative = compression.
// Loads: fx positive to the right, fy positive downward. Reactions: positive = right / up.

const TOL = 1e-9;

function gauss(A, b) {
  const n = b.length;
  const m = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(m[r][c]) > Math.abs(m[p][c])) p = r;
    if (Math.abs(m[p][c]) < TOL) return null;
    [m[c], m[p]] = [m[p], m[c]];
    for (let r = c + 1; r < n; r++) {
      const f = m[r][c] / m[c][c];
      for (let k = c; k <= n; k++) m[r][k] -= f * m[c][k];
    }
  }
  const x = Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = m[r][n];
    for (let k = r + 1; k < n; k++) s -= m[r][k] * x[k];
    x[r] = s / m[r][r];
  }
  return x;
}

export const jointName = (i) => String.fromCharCode(65 + i);

export function analyzeTruss(joints, members) {
  const num = (v, what) => {
    const n = Number(v);
    if (String(v).trim() === '' || !Number.isFinite(n)) throw new Error(`Enter a number for ${what}.`);
    return n;
  };
  const J = joints.map((j, i) => ({
    name: jointName(i),
    x: num(j.x, `X of joint ${jointName(i)}`),
    y: num(j.y, `Y of joint ${jointName(i)}`),
    fx: num(j.fx, `horizontal load at joint ${jointName(i)}`),
    fy: num(j.fy, `vertical load at joint ${jointName(i)}`),
    support: j.support,
  }));

  J.forEach((a, i) => J.slice(i + 1).forEach((b) => {
    if (Math.hypot(a.x - b.x, a.y - b.y) < 1e-6) throw new Error(`Joints ${a.name} and ${b.name} are at the same point.`);
  }));

  const seen = new Set();
  const M = members.map((m) => {
    const a = J[m.start];
    const b = J[m.end];
    if (!a || !b) throw new Error('A member is connected to a missing joint.');
    if (m.start === m.end) throw new Error(`A member starts and ends at joint ${a.name}.`);
    const key = [m.start, m.end].sort((p, q) => p - q).join('-');
    const name = a.name + b.name;
    if (seen.has(key)) throw new Error(`Member ${name} is entered twice.`);
    seen.add(key);
    const L = Math.hypot(b.x - a.x, b.y - a.y);
    return { name, start: m.start, end: m.end, L };
  });

  const R = [];
  J.forEach((j, i) => {
    if (j.support === 'pinned') R.push({ joint: i, dir: 'x', name: `${j.name}x` });
    if (j.support === 'pinned' || j.support === 'roller') R.push({ joint: i, dir: 'y', name: `${j.name}y` });
  });

  const unknowns = M.length + R.length;
  const equations = 2 * J.length;
  const count = `m + r = ${M.length} + ${R.length} = ${unknowns}, 2j = ${equations}`;
  if (unknowns < equations) throw new Error(`Unstable truss (${count}). Add members or supports.`);
  if (unknowns > equations) throw new Error(`Statically indeterminate truss (${count}). The method of joints cannot solve it.`);

  // One row for each of sum Fx = 0 and sum Fy = 0 at every joint
  const A = Array.from({ length: equations }, () => Array(unknowns).fill(0));
  const rhs = Array(equations).fill(0);
  M.forEach((m, k) => {
    const a = J[m.start];
    const b = J[m.end];
    const c = (b.x - a.x) / m.L;
    const s = (b.y - a.y) / m.L;
    A[2 * m.start][k] = c;
    A[2 * m.start + 1][k] = s;
    A[2 * m.end][k] = -c;
    A[2 * m.end + 1][k] = -s;
  });
  R.forEach((r, k) => { A[2 * r.joint + (r.dir === 'y' ? 1 : 0)][M.length + k] = 1; });
  J.forEach((j, i) => {
    rhs[2 * i] = -j.fx;
    rhs[2 * i + 1] = j.fy;
  });

  const solution = gauss(A, rhs);
  if (!solution) throw new Error(`Geometrically unstable truss (${count}). Rearrange the members or supports.`);
  const clean = (v) => (Math.abs(v) < 1e-7 ? 0 : v);
  const x = solution.map(clean);

  return {
    joints: J,
    members: M.map((m, k) => ({ ...m, force: x[k] })),
    reactions: R.map((r, k) => ({ ...r, value: x[M.length + k] })),
    count,
    steps: buildSteps(J, M, R, A, rhs, x),
  };
}

// Writes out the hand-calculation order: reactions first, then joint by joint
function buildSteps(J, M, R, A, rhs, x) {
  const f = (v) => (Math.abs(v) < 5e-4 ? 0 : v).toFixed(3);
  const signed = (v) => (v < 0 && f(v) !== '0.000' ? `- ${f(-v)}` : `+ ${f(Math.abs(v))}`);
  const steps = [];
  const known = new Set();

  // With three reaction components the whole truss gives them directly
  if (R.length === 3) {
    const pin = R.find((r) => r.dir === 'x');
    if (pin) {
      const o = J[pin.joint];
      const roller = R.find((r) => r.dir === 'y' && r.joint !== pin.joint);
      const sumFx = J.reduce((s, j) => s + j.fx, 0);
      const sumFy = J.reduce((s, j) => s + j.fy, 0);
      const moment = J.reduce((s, j) => s + j.fy * (j.x - o.x) + j.fx * (j.y - o.y), 0);
      if (roller && Math.abs(J[roller.joint].x - o.x) > 1e-9) {
        const k = R.indexOf(roller);
        const lines = [
          `ΣM about ${o.name} = 0 (clockwise positive): load moments = ${f(moment)} kN·m`,
          `${roller.name} × ${f(J[roller.joint].x - o.x)} = ${f(moment)}, so ${roller.name} = ${f(x[M.length + k])} kN`,
          `ΣFy = 0: ${R.filter((r) => r.dir === 'y').map((r) => r.name).join(' + ')} = ${f(sumFy)}, so ${o.name}y = ${f(x[M.length + R.findIndex((r) => r.name === `${o.name}y`)])} kN`,
          `ΣFx = 0: ${pin.name} ${signed(sumFx)} = 0, so ${pin.name} = ${f(x[M.length + R.indexOf(pin)])} kN`,
        ];
        steps.push({ title: 'Support reactions (whole truss)', lines });
        R.forEach((_, i) => known.add(M.length + i));
      }
    }
  }

  const remaining = new Set(J.map((_, i) => i));
  while (known.size < x.length) {
    const unknownAt = (i) => {
      const cols = new Set();
      [2 * i, 2 * i + 1].forEach((row) => A[row].forEach((v, k) => { if (Math.abs(v) > 1e-9 && !known.has(k)) cols.add(k); }));
      return [...cols];
    };
    const next = [...remaining].find((i) => {
      const u = unknownAt(i);
      if (u.length === 1) return true;
      if (u.length !== 2) return false;
      const det = A[2 * i][u[0]] * A[2 * i + 1][u[1]] - A[2 * i][u[1]] * A[2 * i + 1][u[0]];
      return Math.abs(det) > 1e-9;
    });
    if (next === undefined) {
      steps.push({ title: 'Remaining joints', lines: ['No joint has only two unknowns left, so these equations are solved simultaneously.'] });
      break;
    }
    const found = unknownAt(next);
    const label = (k) => (k < M.length ? `F${M[k].name}` : R[k - M.length].name);
    const lines = ['ΣFx', 'ΣFy'].map((axis, d) => {
      const row = 2 * next + d;
      const terms = [];
      A[row].forEach((v, k) => {
        if (Math.abs(v) < 1e-9) return;
        const value = known.has(k) ? `(${f(x[k])})` : label(k);
        const coef = Math.abs(Math.abs(v) - 1) < 1e-9 ? '' : `${f(Math.abs(v))}·`;
        terms.push(`${v < 0 ? '-' : '+'} ${coef}${value}`);
      });
      if (Math.abs(rhs[row]) > 1e-9) terms.push(signed(-rhs[row]));
      return `${axis} = 0:  ${terms.length ? terms.join(' ').replace(/^\+ /, '') : '0'} = 0`;
    });
    lines.push(`Result: ${found.map((k) => `${label(k)} = ${f(x[k])} kN`).join(',  ')}`);
    steps.push({ title: `Joint ${J[next].name}`, lines });
    found.forEach((k) => known.add(k));
    remaining.delete(next);
  }
  return steps;
}
