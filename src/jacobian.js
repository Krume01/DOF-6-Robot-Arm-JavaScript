// Јакобијан и анализа на сингуларитети за ротациска рака со произволен број зглобови (DH).
// За 4-зглобната рака Јакобијанот е 6x4, па не е квадратен: determinanta на J не постои.
// Затоа како мерка за близина до сингуларитет се користат σ_min (најмалата сингуларна
// вредност на J) и det(JᵀJ) (производ на квадратите на сите сингуларни вредности).

const mul = (A, B) => {
  const C = new Array(16).fill(0);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += A[i * 4 + k] * B[k * 4 + j];
      C[i * 4 + j] = s;
    }
  return C;
};

// DH матрица (ред по ред): Rz(theta) · Tz(d) · Tx(a) · Rx(alpha)
function dhRows(t, d, a, al) {
  const ct = Math.cos(t), st = Math.sin(t), ca = Math.cos(al), sa = Math.sin(al);
  return [ct, -st * ca, st * sa, a * ct, st, ct * ca, -ct * sa, a * st, 0, sa, ca, d, 0, 0, 0, 1];
}

// DH агол на зглобот i: q + offset (offset е во rad, по подразбирање 0)
const theta = (q, dh, i) => q[i] + (dh[i].offset || 0);

/**
 * Јакобијан 6xn (редови: vx, vy, vz, wx, wy, wz; колони: зглобови 1..n)
 * во координатниот систем на основата.
 */
export function jacobian(q, dh) {
  const n = dh.length;
  const frames = [[1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]];
  let T = frames[0];
  for (let i = 0; i < n; i++) {
    T = mul(T, dhRows(theta(q, dh, i), dh[i].d, dh[i].a, dh[i].alpha));
    frames.push(T);
  }
  const pe = [T[3], T[7], T[11]]; // позиција на крајниот ефектор
  const J = Array.from({ length: 6 }, () => new Array(n).fill(0));
  for (let i = 0; i < n; i++) {
    const F = frames[i]; // систем i-1: неговата z-оска е оската на зглобот i
    const z = [F[2], F[6], F[10]];
    const o = [F[3], F[7], F[11]];
    const r = [pe[0] - o[0], pe[1] - o[1], pe[2] - o[2]];
    // линеарен дел = z x (pe - o), аголен дел = z
    const v = [z[1] * r[2] - z[2] * r[1], z[2] * r[0] - z[0] * r[2], z[0] * r[1] - z[1] * r[0]];
    for (let k = 0; k < 3; k++) {
      J[k][i] = v[k];
      J[k + 3][i] = z[k];
    }
  }
  return J;
}

/** Determinanta со Гаусова елиминација (за квадратна матрица). */
export function determinant(M) {
  const n = M.length;
  const A = M.map((r) => r.slice());
  let det = 1;
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r][c]) > Math.abs(A[p][c])) p = r;
    if (Math.abs(A[p][c]) < 1e-14) return 0;
    if (p !== c) { [A[p], A[c]] = [A[c], A[p]]; det = -det; }
    det *= A[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = A[r][c] / A[c][c];
      for (let k = c; k < n; k++) A[r][k] -= f * A[c][k];
    }
  }
  return det;
}

// JᵀJ (n x n): се користи и за σ_min и за det(JᵀJ)
function gram(J) {
  const n = J[0].length;
  return Array.from({ length: n }, (_, i) =>
    Array.from({ length: n }, (_, j) => {
      let s = 0;
      for (let k = 0; k < J.length; k++) s += J[k][i] * J[k][j];
      return s;
    })
  );
}

/** Најмала сингуларна вредност: корен од најмалата сопствена вредност на JᵀJ (Јакоби метод). */
export function sigmaMin(J) {
  const A = gram(J);
  const n = A.length;
  for (let sweep = 0; sweep < 60; sweep++) {
    let off = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += A[i][j] * A[i][j];
    if (off < 1e-22) break;
    for (let p = 0; p < n; p++)
      for (let r = p + 1; r < n; r++) {
        if (Math.abs(A[p][r]) < 1e-18) continue;
        const th = (A[r][r] - A[p][p]) / (2 * A[p][r]);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < n; k++) { const a = A[k][p], b = A[k][r]; A[k][p] = c * a - s * b; A[k][r] = s * a + c * b; }
        for (let k = 0; k < n; k++) { const a = A[p][k], b = A[r][k]; A[p][k] = c * a - s * b; A[r][k] = s * a + c * b; }
      }
  }
  let m = Infinity;
  for (let i = 0; i < n; i++) m = Math.min(m, A[i][i]);
  return Math.sqrt(Math.max(0, m));
}

/**
 * Анализа на сингуларитети: det(JᵀJ), σ_min и тип на сингуларитет.
 * Типови за раката OmArm (q во rad, без offset):
 *  - 'Zglob 1' : лактот е исправен или свиткан (сегментите 2 и 3 се на иста права)
 *  - 'Osnova'  : центарот на зглобот (почеток на системот 3) е на вертикалната оска на
 *                основата, па ротацијата на основата не го менува неговото место
 */
export function analyzeSingularity(q, dh) {
  const J = jacobian(q, dh);
  const det = determinant(gram(J)); // det(JᵀJ) >= 0
  const smin = sigmaMin(J);
  const types = [];
  // сите агли на DH (q + offset) за точен геометриски услов
  const n = dh.length;
  let T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  const Tw = []; // Tw[i] = T0i
  for (let i = 0; i < n; i++) {
    T = mul(T, dhRows(theta(q, dh, i), dh[i].d, dh[i].a, dh[i].alpha));
    Tw.push(T);
  }
  // лактот: DH агол на зглобот 3 е q3 (offset 0), па sin(q3) = 0 значи исправена права
  if (n >= 3 && Math.abs(Math.sin(q[2])) < 0.05) types.push('Zglob 1');
  // основата: почетокот на системот 3 (зглоб на рамената) е на оската z на основата
  if (n >= 3 && Math.hypot(Tw[2][3], Tw[2][7]) < 0.01) types.push('Osnova');
  return { J, det, smin, types, near: types.length > 0 || smin < 1e-3 };
}