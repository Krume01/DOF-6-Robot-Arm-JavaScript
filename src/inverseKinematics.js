// Аналитичка инверзна кинематика за 4-зглобната рака (OmArm 6-DOF Robotic Arm, без навалување на клештата), DH параметри од robot.json.
// Матриците се 4x4 „ред по ред“ (row-major): низа од 16 броја.
//
// Зглобови: q1 = основа (ротација околу вертикалата), q2 = лакот, q3 = зглоб 1 (долниот зглоб на
// подлактицата), q4 = зглоб 2 (кружно вртење лево-десно околу оската на подлактицата; клештата
// се прицврстени на него). Клештата не се навалуваат сами, па оската на клештата е иста како
// подлактицата.
//
// q2 и q3 се вртат околу паралелни хоризонтални оски во вертикална рамнина што ја врти основата.
// Позицијата на врвот на клештата ја определуваат q1, q2 и q3 (рамнински проблем со две рачки).
// q4 се бира за да се приближи колку што може до целната ориентација. „error.rot“ ја покажува
// преостанатата разлика во ориентацијата (оската на клештата не може слободно да се насочи).

const PI = Math.PI;
const clamp1 = (x) => Math.max(-1, Math.min(1, x));
const normAngle = (a) => {
  let r = (a + PI) % (2 * PI);
  if (r < 0) r += 2 * PI;
  return r - PI;
};

function mul(A, B) {
  const C = new Array(16).fill(0);
  for (let i = 0; i < 4; i++)
    for (let j = 0; j < 4; j++) {
      let s = 0;
      for (let k = 0; k < 4; k++) s += A[i * 4 + k] * B[k * 4 + j];
      C[i * 4 + j] = s;
    }
  return C;
}

// DH матрица (ред по ред): Rz(theta) · Tz(d) · Tx(a) · Rx(alpha)
function dhRows(theta, d, a, alpha) {
  const ct = Math.cos(theta), st = Math.sin(theta);
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  return [ct, -st * ca, st * sa, a * ct, st, ct * ca, -ct * sa, a * st, 0, sa, ca, d, 0, 0, 0, 1];
}

// Директна кинематика: T05 како 16 броја. DH аголот е q + offset.
export function fkRows(q, dh) {
  let T = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
  for (let i = 0; i < dh.length; i++) {
    T = mul(T, dhRows(q[i] + (dh[i].offset || 0), dh[i].d, dh[i].a, dh[i].alpha));
  }
  return T;
}

// Грешка помеѓу две позе: позиција (m) и ориентација (макс. разлика во ротационата матрица)
export function poseError(A, B) {
  let pos = 0, rot = 0;
  for (const i of [3, 7, 11]) pos = Math.max(pos, Math.abs(A[i] - B[i]));
  for (const i of [0, 1, 2, 4, 5, 6, 8, 9, 10]) rot = Math.max(rot, Math.abs(A[i] - B[i]));
  return { pos, rot };
}

/**
 * Ја решава IK. T = целна матрица 4x4 (16 броја, ред по ред), dh = dhParams од JSON.
 * Враќа низа од до 4 решенија:
 *   { q:[4 агли во rad], base:'napred'|'nazad', elbow:'gore'|'dolu', error:{pos,rot} }
 * Изборите се: основата гледа кон целта или спротивно, и лактот нагоре или надолу.
 */
export function solveIK(T, dh, eps = 1e-9) {
  if (dh.length !== 4) return [];
  const H = dh[0].d;     // висина на оската на лактот над подот
  const A1 = dh[0].a;    // странично поместување од вертикалната оска на основата
  const D2 = dh[1].d + dh[2].d; // поместување на оската на подлактицата од вертикалната оска (по оската на лактот)
  const L1 = dh[1].a;    // лакот -> зглоб 1
  const L2 = dh[3].d;    // зглоб 1 -> врв на клештата (по подлактицата)

  const P = [T[3], T[7], T[11]];
  const rho = Math.hypot(P[0], P[1]);
  if (rho < Math.abs(D2) - 1e-12) return [];
  const gamma = Math.atan2(P[1], P[0]);
  const s = rho > 1e-12 ? clamp1(D2 / rho) : 0;
  const dot = (u, v) => u[0] * v[0] + u[1] * v[1] + u[2] * v[2];

  const out = [];
  [0, 1].forEach((flip) => {
    const q1 = normAngle(flip === 0 ? gamma - Math.asin(s) : gamma - PI + Math.asin(s));
    const c1 = Math.cos(q1), s1 = Math.sin(q1);
    const wr = P[0] * c1 + P[1] * s1 - A1;
    const wz = P[2] - H;
    const c3 = (wr * wr + wz * wz - L1 * L1 - L2 * L2) / (2 * L1 * L2);
    if (Math.abs(c3) > 1 + eps) return; // надвор од досег
    const acos3 = Math.acos(clamp1(c3));
    const signs = acos3 < 1e-9 ? [1] : [1, -1];
    signs.forEach((sg) => {
      const q3 = sg * acos3;
      const q2 = Math.atan2(wr, wz) - Math.atan2(L2 * Math.sin(q3), L1 + L2 * Math.cos(q3));
      // q4: најдобро приближување на целната ориентација со вртење околу оската на клештата
      const Rpre = fkRows([q1, q2, q3, 0], dh);
      const rp0 = [Rpre[0], Rpre[4], Rpre[8]], rp1 = [Rpre[1], Rpre[5], Rpre[9]];
      const t0 = [T[0], T[4], T[8]];
      const q4 = Math.atan2(dot(rp1, t0), dot(rp0, t0));
      const q = [q1, q2, q3, q4].map(normAngle);
      const elbowUp = (wr * L1 * Math.cos(q2) - wz * L1 * Math.sin(q2)) >= 0;
      out.push({
        q,
        base: flip === 0 ? 'napred' : 'nazad',
        elbow: elbowUp ? 'gore' : 'dolu',
        error: poseError(fkRows(q, dh), T),
      });
    });
  });
  return out;
}