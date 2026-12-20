// Кинематика на роботска рака: DH матрици, директна кинематика и работа со поза.
// Конвенции: должини во метри; аглите на зглобовите (q) и DH аглите во радијани;
// Roll/Pitch/Yaw се во степени (само во poseFromMatrix и matrixFromPose).
import * as THREE from 'three';

/**
 * Хомогена матрица 4x4 за еден зглоб според стандардната Denavit-Hartenberg конвенција:
 * T = Rz(theta) · Tz(d) · Tx(a) · Rx(alpha)
 * @param {number} theta агол на зглобот (rad)
 * @param {number} d     поместување по оската z (m)
 * @param {number} a     должина на сегментот по оската x (m)
 * @param {number} alpha завртување на оската z околу x (rad)
 * @returns {THREE.Matrix4} трансформација од системот i-1 кон системот i
 */
export function dhMatrix(theta, d, a, alpha) {
  const ct = Math.cos(theta), st = Math.sin(theta);
  const ca = Math.cos(alpha), sa = Math.sin(alpha);
  const m = new THREE.Matrix4();
  // set() ги прима елементите ред по ред
  m.set(
    ct, -st * ca,  st * sa, a * ct,
    st,  ct * ca, -ct * sa, a * st,
    0,   sa,       ca,      d,
    0,   0,        0,       1
  );
  return m;
}

/**
 * Директна кинематика: за дадени агли q ја враќа позата на секој зглоб во однос на основата.
 * Резултат: [T01, T01·T12, ..., T01·...·T56]; последниот елемент е позата на крајниот ефектор.
 * Секој зглоб може да има "offset" (rad): DH аголот е тогаш theta = q + offset. Така q = 0
 * е удобна нулта поза на роботот, а не позата што ја дава DH конвенцијата.
 * @param {number[]} q        агли на зглобовите (rad)
 * @param {{a:number, alpha:number, d:number, offset?:number}[]} dhParams DH параметри (alpha и offset во rad)
 * @returns {THREE.Matrix4[]}
 */
export function forwardKinematics(q, dhParams) {
  const result = [];
  let T = new THREE.Matrix4(); // почнуваме од основата (единична матрица)
  for (let i = 0; i < dhParams.length; i++) {
    const { a, alpha, d, offset = 0 } = dhParams[i];
    T = T.clone().multiply(dhMatrix(q[i] + offset, d, a, alpha)); // се множи оддесно: T_i = T_(i-1) · A_i
    result.push(T);
  }
  return result;
}

/**
 * Координатни системи за поставување на STL сегментите.
 * frames[0] е основата; frames[k] = D(k-1) · Rz(q_k + offset_k) · Tz(d_k), каде D е производот на
 * претходните DH матрици. Ова е системот на зглобот k пред да се применат a и alpha, и е
 * тој во кој се дефинирани визуелните поместувања од URDF.
 * @returns {THREE.Matrix4[]} dhParams.length + 1 матрици
 */
export function linkFrames(q, dhParams) {
  const frames = [new THREE.Matrix4()];
  let D = new THREE.Matrix4();
  for (let k = 0; k < dhParams.length; k++) {
    const { a, alpha, d, offset = 0 } = dhParams[k];
    const theta = q[k] + offset;
    const L = D.clone()
      .multiply(new THREE.Matrix4().makeRotationZ(theta))
      .multiply(new THREE.Matrix4().makeTranslation(0, 0, d));
    frames.push(L);
    D = D.clone().multiply(dhMatrix(theta, d, a, alpha));
  }
  return frames;
}

/**
 * Визуелно поместување на STL модел во однос на системот на неговиот сегмент.
 * Следи „origin" од URDF: translacija · Rz(yaw) · Ry(pitch) · Rx(roll).
 * @param {number[]} xyz поместување (m)
 * @param {number[]} rpy ротација [roll, pitch, yaw] (rad)
 */
export function visualMatrix(xyz, rpy) {
  return new THREE.Matrix4()
    .makeTranslation(xyz[0], xyz[1], xyz[2])
    .multiply(new THREE.Matrix4().makeRotationZ(rpy[2]))
    .multiply(new THREE.Matrix4().makeRotationY(rpy[1]))
    .multiply(new THREE.Matrix4().makeRotationX(rpy[0]));
}

/**
 * Позиција и ориентација (Roll/Pitch/Yaw) од матрица 4x4.
 * Конвенција: R = Rz(yaw) · Ry(pitch) · Rx(roll), па pitch е во опсег [-90°, 90°].
 * @param {THREE.Matrix4} m
 * @returns {{x:number, y:number, z:number, roll:number, pitch:number, yaw:number}} x,y,z во m; агли во степени
 */
export function poseFromMatrix(m) {
  const e = m.elements; // Three.js чува по колони: e[колона*4 + ред]
  const r00 = e[0], r10 = e[1], r20 = e[2];
  const r01 = e[4], r11 = e[5], r21 = e[6];
  const r22 = e[10];

  const pitch = Math.atan2(-r20, Math.sqrt(r00 * r00 + r10 * r10));
  let roll, yaw;
  if (Math.abs(Math.cos(pitch)) < 1e-6) {
    // Gimbal lock (pitch = ±90°): roll и yaw ротираат околу иста оска и не може да се
    // разделат. Произволно се зема roll = 0, а yaw ја носи целата ротација.
    roll = 0;
    yaw = Math.atan2(-r01, r11);
  } else {
    roll = Math.atan2(r21, r22);
    yaw = Math.atan2(r10, r00);
  }
  const deg = (v) => (v * 180) / Math.PI;
  return {
    x: e[12], y: e[13], z: e[14],
    roll: deg(roll), pitch: deg(pitch), yaw: deg(yaw),
  };
}

/**
 * THREE.Matrix4 (чува по колони) -> низа од 16 броја ред по ред.
 * Овој формат го користи инверзната кинематика (inverseKinematics.js).
 */
export function matrixToRows(m) {
  const e = m.elements;
  return [e[0], e[4], e[8], e[12], e[1], e[5], e[9], e[13], e[2], e[6], e[10], e[14], 0, 0, 0, 1];
}

/**
 * Матрица од позиција (m) и Roll/Pitch/Yaw (степени): R = Rz(yaw) · Ry(pitch) · Rx(roll).
 * Обратна операција од poseFromMatrix.
 */
export function matrixFromPose(x, y, z, rollDeg, pitchDeg, yawDeg) {
  const r = THREE.MathUtils.degToRad;
  return new THREE.Matrix4()
    .makeRotationZ(r(yawDeg))
    .multiply(new THREE.Matrix4().makeRotationY(r(pitchDeg)))
    .multiply(new THREE.Matrix4().makeRotationX(r(rollDeg)))
    .setPosition(x, y, z);
}