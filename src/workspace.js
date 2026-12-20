// Облак од точки што го прикажува работниот простор (workspace) на раката.
// Секоја точка е позиција на врвот на раката за случајни агли на зглобовите.
import * as THREE from 'three';
import { fkRows } from './inverseKinematics.js'; // директна кинематика (враќа T06 како 16 броја)

/**
 * Гради облак од точки што го прикажува работниот простор на раката.
 *
 * Метод (Monte Carlo): се земаат случајни агли на зглобовите во рамки на границите од
 * robot.json, со директна кинематика се пресметува каде завршува врвот на раката и таа
 * точка се црта. Многу точки заедно ја покажуваат обвивката на дофатот.
 * Позите што не се дозволени (судир со масата или основата) се прескокнуваат.
 * Бојата зависи од растојанието до основата (сино-зелено = близу, портокалово = далеку).
 *
 * @param {object} cfg    конфигурација од loadRobotConfig (dhParams, limits во степени)
 * @param {number} count  број на точки (повеќе точки = погуст, но побавен приказ)
 * @param {(q:number[])=>boolean} [isValid] проверка дали позата е дозволена (по избор)
 * @returns {THREE.Points} објект што се додава на сцената (во системот на роботот)
 */
export function buildWorkspaceCloud(cfg, count = 20000, isValid = null) {
  const positions = new Float32Array(count * 3); // x, y, z за секоја точка
  const radii = new Float32Array(count);         // растојание од основата за боење
  const q = new Array(cfg.dhParams.length);
  let maxR = 0;
  let n = 0;                                     // колку точки се прифатени
  const maxTries = count * 10;                   // заштита од бесконечна петља

  for (let tries = 0; n < count && tries < maxTries; tries++) {
    // случајни агли рамномерно во границите на секој зглоб (границите се во степени)
    for (let j = 0; j < q.length; j++) {
      const { min, max } = cfg.limits[j];
      q[j] = THREE.MathUtils.degToRad(min + Math.random() * (max - min));
    }
    if (isValid && !isValid(q)) continue; // поза во маса/основа: не се цртa
    const T = fkRows(q, cfg.dhParams); // T[3], T[7], T[11] = X, Y, Z на врвот
    positions[n * 3] = T[3];
    positions[n * 3 + 1] = T[7];
    positions[n * 3 + 2] = T[11];
    radii[n] = Math.hypot(T[3], T[7], T[11]);
    if (radii[n] > maxR) maxR = radii[n];
    n++;
  }

  // Боја по растојание од основата: сино-зелена (близу) -> портокалова (далеку), малку пригушена
  const colors = new Float32Array(n * 3);
  const color = new THREE.Color();
  for (let i = 0; i < n; i++) {
    const t = maxR > 0 ? radii[i] / maxR : 0;
    color.setHSL(0.60 - 0.56 * t, 1.0, 0.45);
    colors.set([color.r, color.g, color.b], i * 3);
  }

  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(positions.slice(0, n * 3), 3));
  geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));

  // Мали заоблени точки со меки рабови (наместо големи квадрати). Адитивното мешање прави
  // погусто место да свети посилно, па се гледа обликот на работниот простор.
  const material = new THREE.PointsMaterial({
    size: 0.006,
    map: softDot(),
    vertexColors: true,
    transparent: true,
    opacity: 0.8,
    alphaTest: 0.01,
    blending: THREE.AdditiveBlending,
    depthWrite: false, // полупровидните точки не се пречат меѓусебно
  });

  const cloud = new THREE.Points(geometry, material);
  cloud.frustumCulled = false; // облакот не се крие кога камерата е блиску
  return cloud;
}

// Текстура на мек круг (бел радијален градиент), се користи за изглед на точките
function softDot() {
  const size = 64;
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const g = canvas.getContext('2d');
  const grad = g.createRadialGradient(size / 2, size / 2, 0, size / 2, size / 2, size / 2);
  grad.addColorStop(0, 'rgba(255,255,255,1)');
  grad.addColorStop(0.45, 'rgba(255,255,255,0.7)');
  grad.addColorStop(1, 'rgba(255,255,255,0)');
  g.fillStyle = grad;
  g.fillRect(0, 0, size, size);
  return new THREE.CanvasTexture(canvas);
}