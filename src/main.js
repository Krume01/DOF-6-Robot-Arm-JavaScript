// Главна датотека на симулаторот: сцена, робот, контролен панел (GUI), инверзна кинематика,
// анимација, Јакобијан, снимање на траекторија и WebSocket врска за надворешна контрола.
// Аглите на зглобовите (q) се во радијани, а во панелот и во пораките се во степени.
import './style.css';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js';
import GUI from 'lil-gui';
import { loadRobotConfig } from './robotConfig.js';
import { forwardKinematics, linkFrames, visualMatrix, poseFromMatrix, matrixToRows, matrixFromPose } from './kinematics.js';
import { solveIK, fkRows } from './inverseKinematics.js';
import { buildWorkspaceCloud } from './workspace.js';
import { analyzeSingularity } from './jacobian.js';
import { validateCommand } from './remoteApi.js';

async function main() {
  // 0. КОНФИГУРАЦИЈА ОД JSON (DH параметри, граници, модели)
  let cfg;
  try {
    cfg = await loadRobotConfig('/robot.json');
  } catch (err) {
    document.getElementById('app').innerHTML =
      `<pre style="color:#f88;padding:16px">Грешка при вчитување на robot.json:\n${err.message}</pre>`;
    return;
  }

  // 1. СЦЕНА
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x1a1a1f);

  // 2. КАМЕРА
  const camera = new THREE.PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.01, 100);
  camera.position.set(0.7, 0.55, 0.85); // роботот е висок околу 0,45 m

  // 3. РЕНДЕРЕР
  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.setPixelRatio(window.devicePixelRatio);
  document.getElementById('app').appendChild(renderer.domElement);

  // 4. КОНТРОЛИ НА КАМЕРАТА (орбитирање, зум, поместување)
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.target.set(0, 0.2, 0);
  controls.enableDamping = true;

  // 5. СВЕТЛО
  scene.add(new THREE.HemisphereLight(0xffffff, 0x555566, 0.9));
  const fillLight = new THREE.DirectionalLight(0xffffff, 0.5);
  fillLight.position.set(-3, 2, -2);
  scene.add(fillLight);
  const dirLight = new THREE.DirectionalLight(0xffffff, 1.0);
  dirLight.position.set(3, 5, 2);
  scene.add(dirLight);

  // 6. ПОМОШНИ ОБЈЕКТИ (мрежа и оски на светот)
  scene.add(new THREE.GridHelper(1, 20));
  scene.add(new THREE.AxesHelper(0.15));

  // 7. РОБОТ
  // Роботот има Z нагоре, а Three.js Y нагоре, па роботот е завртен за -90° околу X.
  const robotRoot = new THREE.Group();
  robotRoot.rotation.x = -Math.PI / 2;
  scene.add(robotRoot);

  const q = cfg.jointNames.map(() => 0); // тековни агли на зглобовите (rad)

  // 7a. DH скелет: координатен систем на секој зглоб и жолта линија низ зглобовите
  robotRoot.add(new THREE.AxesHelper(0.08)); // основа

  const frames = cfg.jointNames.map(() => {
    const ax = new THREE.AxesHelper(0.04);
    ax.matrixAutoUpdate = false; // позицијата ја поставуваме рачно во updateRobot
    ax.material.depthTest = false; // секогаш видливо, и преку моделите
    ax.renderOrder = 999;
    robotRoot.add(ax);
    return ax;
  });

  const skeleton = new THREE.Line(
    new THREE.BufferGeometry(),
    new THREE.LineBasicMaterial({ color: 0xffff00, depthTest: false })
  );
  skeleton.renderOrder = 999;
  skeleton.frustumCulled = false;
  robotRoot.add(skeleton);

  // 7b. STL сегменти (се вчитуваат еден по еден според robot.json)
  const robotMeshes = [];
  const loader = new STLLoader();

  // ГРИПЕР: отвореност 0 % (затворен) до 100 % (отворен). Подвижните делови во robot.json имаат
  // „keys“ = низа од визуелни поместувања (позиција + ротација) за еднакво распоредени отворености;
  // помеѓу два соседни клуча се интерполира (позиција линеарно, ротација со slerp).
  const gripper = { otvor: 39 };
  const _gp = new THREE.Vector3(), _gq = new THREE.Quaternion(), _one = new THREE.Vector3(1, 1, 1);
  function applyGripper() {
    const t = Math.min(1, Math.max(0, gripper.otvor / 100));
    robotMeshes.forEach((m) => {
      const ks = m.userData.keys;
      if (!ks) return;
      const x = t * (ks.length - 1);
      const i = Math.min(ks.length - 2, Math.floor(x));
      _gp.lerpVectors(ks[i].p, ks[i + 1].p, x - i);
      _gq.copy(ks[i].q).slerp(ks[i + 1].q, x - i);
      m.userData.visual.compose(_gp, _gq, _one);
    });
  }

  // 7b-1. ЗАШТИТА ОД СУДИР: масата (подот z = 0) и основата се цврсти пречки.
  // Од секој подвижен модел (сегменти 2..5) се зема мал број точки (темиња на мрежата);
  // позата е невозможна ако некоја точка влезе под масата или во кутијата на основата.
  const safety = { vkluceno: true };
  const collision = { parts: [], box: null, floor: 0, margin: 0.002 };

  function registerCollisionGeometry(mesh, frame, geometry) {
    const pos = geometry.attributes.position;
    if (frame === 0) {
      // кутија на основата (во координатите на роботот)
      const box = new THREE.Box3().makeEmpty();
      const v = new THREE.Vector3();
      for (let i = 0; i < pos.count; i += 3) {
        v.fromBufferAttribute(pos, i).applyMatrix4(mesh.userData.visual);
        box.expandByPoint(v);
      }
      collision.box = collision.box ? collision.box.union(box) : box;
      collision.floor = Math.min(collision.floor, collision.box.min.z);
      return;
    }
    if (frame < 2) return; // горниот дел на основата се врти во кутијата, не се проверува
    const step = Math.max(1, Math.floor(pos.count / 250)); // најмногу ~250 точки по модел
    const pts = [];
    for (let i = 0; i < pos.count; i += step) pts.push(pos.getX(i), pos.getY(i), pos.getZ(i));
    collision.parts.push({ frame, visual: mesh.userData.visual, pts });
  }

  // Враќа текст со причината ако позата qTest (rad) е невозможна, инаку null
  const _cm = new THREE.Matrix4();
  const _cv = new THREE.Vector3();
  function collisionReason(qTest) {
    if (!safety.vkluceno || !collision.box) return null;
    const Lf = linkFrames(qTest, cfg.dhParams);
    const { min, max } = collision.box;
    const zFloor = collision.floor + collision.margin;
    const zTop = max.z - collision.margin;
    for (const part of collision.parts) {
      _cm.copy(Lf[part.frame]).multiply(part.visual);
      const p = part.pts;
      for (let i = 0; i < p.length; i += 3) {
        _cv.set(p[i], p[i + 1], p[i + 2]).applyMatrix4(_cm);
        if (_cv.z < zFloor) return 'rakata bi udrila vo masata';
        if (_cv.x > min.x && _cv.x < max.x && _cv.y > min.y && _cv.y < max.y && _cv.z < zTop) {
          return 'rakata bi udrila vo osnovata';
        }
      }
    }
    return null;
  }

  // Проверка на целата патека (линеарна интерполација во просторот на зглобовите)
  function pathReason(from, to) {
    const maxDelta = Math.max(...to.map((v, i) => Math.abs(v - from[i])));
    const n = Math.max(1, Math.ceil(maxDelta / THREE.MathUtils.degToRad(2)));
    for (let k = 1; k <= n; k++) {
      const s = k / n;
      const r = collisionReason(from.map((a, i) => a + (to[i] - a) * s));
      if (r) return r;
    }
    return null;
  }

  async function loadRobotMeshes() {
    for (const m of cfg.meshes) {
      const geometry = await loader.loadAsync(`${cfg.modelsPath}${m.file}.stl`);
      const mesh = new THREE.Mesh(
        geometry,
        new THREE.MeshStandardMaterial({
          color: m.color, metalness: 0.0, roughness: 0.55,
          polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 1, // спречува треперење (z-fighting) на преклопени површини
        })
      );
      mesh.matrixAutoUpdate = false;
      mesh.userData.frame = m.frame;                         // кој сегмент го носи моделот
      mesh.userData.visual = visualMatrix(m.xyz, m.rpy);     // визуелно поместување од URDF
      if (m.keys) {
        mesh.userData.keys = m.keys.map((k) => {
          const p = new THREE.Vector3(), qt = new THREE.Quaternion(), sc = new THREE.Vector3();
          visualMatrix(k.xyz, k.rpy).decompose(p, qt, sc);
          return { p, q: qt };
        });
      }
      registerCollisionGeometry(mesh, m.frame, geometry);
      robotRoot.add(mesh);
      robotMeshes.push(mesh);
    }
    updateRobot(); // поставување на моделите во тековната поза
  }

  // 7c. Освежување на сè што зависи од аглите q (скелет, модели, поза, Јакобијан)
  const pose = { X: 0, Y: 0, Z: 0, Roll: 0, Pitch: 0, Yaw: 0 }; // заокружено, за приказ во панелот
  let lastPose = null; // точна поза на крајниот ефектор (m и степени)
  let anim = null;     // тековна анимација (ако има)

  function updateRobot() {
    // директна кинематика: поза на секој зглоб
    const T = forwardKinematics(q, cfg.dhParams);
    const points = [new THREE.Vector3(0, 0, 0)];
    T.forEach((m, i) => {
      frames[i].matrix.copy(m);
      points.push(new THREE.Vector3().setFromMatrixPosition(m));
    });
    skeleton.geometry.setFromPoints(points);

    // поза на крајниот ефектор (последната матрица)
    const e = poseFromMatrix(T[T.length - 1]);
    lastPose = e;
    pose.X = +e.x.toFixed(4);
    pose.Y = +e.y.toFixed(4);
    pose.Z = +e.z.toFixed(4);
    pose.Roll = +e.roll.toFixed(2);
    pose.Pitch = +e.pitch.toFixed(2);
    pose.Yaw = +e.yaw.toFixed(2);

    // позиција на STL моделите: систем на сегментот · визуелно поместување
    const L = linkFrames(q, cfg.dhParams);
    applyGripper();
    robotMeshes.forEach((m) => {
      m.matrix.copy(L[m.userData.frame]).multiply(m.userData.visual);
    });
    updateJacobianPanel();
    if (socket && socket.readyState === WebSocket.OPEN) pushState(); // јави на надворешниот клиент
  }

  // 7d. ЛИЗГАЧИ (границите доаѓаат од JSON)
  const gui = new GUI({ title: 'Zglobovi (stepeni)' });
  const angles = {}; // вредности на лизгачите (степени)
  const sliderCtrls = [];
  cfg.jointNames.forEach((name, i) => {
    angles[name] = 0;
    const { min, max } = cfg.limits[i];
    sliderCtrls.push(
      gui.add(angles, name, min, max, 1).onChange((v) => {
        anim = null; // рачно поместување ја прекинува анимацијата
        // лизгачот запира на последната позиција без судир (масата/основата се пречка)
        const from = q[i];
        const to = THREE.MathUtils.degToRad(v);
        const trial = [...q];
        let ok = from, reason = null;
        const n = Math.max(1, Math.ceil(Math.abs(to - from) / THREE.MathUtils.degToRad(0.5)));
        for (let k = 1; k <= n; k++) {
          trial[i] = from + (to - from) * (k / n);
          reason = collisionReason(trial);
          if (reason) break;
          ok = trial[i];
        }
        q[i] = ok;
        if (reason) {
          angles[name] = +THREE.MathUtils.radToDeg(ok).toFixed(1);
          sliderCtrls[i].updateDisplay();
          ik.status = 'Blokirano: ' + reason;
        }
        updateRobot();
      })
    );
  });

  // Лизгач за гриперот (отвора/затвора клештите; не е зглоб на раката)
  const gripperCtrl = gui.add(gripper, 'otvor', 0, 100, 1).name('Griper (otvor %)').onChange(() => updateRobot());

  // Приказ на позата на крајниот ефектор (само за читање, се освежува автоматски)
  const posFolder = gui.addFolder('Kraen efektor');
  ['X', 'Y', 'Z'].forEach((k) => posFolder.add(pose, k).name(k + ' (m)').listen().disable());
  ['Roll', 'Pitch', 'Yaw'].forEach((k) => posFolder.add(pose, k).name(k + ' (°)').listen().disable());

  gui.add(safety, 'vkluceno').name('Zastita od sudir (masa)');

  const view = { skelet: true };
  gui.add(view, 'skelet').name('Prikazi DH skelet').onChange((v) => {
    skeleton.visible = v;
    frames.forEach((f) => (f.visible = v));
  });

  // 7e. ИНВЕРЗНА КИНЕМАТИКА
  const target = { X: 0.2147, Y: 0.0619, Z: 0.2272, Roll: 0, Pitch: 80, Yaw: 20 }; // целна поза (m, степени), остварлива во границите на зглобовите
  const ik = { status: 'Pritisni "Resi IK"', solution: '-' };
  // Статусот е предолг за тесното поле во панелот, па се прикажува и во посебна кутија долу лево
  const statusBox = document.createElement('div');
  statusBox.style.cssText = 'position:fixed;left:22px;bottom:22px;max-width:560px;padding:10px 14px;' +
    'background:rgba(20,20,25,0.85);color:#9fd36b;font:14px monospace;border-radius:6px;pointer-events:none;';
  document.body.appendChild(statusBox);
  let lastStatus = '';
  let solutions = []; // пронајдените решенија, подредени по растојание од тековната поза

  // маркер на целта (магента сфера + оски)
  const targetMarker = new THREE.AxesHelper(0.04);
  targetMarker.matrixAutoUpdate = false;
  targetMarker.material.depthTest = false;
  targetMarker.renderOrder = 1000;
  const targetSphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.006),
    new THREE.MeshBasicMaterial({ color: 0xff00ff, depthTest: false })
  );
  targetSphere.matrixAutoUpdate = false;
  targetSphere.renderOrder = 1000;
  robotRoot.add(targetMarker, targetSphere);

  const targetMatrix = () =>
    matrixFromPose(target.X, target.Y, target.Z, target.Roll, target.Pitch, target.Yaw);

  function updateTargetMarker() {
    const m = targetMatrix();
    targetMarker.matrix.copy(m);
    targetSphere.matrix.copy(m);
  }

  // 7f. РАБОТЕН ПРОСТОР (workspace)
  const wsSettings = { prikazi: false, tocki: 30000, golemina: 0.006, jasnost: 0.8 };
  let wsCloud = null;

  function rebuildWorkspace() {
    if (wsCloud) {
      robotRoot.remove(wsCloud);
      wsCloud.geometry.dispose();
      wsCloud.material.dispose();
    }
    wsCloud = buildWorkspaceCloud(cfg, wsSettings.tocki, (qq) => collisionReason(qq) === null); // без точки под масата/во основата
    wsCloud.material.size = wsSettings.golemina;
    wsCloud.material.opacity = wsSettings.jasnost;
    wsCloud.visible = wsSettings.prikazi;
    robotRoot.add(wsCloud);
  }

  const wsFolder = gui.addFolder('Raboten prostor (workspace)');
  wsFolder.add(wsSettings, 'prikazi').name('Prikazi workspace').onChange((v) => {
    if (!wsCloud) rebuildWorkspace(); // се гради дури при првото вклучување
    wsCloud.visible = v;
  });
  wsFolder.add(wsSettings, 'tocki', 2000, 60000, 1000).name('Broj tocki').onFinishChange(() => {
    rebuildWorkspace();
  });
  wsFolder.add(wsSettings, 'golemina', 0.002, 0.02, 0.001).name('Golemina na tocki').onChange((v) => {
    if (wsCloud) wsCloud.material.size = v;
  });
  wsFolder.add(wsSettings, 'jasnost', 0.1, 1, 0.05).name('Jasnost').onChange((v) => {
    if (wsCloud) wsCloud.material.opacity = v;
  });

  // Поставува агли на роботот (rad) и ги освежува лизгачите
  function applyQ(qNew) {
    qNew.forEach((v, i) => {
      q[i] = v;
      angles[cfg.jointNames[i]] = +THREE.MathUtils.radToDeg(v).toFixed(1);
    });
    sliderCtrls.forEach((c) => c.updateDisplay());
    updateRobot();
  }

  // Најмало растојание меѓу два агли (rad), со внимание на прескокот околу ±180°
  const angDiff = (a, b) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));
  // Вкупно растојание на решение од тековните агли (за избор на најблиското решение)
  const distanceToCurrent = (s) => s.q.reduce((sum, v, i) => sum + angDiff(v, q[i]), 0);

  const ikFolder = gui.addFolder('Inverzna kinematika');
  // Опсези според спецификацијата: X и Y од -1.5 до 1.5 m, Z од -2 до 2 m
  const targetRange = { X: 1.5, Y: 1.5, Z: 2 };
  ['X', 'Y', 'Z'].forEach((k) =>
    ikFolder
      .add(target, k, -targetRange[k], targetRange[k], 0.001)
      .name('Cel ' + k + ' (m)')
      .onChange(updateTargetMarker)
  );
  ['Roll', 'Pitch', 'Yaw'].forEach((k) =>
    ikFolder.add(target, k, -180, 180, 1).name('Cel ' + k + ' (°)').onChange(updateTargetMarker)
  );
  ikFolder.add(ik, 'status').name('Status').listen().disable();

  // ПРИБЛИЖНО РЕШЕНИЕ: рака со 4 зглоба не може да постигне секоја ориентација. Кога нема точно
  // решение (или е надвор од границите/во судир), се бара најблиската дозволена поза:
  // позицијата има предност, ориентацијата се приближува колку што може.
  // Метод: случајни обиди во границите, па фино подесување по зглоб (чекор се преполовува).
  function approximateIK(T) {
    const lo = cfg.limits.map((l) => THREE.MathUtils.degToRad(l.min));
    const hi = cfg.limits.map((l) => THREE.MathUtils.degToRad(l.max));
    const evalQ = (qq) => {
      const F = fkRows(qq, cfg.dhParams);
      const dp = Math.hypot(F[3] - T[3], F[7] - T[7], F[11] - T[11]);
      let tr = 0;
      for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) tr += T[r * 4 + c] * F[r * 4 + c];
      const ang = Math.acos(Math.max(-1, Math.min(1, (tr - 1) / 2)));
      return { cost: dp + 0.005 * ang, dp, ang };
    };
    const seeds = [];
    const cur = evalQ(q);
    if (!collisionReason(q)) seeds.push({ q: [...q], ...cur });
    for (let k = 0; k < 3000; k++) {
      const qq = lo.map((l, i) => l + Math.random() * (hi[i] - l));
      const e = evalQ(qq);
      seeds.push({ q: qq, ...e });
    }
    seeds.sort((a, b) => a.cost - b.cost);
    const free = [];
    for (const s of seeds) {
      if (!collisionReason(s.q)) free.push(s);
      if (free.length >= 8) break;
    }
    let best = null;
    for (const s of free) {
      let cq = [...s.q], ce = s, step = 0.3;
      for (let it = 0; it < 600 && step > 1e-4; it++) {
        let improved = false;
        for (let i = 0; i < cq.length; i++) {
          for (const sg of [1, -1]) {
            const t = [...cq];
            t[i] = Math.min(hi[i], Math.max(lo[i], t[i] + sg * step));
            if (t[i] === cq[i]) continue;
            const e = evalQ(t);
            if (e.cost < ce.cost - 1e-12 && !collisionReason(t)) { cq = t; ce = { q: t, ...e }; improved = true; }
          }
        }
        if (!improved) step *= 0.5;
      }
      if (!best || ce.cost < best.cost) best = { q: cq, cost: ce.cost, dp: ce.dp, ang: ce.ang };
    }
    return best;
  }
  let approxNote = '';

  // Ја решава инверзната кинематика за целта и го придвижува роботот до најблиското решение
  function solveAndShow() {
    updateTargetMarker();
    approxNote = '';
    const all = solveIK(matrixToRows(targetMatrix()), cfg.dhParams);
    // се задржуваат само решенијата чии агли се во границите на зглобовите (еквивалентно ±360°)
    solutions = all.filter((s) =>
      s.q.every((v, i) =>
        nearestEquivalent(0, v, THREE.MathUtils.degToRad(cfg.limits[i].min), THREE.MathUtils.degToRad(cfg.limits[i].max)) !== null
      )
    );
    // се отфрлаат решенијата во кои роботот би влегол во масата или во основата
    solutions = solutions.filter((s) => collisionReason(s.q) === null);
    if (solutions.length === 0) {
      // нема точно решение: се бара најблиска дозволена поза
      const Trows = matrixToRows(targetMatrix());
      const ap = approximateIK(Trows);
      const why = Trows[11] < collision.floor ? 'celta e pod masata'
        : ap && ap.dp > 0.002 ? 'celta e nadvor od dosegot' : 'orientacijata e priblizna';
      if (!ap) {
        ik.status = 'Nema dozvolena poza (celta e pod masata ili vo osnovata)';
        setSolutionList(['-'], '-');
        return;
      }
      solutions = [{ q: ap.q, base: '~', elbow: '~' }];
      approxNote = ` | ${why}`;
      setSolutionList(['1: Priblizno resenie'], '1: Priblizno resenie');
      ik.status = 'Priblizno resenie...';
      moveTo(ap.q);
      return;
    }
    solutions.sort((a, b) => distanceToCurrent(a) - distanceToCurrent(b));
    // опис на секое решение: избор за основата и за лактот
    const labels = solutions.map(
      (s, i) => `${i + 1}: Osnova ${s.base}, Zglob 1 ${s.elbow}`
    );
    ik.status = `Najdeni ${solutions.length} resenija`;
    setSolutionList(labels, labels[0]);
    moveTo(solutions[0].q); // анимирано движење до најблиското решение
  }

  // Ја копира тековната поза на крајниот ефектор во целта
  function copyCurrentPose() {
    if (!lastPose) return;
    Object.assign(target, {
      X: lastPose.x, Y: lastPose.y, Z: lastPose.z,
      Roll: lastPose.roll, Pitch: lastPose.pitch, Yaw: lastPose.yaw,
    });
    ikFolder.controllers.forEach((c) => c.updateDisplay());
    updateTargetMarker();
  }

  ikFolder.add({ f: solveAndShow }, 'f').name('Resi IK');
  ikFolder.add({ f: copyCurrentPose }, 'f').name('Cel = tekovna poza');

  // Паѓачкото мени со решенија мора да е последно во папката (се пресоздава при секое решавање)
  let solCtrl = null;
  function setSolutionList(labels, selected) {
    if (solCtrl) solCtrl.destroy();
    ik.solution = selected;
    solCtrl = ikFolder.add(ik, 'solution', labels).name('Resenie').onChange((label) => {
      const idx = labels.indexOf(label);
      if (idx >= 0) moveTo(solutions[idx].q);
    });
  }
  setSolutionList(['-'], '-');

  // 7g. АНИМАЦИЈА (движење од тековна до целна поза)
  const motion = { animiraj: true, brzina: 90 }; // брзина во степени во секунда

  // Го наоѓа еквивалентниот агол (±360°) на 'targetAngle' што е најблиску до 'current'
  // и е во границите [min, max] (сите во rad). Враќа null ако нема таков.
  function nearestEquivalent(current, targetAngle, min, max) {
    let best = null;
    for (let k = -2; k <= 2; k++) {
      const c = targetAngle + k * 2 * Math.PI;
      if (c < min - 1e-9 || c > max + 1e-9) continue;
      if (best === null || Math.abs(c - current) < Math.abs(best - current)) best = c;
    }
    return best;
  }

  // Се повикува кога роботот ќе стигне до целта: приказ на грешката и порака до надворешниот клиент
  function reportArrival() {
    const err = Math.hypot(lastPose.x - target.X, lastPose.y - target.Y, lastPose.z - target.Z) * 1000;
    ik.status = approxNote
      ? (err <= 0.5
        ? `Pozicijata e stignata (greska ${err.toFixed(2)} mm)${approxNote}`
        : `Celta NE e stignata, do nea ostanuvaat ${err.toFixed(1)} mm${approxNote}`)
      : `Stignato (greska ${err.toFixed(3)} mm), resenija: ${solutions.length}`;
    // јави на надворешниот клиент (ако има WebSocket врска)
    wsSend({
      type: 'arrived',
      error_mm: +err.toFixed(3),
      pose: {
        x: lastPose.x, y: lastPose.y, z: lastPose.z,
        roll: lastPose.roll, pitch: lastPose.pitch, yaw: lastPose.yaw,
      },
    });
  }

  // Започнува движење до зададени агли (rad), со или без анимација
  function moveTo(qTarget) {
    // за секој зглоб се зема еквивалентен агол најблиску до тековниот (кратка патека)
    const to = qTarget.map((v, i) => {
      const lim = cfg.limits[i];
      const r = nearestEquivalent(
        q[i], v, THREE.MathUtils.degToRad(lim.min), THREE.MathUtils.degToRad(lim.max)
      );
      return r === null ? v : r;
    });

    // патеката не смее да минува низ масата или основата
    const blocked = pathReason([...q], to);
    if (blocked) {
      anim = null;
      ik.status = 'Blokirano: ' + blocked;
      wsSend({ type: 'error', message: 'Blokirano: ' + blocked });
      return;
    }

    // без анимација: директно поставување на целните агли
    if (!motion.animiraj) {
      anim = null;
      applyQ(to);
      if (traj.snimaj) {
        trajectory = [];
        recordSample(0); // без анимација има само крајна поза
      }
      reportArrival();
      return;
    }

    const maxDelta = Math.max(...to.map((v, i) => Math.abs(v - q[i])));
    // smoothstep има најголема брзина 1.5x од просечната, затоа се множи со 1.5
    const seconds = Math.max(0.3, (1.5 * maxDelta) / THREE.MathUtils.degToRad(motion.brzina));
    anim = { from: [...q], to, t0: performance.now(), duration: seconds * 1000 };
    if (traj.snimaj) {
      trajectory = [];
      recordSample(0); // почетна поза
    }
    ik.status = 'Animacija...';
  }

  // Еден чекор од анимацијата (интерполација во просторот на зглобовите).
  // Се повикува од animate() и од резервниот тајмер (кога прозорецот е скриен).
  function stepAnimation() {
    if (!anim) return;
    const t = Math.min(1, (performance.now() - anim.t0) / anim.duration);
    const s = t * t * (3 - 2 * t); // меко почнување и завршување (smoothstep)
    applyQ(anim.from.map((a, i) => a + (anim.to[i] - a) * s));
    if (traj.snimaj) {
      // се запишува само ако времето е ново (тајмерот и цртањето не прават двоен запис)
      const sec = (t * anim.duration) / 1000;
      const last = trajectory[trajectory.length - 1];
      if (!last || +sec.toFixed(3) > last.t) recordSample(sec);
    }
    if (t >= 1) {
      anim = null;
      reportArrival();
    }
  }

  const animFolder = gui.addFolder('Animacija');
  animFolder.add(motion, 'animiraj').name('Animiraj dvizenje');
  animFolder.add(motion, 'brzina', 10, 180, 5).name('Brzina (°/s)');

  // 7h. ЈАКОБИЈАН И СИНГУЛАРИТЕТИ (панел горе лево)
  const jacPanel = document.createElement('div');
  jacPanel.style.cssText =
    'position:fixed;left:12px;top:12px;padding:10px 12px;background:rgba(20,20,26,.88);' +
    'color:#ddd;font:12px/1.5 monospace;border-radius:6px;';
  document.body.appendChild(jacPanel);

  const jacSettings = { prikazi: true };
  const jacFolder = gui.addFolder('Jakobijan');
  jacFolder.add(jacSettings, 'prikazi').name('Prikazi Jakobijan').onChange((v) => {
    jacPanel.style.display = v ? 'block' : 'none';
  });

  // Го исцртува Јакобијанот, det(JᵀJ), σ_min и статусот на сингуларитет за тековните агли
  function updateJacobianPanel() {
    const r = analyzeSingularity(q, cfg.dhParams);
    const rowNames = ['vx', 'vy', 'vz', 'wx', 'wy', 'wz'];
    let html = `<b>Jakobijan J (6x${cfg.jointNames.length})</b><br><table style="border-collapse:collapse">`;
    html += '<tr><td></td>' + cfg.jointNames.map((_, i) => `<td style="padding:0 6px;color:#8ab">q${i + 1}</td>`).join('') + '</tr>';
    r.J.forEach((row, k) => {
      html += `<tr><td style="color:#8ab">${rowNames[k]}</td>` +
        row.map((v) => `<td style="padding:0 6px;text-align:right">${v.toFixed(3)}</td>`).join('') + '</tr>';
    });
    html += '</table>';
    html += `det(JᵀJ) = ${r.det.toExponential(2)}<br>σ_min = ${r.smin.toFixed(4)}<br>`;
    html += r.near
      ? `<span style="color:#f66"><b>SINGULARITET</b>${r.types.length ? ' (' + r.types.join(', ') + ')' : ''}</span>`
      : '<span style="color:#6c6">Nema singularitet</span>';
    jacPanel.innerHTML = html;
  }

  // 7i. ТРАЕКТОРИЈА (снимање и експорт)
  const traj = { snimaj: true, broj: 0 };
  let trajectory = []; // запишани примероци од последното движење

  // Запис на тековната поза (t = време од почетокот на движењето, во секунди)
  function recordSample(t) {
    trajectory.push({
      t: +t.toFixed(3),
      q: q.map((v) => +THREE.MathUtils.radToDeg(v).toFixed(3)),
      x: +lastPose.x.toFixed(5), y: +lastPose.y.toFixed(5), z: +lastPose.z.toFixed(5),
      roll: +lastPose.roll.toFixed(3), pitch: +lastPose.pitch.toFixed(3), yaw: +lastPose.yaw.toFixed(3),
    });
    traj.broj = trajectory.length;
  }

  // Трајекторијата како CSV текст (еден ред по примерок)
  function trajectoryCSV() {
    const header = ['t_s', ...q.map((_, i) => `q${i + 1}_deg`), 'x_m', 'y_m', 'z_m', 'roll_deg', 'pitch_deg', 'yaw_deg'];
    const rows = trajectory.map((s) => [s.t, ...s.q, s.x, s.y, s.z, s.roll, s.pitch, s.yaw].join(','));
    return [header.join(','), ...rows].join('\n');
  }

  // Го симнува текстот како датотека во прелистувачот
  function downloadFile(filename, text, mime) {
    const blob = new Blob([text], { type: mime });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = filename;
    a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 1000);
  }

  function exportJSON() {
    if (trajectory.length === 0) { ik.status = 'Nema snimena traektorija'; return; }
    const data = {
      robot: cfg.name,
      jointNames: cfg.jointNames,
      units: { t: 's', q: 'deg', position: 'm', orientation: 'deg' },
      target: { ...target },
      samples: trajectory,
    };
    downloadFile('trajektorija.json', JSON.stringify(data, null, 2), 'application/json');
  }

  function exportCSV() {
    if (trajectory.length === 0) { ik.status = 'Nema snimena traektorija'; return; }
    downloadFile('trajektorija.csv', trajectoryCSV(), 'text/csv');
  }

  const trajFolder = gui.addFolder('Trajektorija');
  trajFolder.add(traj, 'snimaj').name('Snimaj dvizenje');
  trajFolder.add(traj, 'broj').name('Broj zapisi').listen().disable();
  trajFolder.add({ f: exportJSON }, 'f').name('Export JSON');
  trajFolder.add({ f: exportCSV }, 'f').name('Export CSV');
  trajFolder.add({ f: () => { trajectory = []; traj.broj = 0; } }, 'f').name('Izbrisi snimka');

  // 7j. WEBSOCKET (надворешна контрола на симулаторот)
  // Протокол: погледни README. Команди: get_state, set_joints, move_to.
  // Одговори: state, accepted, arrived, error.
  const wsInfo = { url: 'ws://localhost:8080', status: 'Isklucen' };
  let socket = null;
  let lastPush = 0; // време на последното испраќање на состојбата

  // Испраќа JSON порака, само ако врската е отворена
  function wsSend(obj) {
    if (socket && socket.readyState === WebSocket.OPEN) socket.send(JSON.stringify(obj));
  }

  // Тековна состојба на роботот (аглите во степени, позиција во метри)
  function currentState() {
    const sing = analyzeSingularity(q, cfg.dhParams);
    return {
      type: 'state',
      q: q.map((v) => +THREE.MathUtils.radToDeg(v).toFixed(3)),
      pose: {
        x: lastPose.x, y: lastPose.y, z: lastPose.z,
        roll: lastPose.roll, pitch: lastPose.pitch, yaw: lastPose.yaw,
      },
      gripper: gripper.otvor,
      singular: sing.near,
      moving: anim !== null,
    };
  }

  // Ја испраќа состојбата најмногу 10 пати во секунда (за да не се затрупа врската)
  function pushState() {
    const now = performance.now();
    if (now - lastPush < 100) return;
    lastPush = now;
    wsSend(currentState());
  }

  // Обработка на порака од надворешен клиент
  function handleCommand(text) {
    let msg;
    try {
      msg = JSON.parse(text);
    } catch {
      wsSend({ type: 'error', message: 'Losh JSON' });
      return;
    }
    // пораките со "type" (state/arrived/...) се одговори, не команди - се игнорираат
    if (msg && typeof msg.type === 'string' && !msg.cmd) return;

    const v = validateCommand(msg, cfg.limits);
    if (!v.ok) {
      wsSend({ type: 'error', message: v.error });
      return;
    }

    if (v.cmd === 'get_state') {
      wsSend(currentState());
    } else if (v.cmd === 'set_joints') {
      anim = null;
      const qNew = v.angles.map((d) => THREE.MathUtils.degToRad(d));
      const blocked = collisionReason(qNew);
      if (blocked) {
        wsSend({ type: 'error', message: 'Blokirano: ' + blocked });
        return;
      }
      applyQ(qNew);
      wsSend(currentState());
    } else if (v.cmd === 'set_gripper') {
      gripper.otvor = v.percent;
      gripperCtrl.updateDisplay();
      updateRobot();
      wsSend(currentState());
    } else if (v.cmd === 'move_to') {
      Object.assign(target, { X: v.x, Y: v.y, Z: v.z, Roll: v.roll, Pitch: v.pitch, Yaw: v.yaw });
      ikFolder.controllers.forEach((c) => c.updateDisplay());
      solveAndShow();
      if (solutions.length === 0) {
        wsSend({ type: 'error', message: 'Nema resenie (celta e nadvor od dosegot)' });
        return;
      }
      if (v.solution !== undefined) {
        if (v.solution > solutions.length) {
          wsSend({ type: 'error', message: `Postojat samo ${solutions.length} resenija` });
          return;
        }
        moveTo(solutions[v.solution - 1].q); // бројот одговара на листата во GUI
      }
      wsSend({ type: 'accepted', solutions: solutions.length });
    }
  }

  function wsConnect() {
    if (socket) return;
    wsInfo.status = 'Povrzuvanje...';
    try {
      socket = new WebSocket(wsInfo.url);
    } catch {
      wsInfo.status = 'Neispraven URL';
      socket = null;
      return;
    }
    socket.onopen = () => { wsInfo.status = 'Povrzan'; wsSend(currentState()); };
    socket.onmessage = (e) => handleCommand(e.data);
    socket.onerror = () => { wsInfo.status = 'Greska (dali raboti serverot?)'; };
    socket.onclose = () => {
      socket = null;
      if (wsInfo.status === 'Povrzan') wsInfo.status = 'Isklucen';
    };
  }

  function wsDisconnect() {
    if (socket) socket.close();
  }

  const wsApiFolder = gui.addFolder('WebSocket');
  wsApiFolder.add(wsInfo, 'url').name('URL');
  wsApiFolder.add({ f: wsConnect }, 'f').name('Povrzi');
  wsApiFolder.add({ f: wsDisconnect }, 'f').name('Prekini');
  wsApiFolder.add(wsInfo, 'status').name('Status').listen().disable();

  // Почетна состојба
  updateTargetMarker();
  updateRobot();
  loadRobotMeshes();

  // 8. ПРИЛАГОДУВАЊЕ НА ПРОЗОРЕЦОТ
  window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });

  // 9. АНИМАЦИСКА ПЕТЉА
  function animate() {
    requestAnimationFrame(animate);
    stepAnimation();
    if (ik.status !== lastStatus) { lastStatus = ik.status; statusBox.textContent = ik.status; }
    controls.update();
    renderer.render(scene, camera);
  }
  animate();

  // Резервен тајмер: кога прозорецот е скриен, requestAnimationFrame запира, па движењето
  // и пораката "arrived" би чекале. Тајмерот го довршува движењето и без цртање.
  // Се поставува само еднаш (надвор од animate).
  setInterval(stepAnimation, 200);
}

main();