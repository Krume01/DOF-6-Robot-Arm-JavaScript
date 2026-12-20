// Вчитување и проверка на конфигурацијата на роботот од robot.json.
// Во JSON аглите се во степени; овде DH аглите (alpha, offset) и ротациите на моделите (rpy)
// се претвораат во радијани, а границите на зглобовите остануваат во степени.
const toRad = (deg) => (deg * Math.PI) / 180;

/**
 * Го вчитува robot.json и го претвора во формат што го користи остатокот од кодот.
 * Очекувана структура на фајлот:
 *   name, modelsPath (опционално),
 *   joints: N x { name, dh: {a, alpha, d, offset (опционално)}, limits: {min, max} },
 *   meshes: x { file, frame, xyz, rpy, color (опционално) }
 * "offset" (степени) е поместување на аголот: DH аголот е theta = q + offset. Така q = 0 е
 * удобна нулта поза на роботот (на пр. исправена рака), а не позата што ја дава DH.
 * @param {string} url патека до JSON фајлот
 * @returns {Promise<{name:string, modelsPath:string, jointNames:string[],
 *   dhParams:{a:number, alpha:number, d:number, offset:number}[], limits:{min:number, max:number}[],
 *   meshes:{file:string, frame:number, xyz:number[], rpy:number[], color:string}[]}>}
 * @throws {Error} ако фајлот не може да се вчита или нема очекувана структура
 */
export async function loadRobotConfig(url = '/robot.json') {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`Не може да се вчита ${url} (HTTP ${res.status})`);
  const raw = await res.json();

  // Проверка на структурата (ротациска рака со 3 до 7 зглобови)
  if (!Array.isArray(raw.joints) || raw.joints.length < 3 || raw.joints.length > 7) {
    throw new Error('robot.json: „joints“ мора да има од 3 до 7 зглоба');
  }
  if (!Array.isArray(raw.meshes)) {
    throw new Error('robot.json: недостасува „meshes“');
  }

  return {
    name: raw.name,
    modelsPath: raw.modelsPath ?? '/Models/', // стандардна патека ако не е зададена
    jointNames: raw.joints.map((j) => j.name),
    dhParams: raw.joints.map((j) => ({
      a: j.dh.a,                       // m
      alpha: toRad(j.dh.alpha),        // степени -> rad
      d: j.dh.d,                       // m
      offset: toRad(j.dh.offset ?? 0), // степени -> rad (по подразбирање 0)
    })),
    limits: raw.joints.map((j) => ({ min: j.limits.min, max: j.limits.max })), // степени
    meshes: raw.meshes.map((m) => ({
      file: m.file,              // име на STL фајлот без наставка
      frame: m.frame,            // на кој координатен систем (сегмент) му припаѓа
      xyz: m.xyz,                // поместување (m)
      rpy: m.rpy.map(toRad),     // ротација (степени -> rad)
      color: m.color ?? '#999999',
      // опционално: ключни позиции на подвижен дел (грипер), од затворен до отворен
      keys: m.keys ? m.keys.map((k) => ({ xyz: k.xyz, rpy: k.rpy.map(toRad) })) : undefined,
    })),
  };
}