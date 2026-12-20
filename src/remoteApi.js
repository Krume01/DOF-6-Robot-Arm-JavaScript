// Проверка на командите што доаѓаат преку WebSocket од надворешна програма.
// Командите се JSON објекти со поле "cmd". Аглите се во степени, должините во метри.
//   {"cmd":"get_state"}
//   {"cmd":"set_joints","angles":[a1,...,aN]}          N = број на зглобови во robot.json
//   {"cmd":"move_to","x":..,"y":..,"z":..,"roll":..,"pitch":..,"yaw":..,"solution":1}  (solution по избор)
//   {"cmd":"set_gripper","percent":0..100}              отвореност на гриперот
const MAX_DISTANCE = 5; // m: подалечни цели се одбиваат

const isNum = (v) => typeof v === 'number' && Number.isFinite(v);

/**
 * @param {object} msg    разбрана JSON порака
 * @param {{min:number,max:number}[]} limits граници на зглобовите (степени), по еден за секој зглоб
 * @returns {{ok:true, cmd:string, ...}|{ok:false, error:string}}
 */
export function validateCommand(msg, limits) {
  if (!msg || typeof msg !== 'object' || typeof msg.cmd !== 'string') {
    return { ok: false, error: 'Nedostasuva "cmd"' };
  }
  switch (msg.cmd) {
    case 'get_state':
      return { ok: true, cmd: 'get_state' };

    case 'set_joints': {
      const n = limits.length;
      if (!Array.isArray(msg.angles) || msg.angles.length !== n || !msg.angles.every(isNum)) {
        return { ok: false, error: `"angles" mora da e niza od ${n} broevi` };
      }
      for (let i = 0; i < n; i++) {
        if (msg.angles[i] < limits[i].min || msg.angles[i] > limits[i].max) {
          return { ok: false, error: `Zglob ${i + 1}: agol ${msg.angles[i]} e nadvor od granicite [${limits[i].min}, ${limits[i].max}]` };
        }
      }
      return { ok: true, cmd: 'set_joints', angles: msg.angles };
    }

    case 'move_to': {
      const keys = ['x', 'y', 'z', 'roll', 'pitch', 'yaw'];
      if (!keys.every((k) => isNum(msg[k]))) {
        return { ok: false, error: '"move_to" bara 6 broevi: x, y, z, roll, pitch, yaw' };
      }
      if (Math.hypot(msg.x, msg.y, msg.z) > MAX_DISTANCE) {
        return { ok: false, error: `Celta e podaleku od ${MAX_DISTANCE} m` };
      }
      if (msg.solution !== undefined && !(Number.isInteger(msg.solution) && msg.solution >= 1)) {
        return { ok: false, error: '"solution" mora da e cel broj >= 1' };
      }
      return { ok: true, cmd: 'move_to', x: msg.x, y: msg.y, z: msg.z, roll: msg.roll, pitch: msg.pitch, yaw: msg.yaw, solution: msg.solution };
    }

    case 'set_gripper':
      if (!isNum(msg.percent) || msg.percent < 0 || msg.percent > 100) {
        return { ok: false, error: '"percent" mora da e broj od 0 do 100' };
      }
      return { ok: true, cmd: 'set_gripper', percent: msg.percent };

    default:
      return { ok: false, error: `Nepoznata komanda: ${msg.cmd}` };
  }
}