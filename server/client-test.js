// Пример на надворешен клиент за симулаторот. Старт: node server/client-test.js
// Претходно: стартувај го серверот (node server/server.js), отвори го симулаторот во
// прелистувач и кликни „Povrzi" во папката WebSocket.
// Друга адреса на серверот: URL=ws://127.0.0.1:8080 node server/client-test.js
import WebSocket from 'ws';

const ws = new WebSocket(process.env.URL || 'ws://localhost:8080');

// Испраќа JSON порака и ја печати во терминалот
const send = (o) => { console.log('->', JSON.stringify(o)); ws.send(JSON.stringify(o)); };

ws.on('open', () => {
  send({ cmd: 'get_state' }); // прашува за тековната состојба
  // по 1 секунда бара придвижување до целна поза (m и степени)
  setTimeout(() => send({ cmd: 'move_to', x: 0.4, y: 0.2, z: 0.3, roll: 180, pitch: 0, yaw: 0 }), 1000);
});

ws.on('message', (data) => {
  const msg = JSON.parse(data.toString());
  if (msg.type === 'state') return; // состојбата пристигнува често, па не се печати
  console.log('<-', JSON.stringify(msg));
  // 'arrived' = роботот стигна до целта, 'error' = командата е одбиена; во двата случаја завршуваме
  if (msg.type === 'arrived' || msg.type === 'error') ws.close();
});

ws.on('error', (e) => console.log('Greska:', e.message));

// Ако нема одговор за 15 секунди, пријави грешка. Тајмерот се прекинува кога врската ќе се затвори.
const timer = setTimeout(() => {
  console.log('Nema odgovor (dali e otvoren simulatorot i kliknat "Povrzi"?)');
  process.exit(1);
}, 15000);
ws.on('close', () => clearTimeout(timer));