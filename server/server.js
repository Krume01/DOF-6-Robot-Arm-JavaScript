// WebSocket „централа": секоја порака од еден клиент се препраќа до сите други клиенти.
// Клиенти: прелистувачот (симулаторот) и надворешни програми.
// Серверот не знае ништо за роботот, само препраќа. Логиката е во симулаторот.
// Старт: node server/server.js   (порта 8080, или PORT=9000 node server/server.js)
import { WebSocketServer } from 'ws';

const PORT = Number(process.env.PORT) || 8080;

// host 127.0.0.1: достапно само од истиот компјутер (безбедно за локален развој);
// maxPayload: пораки поголеми од 64 KB се одбиваат
const wss = new WebSocketServer({ port: PORT, host: '127.0.0.1', maxPayload: 64 * 1024 });

wss.on('connection', (ws) => {
  console.log(`Povrzan klient. Vkupno klienti: ${wss.clients.size}`);

  // Препраќање: пораката оди до сите други отворени клиенти, но не и назад до испраќачот
  ws.on('message', (data) => {
    const text = data.toString();
    for (const client of wss.clients) {
      if (client !== ws && client.readyState === 1) client.send(text); // 1 = OPEN
    }
  });

  ws.on('close', () => console.log(`Klient se iskluci. Vkupno klienti: ${wss.clients.size}`));
  ws.on('error', (err) => console.log('Greska na klient:', err.message));
});

console.log(`WebSocket server raboti na ws://localhost:${PORT}`);