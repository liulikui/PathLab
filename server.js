import { createServer } from 'node:http';
import { createReadStream, existsSync } from 'node:fs';
import { stat } from 'node:fs/promises';
import { resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { execFile, spawn } from 'node:child_process';
import { createInterface } from 'node:readline';

const root = fileURLToPath(new URL('.', import.meta.url));
const assets = new Map([['html', 'text/html'], ['css', 'text/css'], ['js', 'text/javascript']]);
const port = Number(process.env.PATHLAB_PORT ?? 4173);
const executable = process.platform === 'win32' ? 'pathlab_demo.exe' : 'pathlab_demo';
const worker = process.env.PATHLAB_DEMO_BIN ??
  ['build/Release', 'build'].map(dir => resolve(root, dir, executable)).find(existsSync);
const labExecutable = process.platform === 'win32' ? 'pathlab_lab.exe' : 'pathlab_lab';
const lab = process.env.PATHLAB_LAB_BIN ?? ['build/examples/Release', 'build/examples', 'build/install/bin']
  .map(dir => resolve(root, dir, labExecutable)).find(existsSync);
const labTasks = new Set(['c-example', 'cpp-example', 'tests', 'full']);
const exampleSources = new Set(['/examples/integrate.c', '/examples/integrate.cpp']);
let activeWorkers = 0;
let labRunning = false;
let nextLive = 0;
const liveSessions = new Map();

function isLocalPost(req) {
  return req.method === 'POST' && req.headers['x-pathlab'] === '1' &&
    req.headers.host === '127.0.0.1:' + port &&
    (!req.headers.origin || req.headers.origin === 'http://' + req.headers.host);
}

async function runLab(req, res) {
  function send(status, text) {
    res.writeHead(status, { 'Content-Type': 'text/plain; charset=utf-8' }).end(text);
  }
  if (!isLocalPost(req)) return send(403, '仅接受当前本地会话的请求。');
  if (!lab) return send(503, '请先构建 pathlab_lab，再重启演示服务。');
  let task = '';
  for await (const chunk of req) {
    task += chunk;
    if (task.length > 32) return send(413, '任务名过长。');
  }
  if (!labTasks.has(task)) return send(400, '未知的示例或测试。');
  if (labRunning) return send(503, '另一个测试正在运行。');
  labRunning = true;
  execFile(lab, ['--' + task], { timeout: 120000, maxBuffer: 128 * 1024, windowsHide: true },
    (error, stdout, stderr) => {
      labRunning = false;
      send(error ? 422 : 200, stdout || stderr || (error ? '原生程序执行失败。' : '运行通过。'));
    });
}

async function native(req, res) {
  function send(status, value) {
    res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' }).end(JSON.stringify(value));
  }
  if (!isLocalPost(req)) return send(403, { error: '仅接受当前本地会话的请求。' });
  if (!worker) return send(503, { error: '请先构建 pathlab_demo，再重启演示服务' });
  if (activeWorkers >= 4) return send(503, { error: '原生计算忙，请稍后重试' });
  const parts = [];
  let size = 0;
  const binary = req.headers['content-type'] === 'application/octet-stream';
  for await (const chunk of req) {
    size += chunk.length;
    if (size > (binary ? 17 : 4) * 1024 * 1024 + 1024) return send(413, { error: '地图数据超出预览限制' });
    parts.push(chunk);
  }
  const input = Buffer.concat(parts, size);
  if (binary ? ![51, 53, 54, 55].includes(input[0]) || input[1] !== 32 : !/^[0-9a-f ]+$/.test(input.toString())) {
    return send(400, { error: '地图数据格式错误' });
  }
  if (activeWorkers >= 4) return send(503, { error: '原生计算忙，请稍后重试' });
  activeWorkers++;
  const child = execFile(worker, [], { timeout: 120000, maxBuffer: 32 * 1024 * 1024, windowsHide: true },
    (error, stdout, stderr) => {
      activeWorkers--;
      if (error) {
        if (stderr.includes('Invalid or overlapping unit spawn')) return send(422, { error: '编组起点空间不足' });
        console.error('PathLab worker:', stderr.trim() || error.message);
        return send(422, { error: '原生寻路运行失败' });
      }
      res.writeHead(200, { 'Content-Type': 'application/json; charset=utf-8' }).end(stdout);
    });
  child.stdin.on('error', () => {});
  child.stdin.end(input);
}

async function liveRts(req, res, pathname) {
  const send = (status, payload) => res.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8' })
    .end(JSON.stringify(payload));
  if (!isLocalPost(req)) return send(403, { error: '仅接受当前本地会话的请求。' });
  const [, , , verb, token] = pathname.split('/');
  const id = verb === 'start' ? ++nextLive : Number(token);
  const close = (key, live) => {
    liveSessions.delete(key);
    live?.child.kill();
  };
  if (verb === 'close') {
    close(id, liveSessions.get(id));
    return send(200, {});
  }
  if (verb !== 'start' && verb !== 'step') return send(404, { error: '未知 RTS 接口' });
  if (!worker) return send(503, { error: '请先构建 pathlab_demo' });
  const parts = [];
  let size = 0;
  for await (const chunk of req) {
    size += chunk.length;
    if (size > (verb === 'start' ? 17 * 1024 * 1024 : 512 * 1024)) return send(413, { error: 'RTS 请求过大' });
    parts.push(chunk);
  }
  let live = liveSessions.get(id);
  if (verb === 'start') {
    for (const [key, session] of liveSessions) {
      if (!session.busy && Date.now() - session.used > 30 * 60 * 1000) close(key, session);
    }
    if (liveSessions.size >= 4) return send(503, { error: 'RTS 会话数已达上限' });
    const child = spawn(worker, ['--rts-session'], { windowsHide: true });
    child.stdin.on('error', () => {});
    child.stderr.resume();
    const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]();
    live = { child, lines };
    liveSessions.set(id, live);
    child.once('error', () => close(id, live));
    child.once('exit', () => liveSessions.delete(id));
  }
  if (!live) return send(404, { error: 'RTS 会话已关闭' });
  if (live.busy) return send(409, { error: 'RTS 帧还在计算中' });
  live.busy = true;
  live.used = Date.now();
  const timeout = setTimeout(() => close(id, live), 120000);
  try {
    live.child.stdin.write(Buffer.concat([Buffer.from(size + '\n'), ...parts]));
    const { value, done } = await live.lines.next();
    if (done) throw Error('RTS worker stopped');
    const packet = JSON.parse(value);
    return send(200, verb === 'start' ? { id, packet } : packet);
  } catch {
    close(id, live);
    return send(422, { error: 'RTS 实时模拟失败' });
  } finally {
    clearTimeout(timeout);
    live.busy = false;
  }
}

createServer(async (req, res) => {
  const pathname = (req.url ?? '/').split('?')[0];
  if (pathname === '/api/native') {
    try { await native(req, res); } catch { res.destroy(); }
    return;
  }
  if (pathname.startsWith('/api/rts/')) {
    try { await liveRts(req, res, pathname); } catch { res.destroy(); }
    return;
  }
  if (pathname === '/api/session') {
    const send = info => res.writeHead(200, { 'Content-Type': 'application/json', 'Cache-Control': 'no-store' })
      .end(JSON.stringify({ desktop: false, ...info }));
    if (!worker) return send({});
    const child = execFile(worker, ['--version'], { timeout: 3000, maxBuffer: 1024, windowsHide: true },
      (error, output) => {
        const [version, commit] = output.trim().split(/\s+/);
        send(error ? {} : { version, commit });
      });
    child.stdin.on('error', () => {});
    child.stdin.end();
    return;
  }
  if (pathname === '/api/lab') {
    try { await runLab(req, res); } catch { res.destroy(); }
    return;
  }
  const path = resolve(root, pathname === '/' ? 'app/index.html' : '.' + pathname);
  const source = exampleSources.has(pathname);
  const mime = source ? 'text/plain' : assets.get(path.split('.').at(-1));
  if (!mime || (!source && !path.startsWith(resolve(root, 'app') + sep))) {
    res.writeHead(404).end();
    return;
  }
  try {
    if (!(await stat(path)).isFile()) throw new Error();
    res.writeHead(200, { 'Content-Type': mime + '; charset=utf-8', 'Cache-Control': 'no-store' });
    createReadStream(path).on('error', () => res.destroy()).pipe(res);
  } catch {
    res.writeHead(404).end();
  }
}).listen(port, '127.0.0.1', () => console.log('PathLab → http://127.0.0.1:' + port));
