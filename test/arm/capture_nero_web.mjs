#!/usr/bin/env node
// 独立 Chrome 标签页的应用层记录。离线使用，只观察浏览器，不代发或重放控制命令。
import { spawn } from 'node:child_process';
import { once } from 'node:events';
import { closeSync, mkdirSync, mkdtempSync, openSync, rmSync, writeSync } from 'node:fs';
import { homedir, tmpdir } from 'node:os';
import { join, resolve } from 'node:path';
import { createInterface } from 'node:readline';
import { StringDecoder } from 'node:string_decoder';
import { fileURLToPath } from 'node:url';

const HOME = 'http://192.168.31.1/';
const HIDDEN = '[已隐藏]';
const SECRET =
  /pass(word|wd|phrase)?|pwd|token|auth|cookie|secret|session|api[_-]?key|credential|user_?name|^user$|^sid$|^jwt$|signature|ssid|私钥|口令|密码|密钥/i;
const LOGIN =
  /(?:^|[./_-])(log[-_]?in|sign[-_]?in|auth(?:enticate|orize)?|password|token|session)(?:[./_-]|$)/i;
const MAX_BODY = 128 * 1024;

function clean(value, depth = 0) {
  if (depth > 12) return HIDDEN;
  if (Array.isArray(value)) return value.map((v) => clean(v, depth + 1));
  if (value && typeof value === 'object') {
    return Object.fromEntries(
      Object.entries(value).map(([key, v]) => [key, SECRET.test(key) ? HIDDEN : clean(v, depth + 1)]),
    );
  }
  if (typeof value === 'string') {
    if (
      /^Bearer\s|^eyJ[\w-]+\.[\w-]+\.|(?:password|token|authorization|cookie|secret|passwd|pwd)["']?\s*[:=]/i.test(
        value,
      )
    )
      return HIDDEN;
    if (/^\s*[\[{]/.test(value)) {
      try {
        return clean(JSON.parse(value), depth + 1);
      } catch {
        return HIDDEN;
      }
    }
  }
  return value;
}

function params(query) {
  return Array.from(query, ([key, v]) => [key, SECRET.test(key) ? HIDDEN : clean(v)]);
}

function endpoint(raw, host) {
  if (!raw) return null;
  let u;
  try {
    u = new URL(raw);
  } catch {
    return null;
  }
  if (u.hostname !== host || !['http:', 'https:', 'ws:', 'wss:'].includes(u.protocol)) return null;
  if (LOGIN.test(u.pathname)) return null;
  const path = u.pathname.replace(/\/[A-Za-z0-9_.=-]{48,}(?=\/|$)/g, '/' + HIDDEN);
  return { url: u.origin + path, ...(u.search && { query: params(u.searchParams) }) };
}

function body(text, binary = false) {
  if (text == null) return {};
  if (text.length > MAX_BODY) return { omitted: 'oversize', length: text.length };
  if (binary) return { base64: text };
  // 普通 JSON、Socket.IO 事件前缀、表单和文本。
  let prefix = '';
  const packet = text.match(/^(\d+(?:\/[^,]*,)?)(?=[\[{])/);
  if (packet) {
    prefix = packet[1];
    text = text.slice(prefix.length);
  }
  try {
    const obj = JSON.parse(text);
    const action = Array.isArray(obj) ? obj[0] : (obj?.action ?? obj?.op ?? obj?.method ?? obj?.cmd);
    if (typeof action === 'string' && LOGIN.test(action)) return { omitted: 'auth' };
    return { ...(prefix && { prefix }), data: clean(obj) };
  } catch {
    if (/^[\w.-]+=/.test(text)) return { form: params(new URLSearchParams(text)) };
    return { text: clean(text) };
  }
}

// 仅保留同站已加载 JS 中和控制有关的标识符、接口路径，不保存整份源码。
function symbols(source) {
  const found = new Set();
  for (const [s] of source.matchAll(/(?:\/[\w.-]+){1,8}|[a-zA-Z_$][\w$]{1,72}/g)) {
    if (
      !SECRET.test(s) &&
      /(?:^|[_/])mit(?:$|[_/])|move_?(?:mit|joint|j$)|(?:joint|arm|mit)(?:ctrl|control|mode|command)|(?:motion|ctrl|control)_?mode|set_?mode/i.test(
        s,
      )
    )
      found.add(s);
    if (found.size >= 80) break;
  }
  return [...found];
}

// DevTools 只走父子进程管道，不监听调试端口。
function devtools(child) {
  const [input, output] = child.stdio.slice(3);
  const waiting = new Map();
  const decoder = new StringDecoder('utf8');
  let id = 0,
    rest = '';
  const api = {
    onEvent: () => {},
    send(method, params = {}, sessionId) {
      return new Promise((resolve, reject) => {
        const serial = ++id;
        waiting.set(serial, { resolve, reject });
        input.write(JSON.stringify({ id: serial, method, params, sessionId }) + '\0');
      });
    },
  };
  function disconnect() {
    for (const entry of waiting.values()) entry.reject(new Error('Chrome 已断开'));
    waiting.clear();
  }
  child.once('error', disconnect);
  input.on('error', disconnect);
  output.on('close', disconnect);
  output.on('data', (buf) => {
    const lines = (rest + decoder.write(buf)).split('\0');
    rest = lines.pop();
    for (const line of lines) {
      const msg = JSON.parse(line);
      if (!msg.id) {
        api.onEvent(msg);
        continue;
      }
      const cb = waiting.get(msg.id);
      waiting.delete(msg.id);
      if (!cb) continue;
      if (msg.error) cb.reject(new Error(msg.error.message));
      else cb.resolve(msg.result);
    }
  });
  return api;
}

export function recorder(host, send, folder) {
  const http = new Map(),
    sockets = new Map(),
    scripts = new Map(),
    pending = new Set();
  let epoch,
    start,
    fd,
    file,
    count = 0,
    active = false;
  const stats = { http: 0, wsSent: 0, wsReceived: 0, hints: 0, unavailable: 0 };
  function log(event, details = {}, timestamp) {
    if (fd === undefined) return;
    const ms = timestamp == null || epoch == null ? Date.now() : (epoch + timestamp) * 1000;
    writeSync(
      fd,
      JSON.stringify({
        n: ++count,
        time: new Date(ms).toISOString(),
        ms: +(ms - start).toFixed(3),
        event,
        ...details,
      }) + '\n',
    );
  }
  function hint(url, hits) {
    if (!hits.length || scripts.has(url)) return;
    scripts.set(url, hits);
    stats.hints++;
    // 结束时仍可能有最后一个 getResponseBody 在途，文件关闭前也要写入。
    log('script_hint', { url, symbols: hits });
  }
  function readResponse(id, request) {
    const promise = send('Network.getResponseBody', { requestId: id })
      .then((result) => {
        if (request.script) {
          const src = result.base64Encoded ? Buffer.from(result.body, 'base64').toString() : result.body;
          hint(request.url, symbols(src));
        } else {
          log('http_body', { id, ...body(result.body, result.base64Encoded) }, request.end);
        }
      })
      .catch(() => {
        if (!request.script) {
          stats.unavailable++;
          log('http_body', { id, omitted: 'unavailable' }, request.end);
        }
      })
      .finally(() => pending.delete(promise));
    pending.add(promise);
  }
  function network(method, p) {
    const { requestId: id, timestamp: t } = p;
    if (p.wallTime && t && epoch == null) epoch = p.wallTime - t;
    if (method === 'Network.webSocketCreated') {
      const address = endpoint(p.url, host);
      if (address) {
        sockets.set(id, address);
        if (active) log('ws_open', { id, ...address }, t);
      }
    } else if (method === 'Network.webSocketClosed') {
      if (sockets.delete(id) && active) log('ws_close', { id }, t);
    } else if (
      active &&
      sockets.has(id) &&
      (method === 'Network.webSocketFrameSent' || method === 'Network.webSocketFrameReceived')
    ) {
      const out = method.endsWith('Sent');
      const { opcode, payloadData } = p.response;
      stats[out ? 'wsSent' : 'wsReceived']++;
      log(out ? 'ws_send' : 'ws_receive', { id, opcode, ...body(payloadData, opcode !== 1) }, t);
    } else if (method === 'Network.requestWillBeSent') {
      // 重定向会复用同一 requestId，须重新核对主机。
      http.delete(id);
      const r = p.request;
      const address = endpoint(r.url, host);
      if (!address) return;
      const script = p.type === 'Script' && r.method === 'GET';
      if (script) {
        http.set(id, { url: address.url, script });
      } else if (
        active &&
        (['XHR', 'Fetch', 'EventSource', 'Ping'].includes(p.type) || r.method !== 'GET')
      ) {
        const frames = (p.initiator?.stack?.callFrames ?? [])
          .flatMap((f) => {
            const src = endpoint(f.url, host);
            return src
              ? [
                  {
                    file: src.url,
                    function: f.functionName,
                    line: f.lineNumber + 1,
                    column: f.columnNumber + 1,
                  },
                ]
              : [];
          })
          .slice(0, 5);
        http.set(id, {});
        stats.http++;
        const content = r.hasPostData && !r.postData ? { omitted: 'no_inline_body' } : body(r.postData);
        log(
          'http_request',
          { id, method: r.method, ...address, ...content, ...(frames.length && { frames }) },
          t,
        );
      }
    } else if (http.has(id)) {
      const entry = http.get(id);
      if (method === 'Network.responseReceived') {
        const { status, mimeType } = p.response;
        entry.read = entry.script ? status === 200 : /json|^text\/plain/i.test(mimeType);
        if (!entry.script) log('http_response', { id, status, mimeType }, t);
      } else if (method === 'Network.loadingFinished') {
        http.delete(id);
        entry.end = t;
        if (entry.read && (entry.script || p.encodedDataLength <= MAX_BODY)) readResponse(id, entry);
      } else if (method === 'Network.loadingFailed') {
        http.delete(id);
        if (!entry.script) log('http_failed', { id, reason: p.errorText }, t);
      } else if (method === 'Network.eventSourceMessageReceived') {
        log('sse', { id, ...body(p.data) }, t);
      }
    }
  }
  return {
    network,
    stats,
    begin() {
      mkdirSync(folder, { recursive: true });
      start = Date.now();
      file = join(folder, 'nero-web-' + new Date(start).toISOString().replace(/[:.]/g, '-') + '.jsonl');
      fd = openSync(file, 'wx', 0o600);
      active = true;
      log('start', { host, version: 1 });
      for (const [url, hits] of scripts) log('script_hint', { url, symbols: hits });
      for (const [id, addr] of sockets) log('ws_existing', { id, ...addr });
      return file;
    },
    mark() {
      log('marker');
    },
    async finish() {
      active = false;
      if (fd === undefined) return;
      await Promise.race([
        Promise.allSettled([...pending]),
        new Promise((done) => setTimeout(done, 500).unref()),
      ]);
      log('finish', { stats });
      closeSync(fd);
      fd = undefined;
      return file;
    },
  };
}

export async function capture(url = HOME, folder = join(homedir(), 'Downloads')) {
  const host = new URL(url).hostname;
  if (url !== HOME && host !== '127.0.0.1') throw new Error('只接受 NERO 控制台或本机模拟页面');
  const profile = mkdtempSync(join(tmpdir(), 'nero-web-'));
  const child = spawn(
    'google-chrome',
    [
      '--remote-debugging-pipe',
      '--user-data-dir=' + profile,
      '--no-first-run',
      '--no-default-browser-check',
      '--no-proxy-server',
      '--disable-background-networking',
      '--disable-sync',
      '--disable-extensions',
      ...(host === '127.0.0.1' ? ['--headless=new'] : []),
      'about:blank',
    ],
    { stdio: ['ignore', 'ignore', 'ignore', 'pipe', 'pipe'] },
  );
  const api = devtools(child);
  let session,
    opened = false,
    started = false;
  const send = (method, params) => api.send(method, params, session);
  const rec = recorder(host, send, folder);
  const lines = createInterface({ input: process.stdin, output: process.stdout });
  const closed = once(child, 'close').catch(() => {});
  const stop = () => lines.close();
  child.once('exit', stop);
  lines.on('SIGINT', stop);
  process.once('SIGINT', stop);
  process.once('SIGTERM', stop);
  try {
    const { targetInfos } = await api.send('Target.getTargets');
    const page = targetInfos.find((x) => x.type === 'page');
    if (!page) throw new Error('找不到 Chrome 标签页');
    const attached = await api.send('Target.attachToTarget', { targetId: page.targetId, flatten: true });
    session = attached.sessionId;
    api.onEvent = ({ method, params, sessionId }) => {
      if (method === 'Target.detachedFromTarget' && params.sessionId === session) stop();
      if (sessionId !== session) return;
      if (method === 'Network.loadingFailed' && params.type === 'Document')
        console.error('页面加载失败，请检查机械臂 WiFi 后在原标签页刷新。');
      rec.network(method, params);
    };
    await send('Network.enable', { maxPostDataSize: MAX_BODY });
    console.log('已准备好独立 Chrome 窗口。请保持这个终端开启，输入 q 回车可退出。');
    console.log('1. 确认电脑已连接机械臂 WiFi，再按回车打开 ' + url);
    for await (const line of lines) {
      const key = line.trim().toLowerCase();
      if (key === 'q') break;
      if (!opened && !key) {
        opened = true;
        console.log('2. 在新开的标签页登录，完成后回到此终端按回车开始记录。');
        console.log('当前不记录通信正文。请勿在本窗口浏览其他页面。');
        send('Page.navigate', { url }).catch(stop);
      } else if (!started && !key) {
        const file = rec.begin();
        started = true;
        console.log('记录中 ' + file);
        console.log('3. 可查看控制台页面，无需发送运动命令。输入 m 回车打标，直接回车结束并关闭此窗口。');
      } else if (started && key === 'm') {
        rec.mark();
        console.log('已标记', rec.stats);
      } else if (started && !key) break;
    }
  } finally {
    api.onEvent = () => {};
    stop();
    const file = await rec.finish();
    if (file) {
      console.log('已保存 ' + file, rec.stats);
      if (!(rec.stats.http || rec.stats.wsSent || rec.stats.wsReceived))
        console.log('未记录到 HTTP 接口或 WS 消息，请核对是否使用了脚本打开的标签页。');
      console.log('仅在本地保存。分享前请检查内容，二进制消息用 Base64 保存，未经脱敏。');
    }
    if (child.pid && child.exitCode === null && child.signalCode === null) {
      api.send('Browser.close').catch(() => {});
      const timer = setTimeout(() => child.kill(), 2000);
      await closed;
      clearTimeout(timer);
    }
    rmSync(profile, { recursive: true, force: true, maxRetries: 3 });
    process.removeListener('SIGINT', stop);
    process.removeListener('SIGTERM', stop);
  }
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  if (process.argv.length > 2) {
    console.log(
      'node capture_nero_web.mjs    打开机械臂控制台，登录后回车开始，再按回车保存到 ~/Downloads',
    );
  } else {
    capture().catch((err) => {
      console.error('记录中止，请确认已安装 Google Chrome、桌面可用且输出目录可写。', err.message);
      process.exitCode = 1;
    });
  }
}
