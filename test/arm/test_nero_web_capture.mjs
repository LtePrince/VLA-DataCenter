// 内存模拟 DevTools 事件，执行 node --test test/arm/test_nero_web_capture.mjs。
import assert from 'node:assert/strict';
import { mkdtempSync, readFileSync, readdirSync, rmSync, statSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import test from 'node:test';
import { recorder } from './capture_nero_web.mjs';

const host = '192.168.31.1';

function fixture(t, response = '') {
  const dir = mkdtempSync(join(tmpdir(), 'test-nero-web-'));
  t.after(() => rmSync(dir, { recursive: true, force: true }));
  const rec = recorder(host, async () => ({ body: response }), dir);
  const emit = (event, id, fields = {}) => rec.network('Network.' + event, { requestId: id, ...fields });
  const finish = async () => {
    const file = await rec.finish();
    assert.equal(statSync(file).mode & 0o777, 0o600);
    const raw = readFileSync(file, 'utf8');
    assert.doesNotMatch(raw, /PRIVATE/);
    return raw
      .trim()
      .split('\n')
      .map((line) => JSON.parse(line));
  };
  return { dir, rec, emit, finish };
}

test('不记录登录前正文，开始后保留已经存在的同主机 WebSocket', async (t) => {
  const { dir, rec, emit, finish } = fixture(t);
  emit('webSocketCreated', 'one', { url: 'ws://192.168.31.1:8080/ws?token=PRIVATE' });
  emit('webSocketCreated', 'other', { url: 'ws://192.168.31.10/ws' });
  const frame = (id, payloadData, opcode = 1) =>
    emit('webSocketFrameSent', id, { response: { opcode, payloadData } });
  frame('one', 'PRIVATE');
  assert.deepEqual(readdirSync(dir), []);
  rec.begin();
  frame('other', 'PRIVATE');
  frame('one', '42["move_mit",{"joint":1,"token":"PRIVATE","kp":10}]');
  frame('one', 'AAEC/f7/', 2);
  emit('webSocketFrameReceived', 'one', { response: { opcode: 1, payloadData: '{"ok":true}' } });
  emit('webSocketClosed', 'one');
  frame('one', 'PRIVATE');
  rec.mark();
  const rows = await finish();
  assert.deepEqual(
    rows.map((r) => r.event),
    ['start', 'ws_existing', 'ws_send', 'ws_send', 'ws_receive', 'ws_close', 'marker', 'finish'],
  );
  assert.equal(rows[2].data[1].kp, 10);
  assert.equal(rows[3].base64, 'AAEC/f7/');
  assert.equal(rows[4].data.ok, true);
});

test('同站 HTTP 参数、时序、响应和重定向过滤', async (t) => {
  const { rec, emit, finish } = fixture(t, '{"status":"ok","accessToken":"PRIVATE"}');
  const req = (id, url, postData) =>
    emit('requestWillBeSent', id, {
      type: 'Fetch',
      timestamp: 20,
      wallTime: 123456,
      request: { url, method: 'POST', headers: { Cookie: 'PRIVATE' }, postData },
    });
  rec.begin();
  req('login', 'http://192.168.31.1/login', 'PRIVATE');
  req(
    'a',
    'http://192.168.31.1/api/mode?axis=1&session=PRIVATE',
    '{"mode":"MOVE_J","nested":{"password":"PRIVATE"}}',
  );
  emit('responseReceived', 'a', {
    timestamp: 20.01,
    response: { mimeType: 'application/json', status: 200 },
  });
  emit('loadingFinished', 'a', { timestamp: 20.02, encodedDataLength: 49 });
  req('b', 'http://192.168.31.1/ctrl', 'axis=1&pwd=PRIVATE');
  req('b', 'https://other.invalid/path', 'PRIVATE');
  emit('responseReceived', 'b', { response: { mimeType: 'application/json', status: 302 } });
  const rows = await finish();
  const requests = rows.filter((r) => r.event === 'http_request');
  assert.equal(requests.length, 2);
  assert.equal(requests[0].data.mode, 'MOVE_J');
  assert.equal(requests[1].form[0][1], '1');
  const responses = rows.filter((r) => r.event === 'http_response');
  assert.equal(responses.length, 1);
  assert.equal(responses[0].ms - requests[0].ms, 10);
  assert.equal(rows.find((r) => r.event === 'http_body').data.status, 'ok');
});

test('只提取已加载脚本的控制符号，未开始记录时退出不生成文件', async (t) => {
  const { rec, emit, finish } = fixture(t, 'function setMotionMode(){return "PRIVATE"}');
  emit('requestWillBeSent', 'js', {
    type: 'Script',
    request: { url: 'http://192.168.31.1/app.js', method: 'GET' },
  });
  emit('responseReceived', 'js', { response: { status: 200 } });
  emit('loadingFinished', 'js');
  rec.begin();
  const rows = await finish();
  assert.deepEqual(rows.find((r) => r.event === 'script_hint').symbols, ['setMotionMode']);
  const second = fixture(t);
  assert.equal(await second.rec.finish(), undefined);
  assert.deepEqual(readdirSync(second.dir), []);
});
