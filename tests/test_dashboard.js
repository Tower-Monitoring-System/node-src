'use strict';
const assert = require('node:assert/strict');
const {spawn} = require('node:child_process');
const fs = require('node:fs/promises');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');
const {once} = require('node:events');

async function main() {
  const browser = process.argv[2] || process.env.CHROME;
  if (!browser) throw Error('Pass the Chrome or Chromium executable as the first argument');
  const source = await fs.readFile(path.join(__dirname, '../Node/src/WebDashboard/DashboardPage.h'), 'utf8');
  const html = source.match(/R"DASH\(([\s\S]*?)\)DASH"/)[1];
  const actions = [];
  const state = {
    fresh:true, connected:true, seq:1, timeUs:20000, live:[1.23456,-2.34567,12.34567],
    gyro:false, calibrating:false, calibrationTimedOut:false, canCalibrate:true, canBaseline:false,
    baseline:{state:'Idle', active:false, confirmed:false, collected:0, target:1500, savedSamples:0,
      angles:[null,null,null]}
  };
  const server = http.createServer((req,res) => {
    const route = new URL(req.url, 'http://127.0.0.1');
    res.setHeader('Cache-Control','no-store');
    if (route.pathname === '/') {
      res.setHeader('Content-Type','text/html; charset=utf-8');
      res.end(html);
    } else if (route.pathname === '/api/snapshot') {
      state.seq++; state.timeUs += 140000;
      res.setHeader('Content-Type','application/json');
      res.end(JSON.stringify(state));
    } else if (route.pathname === '/api/control' && req.method === 'POST' &&
               req.headers['x-monitor-control'] === '1') {
      actions.push(route.searchParams.get('action'));
      res.end('{"message":"Request queued"}');
    } else { res.statusCode = 404; res.end(); }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');

  const temp = await fs.realpath(os.tmpdir());
  const profile = await fs.mkdtemp(path.join(temp, 'tower-dashboard-'));
  const chrome = spawn(browser, ['--headless=new','--disable-gpu','--disable-background-networking',
    '--remote-debugging-pipe','--user-data-dir=' + profile],
    {stdio:['ignore','ignore','ignore','pipe','pipe'], windowsHide:true});
  let id = 0, buffer = '';
  const pending = new Map();
  chrome.stdio[4].setEncoding('utf8').on('data',chunk => {
    buffer += chunk;
    let end;
    while ((end = buffer.indexOf('\0')) !== -1) {
      const m = JSON.parse(buffer.slice(0,end));
      buffer = buffer.slice(end + 1);
      const callback = pending.get(m.id);
      if (callback) { pending.delete(m.id); callback(m); }
    }
  });
  function cdp(method,params = {},sessionId) {
    return new Promise((resolve,reject) => {
      const sequence = ++id;
      const timer = setTimeout(() => { pending.delete(sequence); reject(Error(method + ' timed out')); }, 5000);
      pending.set(sequence,reply => {
        clearTimeout(timer);
        if (reply.error) reject(Error(reply.error.message));
        else resolve(reply.result);
      });
      chrome.stdio[3].write(JSON.stringify({id:sequence,method,params,sessionId}) + '\0');
    });
  }

  try {
    const {targetId} = await cdp('Target.createTarget',{url:'about:blank'});
    const {sessionId} = await cdp('Target.attachToTarget',{targetId,flatten:true});
    const send = (method,params) => cdp(method,params,sessionId);
    const evalJs = async expression => {
      const r = await send('Runtime.evaluate',{expression,returnByValue:true});
      if (r.exceptionDetails) throw Error(r.exceptionDetails.text);
      return r.result.value;
    };
    async function waitFor(condition) {
      const until = Date.now() + 4000;
      do {
        if (await evalJs(condition)) return;
        await new Promise(resolve => setTimeout(resolve,70));
      } while (Date.now() < until);
      throw Error('Dashboard condition timed out: ' + condition);
    }
    await send('Page.enable');
    await send('Page.navigate',{url:'http://127.0.0.1:' + server.address().port});
    await waitFor("document.querySelector('#roll')?.textContent === '1.235'");
    for (const width of [1280,390]) {
      await send('Emulation.setDeviceMetricsOverride',{width,height:900,deviceScaleFactor:1,mobile:width<500});
      assert(await evalJs("document.documentElement.scrollWidth <= innerWidth && document.querySelector('canvas').clientWidth > 250"));
    }
    assert(await evalJs("document.querySelectorAll('[data-line]').length === 3 && document.querySelector('#setBase').disabled"));
    assert(await evalJs("document.querySelector('#state').textContent === 'Press Calibrate to enable Set baseline' && document.querySelector('#calibrateSpinner').hidden"));
    state.calibrationTimedOut = true;
    await waitFor("document.querySelector('#state').textContent.includes('press Calibrate to retry')");
    assert.deepEqual(actions, []);
    assert(await evalJs("document.querySelector('#spatialTilt').textContent === '12.346'"));
    assert(await evalJs("!document.querySelector('#copy, #manualCopy')"));
    assert(await evalJs("document.querySelector('#calibrate').click(); !document.querySelector('#calibrateSpinner').hidden"));
    state.calibrating = true; state.canCalibrate = state.canBaseline = false;
    await waitFor("document.querySelector('#setBase').disabled && !document.querySelector('#cancel').disabled && !document.querySelector('#calibrateSpinner').hidden");
    assert(await evalJs("document.querySelector('#calibrate').getAttribute('aria-busy') === 'true'"));
    await evalJs("document.querySelector('#cancel').click()");
    state.calibrating = state.calibrationTimedOut = false;
    state.gyro = state.canCalibrate = true;
    await waitFor("document.querySelector('#state').textContent === 'Waiting for stability' && document.querySelector('#calibrateSpinner').hidden");
    state.canBaseline = true;
    await waitFor("!document.querySelector('#setBase').disabled");
    assert.deepEqual(actions, ['calibrate','cancel']);
    await evalJs("document.querySelector('#setBase').click()");
    state.canCalibrate = state.canBaseline = false;
    Object.assign(state.baseline,{state:'Collecting', active:true, collected:540});
    await waitFor("document.querySelector('#progress').value === 540 && !document.querySelector('#cancel').disabled");
    Object.assign(state.baseline,{state:'Saving', collected:1500});
    await waitFor("document.querySelector('#cancel').disabled");
    Object.assign(state.baseline,{state:'Complete', active:false, confirmed:true, savedSamples:1500,
      angles:[1.23456789,-2.34567891,12.3456789]});
    await waitFor("document.querySelector('#baselineState').textContent.includes('Confirmed')");
    assert(await evalJs("document.querySelector('#baseZ').textContent === '12.346'"));
    await evalJs("document.querySelector('#logging').click(); document.querySelector('#reset').click()");
    assert(await evalJs("document.querySelector('#logging').textContent === 'Resume chart'"));
    assert.deepEqual(actions, ['calibrate','cancel','baseline']);
    console.log('Dashboard passed in Chromium at 1280 px and 390 px, including Spatial Tilt, baseline and calibration loading');
    await cdp('Browser.close').catch(() => {});
  } finally {
    if (chrome.exitCode === null && chrome.signalCode === null) chrome.kill();
    server.close();
    if (chrome.exitCode === null && chrome.signalCode === null) await once(chrome,'exit');
    const resolved = await fs.realpath(profile);
    assert(path.dirname(resolved) === temp && path.basename(resolved).startsWith('tower-dashboard-'));
    await fs.rm(resolved,{recursive:true,force:true,maxRetries:4,retryDelay:200});
  }
}
main().catch(error => { console.error(error); process.exitCode = 1; });
