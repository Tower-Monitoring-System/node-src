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
  let ignoreCommand = false;
  const state = {
    fresh:true, connected:true, seq:1, timeUs:20000, live:[1.23456,-2.34567,12.34567],
    gyro:false, calibrating:false, calibrationTimedOut:false, canCalibrate:true, canBaseline:false,
    ready:false, reset:'idle', canReset:true, controlRevision:0,
    get canCancel() { return this.calibrating || (this.baseline.active && this.baseline.state !== 'Saving'); },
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
      if (!ignoreCommand) state.controlRevision++;
      res.end('{"message":"Request queued"}');
    } else { res.statusCode = 404; res.end(); }
  });
  server.listen(0, '127.0.0.1');
  await once(server, 'listening');

  const temp = await fs.realpath(os.tmpdir());
  const profile = await fs.mkdtemp(path.join(temp, 'tower-dashboard-'));
  const chrome = spawn(browser, ['--headless=new','--disable-gpu','--disable-background-networking',
    '--remote-debugging-port=0','--user-data-dir=' + profile],
    {stdio:'ignore', windowsHide:true});
  let socket, id = 0;
  const pending = new Map();

  function cdp(method,params = {},sessionId) {
    return new Promise((resolve,reject) => {
      const sequence = ++id;
      const timer = setTimeout(() => { pending.delete(sequence); reject(Error(method + ' timed out')); }, 5000);
      pending.set(sequence,reply => {
        clearTimeout(timer);
        if (reply.error) reject(Error(reply.error.message));
        else resolve(reply.result);
      });
      socket.send(JSON.stringify({id:sequence,method,params,sessionId}));
    });
  }

  try {
    const portFile = path.join(profile, 'DevToolsActivePort');
    let endpoint;
    for (let i = 0; i < 100 && !endpoint; i++) {
      try {
        const [port, route] = (await fs.readFile(portFile, 'utf8')).trim().split(/\r?\n/);
        if (route) endpoint = `ws://127.0.0.1:${port}${route}`;
      } catch (error) { if (error.code !== 'ENOENT') throw error; }
      if (!endpoint) await new Promise(resolve => setTimeout(resolve, 100));
    }
    if (!endpoint) throw Error('Chrome did not expose a local DevTools endpoint');
    socket = new WebSocket(endpoint);
    await once(socket, 'open');
    socket.addEventListener('message', event => {
      const message = JSON.parse(event.data);
      const callback = pending.get(message.id);
      if (!callback) return;
      pending.delete(message.id);
      callback(message);
    });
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
    await waitFor("document.querySelector('#state')?.textContent === 'Press Calibrate'");
    for (const width of [1280,390]) {
      await send('Emulation.setDeviceMetricsOverride',{width,height:900,deviceScaleFactor:1,mobile:width<500});
      assert(await evalJs("document.documentElement.scrollWidth <= innerWidth && document.querySelector('canvas').clientWidth > 250"));
    }
    const liveVisible = "['roll','pitch','spatialTilt'].map(id => document.getElementById(id).textContent).join(',') === '1.235,-2.346,12.346'";
    const baselineHidden = "['baseX','baseY','baseZ'].every(id => document.getElementById(id).textContent === '—')";
    assert(await evalJs(liveVisible + ' && ' + baselineHidden + ' && count > 0'));
    assert(await evalJs("document.querySelector('#calibrate').classList.contains('primary') && document.querySelector('#setBase').disabled"));
    assert.deepEqual(actions, []);
    const clearAvailable = "document.querySelector('#clearCancel').textContent === 'Clear' && !document.querySelector('#clearCancel').disabled";
    const cancelAvailable = "document.querySelector('#clearCancel').textContent === 'Cancel' && !document.querySelector('#clearCancel').disabled";
    assert(await evalJs(clearAvailable));
    await evalJs("window.confirm = () => false; document.querySelector('#clearCancel').click()");
    assert.deepEqual(actions, []);
    await evalJs("window.confirm = () => true; document.querySelector('#clearCancel').click()");
    Object.assign(state,{reset:'clearing',canCalibrate:false,canReset:false});
    await waitFor("document.querySelector('#clearCancel').disabled && document.querySelector('#clearCancel').textContent === 'Clearing…'");
    Object.assign(state,{reset:'cleared',canCalibrate:true,canReset:true});
    await waitFor(clearAvailable);

    ignoreCommand = true;
    assert(await evalJs("document.querySelector('#calibrate').click(); !document.querySelector('#calibrateSpinner').hidden"));
    await waitFor("document.querySelector('#event').textContent.includes('did not confirm') && document.querySelector('#calibrateSpinner').hidden");
    ignoreCommand = false;
    await evalJs("document.querySelector('#calibrate').click()");
    Object.assign(state,{calibrating:true,canCalibrate:false,reset:'idle'});
    await waitFor(cancelAvailable);
    await waitFor("!document.querySelector('#clearCancel').disabled && !document.querySelector('#calibrateSpinner').hidden");
    await evalJs("window.confirm = () => false; document.querySelector('#clearCancel').click()");
    await waitFor("!pending");
    assert.equal(actions.at(-1),'cancel');
    Object.assign(state,{calibrating:false,canCalibrate:true,calibrationCancelled:true});
    await waitFor("document.querySelector('#state').textContent.includes('Cancelled') && document.querySelector('#calibrateSpinner').hidden");

    await evalJs("document.querySelector('#calibrate').click()");
    Object.assign(state,{calibrationCancelled:false,gyro:true,canCalibrate:false,canBaseline:true});
    await waitFor("!document.querySelector('#setBase').disabled && !document.querySelector('#calibrate').classList.contains('primary')");
    assert(await evalJs(liveVisible + ' && ' + baselineHidden + " && document.querySelector('#setBase').classList.contains('primary')"));
    state.live = [null,null,null];
    await waitFor("document.querySelector('#roll').textContent === '—' && !document.querySelector('#setBase').disabled");
    state.live = [1.23456,-2.34567,12.34567];
    await waitFor(liveVisible);
    assert(await evalJs("document.querySelector('#setBase').click(); !document.querySelector('#baselineSpinner').hidden"));
    state.canBaseline = false;
    Object.assign(state.baseline,{state:'Waiting for stability',active:true,collected:0});
    await waitFor(cancelAvailable + " && document.querySelector('#state').textContent === 'Hold Node still'");
    Object.assign(state.baseline,{state:'Collecting',active:true,collected:636});
    await waitFor("document.querySelector('#progress').value === 636 && !document.querySelector('#clearCancel').disabled");
    state.canBaseline = true;
    Object.assign(state.baseline,{state:'Motion detected',active:false,collected:636});
    await waitFor("document.querySelector('#state').textContent === 'Motion detected · press Set baseline to retry' && document.querySelector('#progress').value === 0 && document.querySelector('#baselineSpinner').hidden");
    assert(await evalJs(liveVisible + ' && ' + baselineHidden));

    await waitFor("!document.querySelector('#setBase').disabled");
    await evalJs("document.querySelector('#setBase').click()");
    state.canBaseline = false;
    Object.assign(state.baseline,{state:'Saving',active:true,collected:1501});
    await waitFor("document.querySelector('#progress').value === 1500 && document.querySelector('#clearCancel').disabled");
    assert(await evalJs(liveVisible + ' && ' + baselineHidden + " && document.querySelector('#samples').textContent === '1500 / 1500 valid samples'"));
    state.ready = true;
    Object.assign(state.baseline,{state:'Complete',active:false,confirmed:true,savedSamples:1500,
      angles:[1.23456789,-2.34567891,12.3456789]});
    await waitFor("['baseX','baseY','baseZ'].map(id => document.getElementById(id).textContent).join(',') === '1.235,-2.346,12.346'");
    assert(await evalJs("count > 0 && " + clearAvailable));
    Object.assign(state,{ready:false,gyro:false,canCalibrate:true});
    Object.assign(state.baseline,{state:'Idle',collected:0});
    await waitFor("document.querySelector('#baseX').textContent === '1.235' && document.querySelector('#setBase').disabled");
    Object.assign(state,{ready:false,gyro:true,canCalibrate:false});
    state.baseline.confirmed = false;
    await waitFor("document.querySelector('#state').textContent.includes('Saved baseline incompatible') && document.querySelector('#setBase').disabled");
    assert(await evalJs(liveVisible + ' && ' + baselineHidden + ' && ' + clearAvailable));
    state.ready = true;
    state.baseline.confirmed = true;

    await evalJs("window.confirm = () => false; document.querySelector('#clearCancel').click()");
    assert.equal(actions.at(-1),'baseline');
    await evalJs("window.confirm = () => true; document.querySelector('#clearCancel').click()");
    Object.assign(state,{ready:false,gyro:false,reset:'clearing'});
    Object.assign(state.baseline,{state:'Idle',active:false,confirmed:false,collected:0,savedSamples:0});
    await waitFor("document.querySelector('#state').textContent === 'Clearing calibration…'");
    assert(await evalJs(liveVisible + ' && ' + baselineHidden + ' && count > 0'));
    Object.assign(state,{reset:'cleared',canCalibrate:true,canReset:true});
    await waitFor(clearAvailable + " && document.querySelector('#state').textContent.includes('Calibration cleared')");
    Object.assign(state,{fresh:false,connected:false});
    await waitFor("document.querySelector('#roll').textContent === '—'");
    Object.assign(state,{fresh:true,connected:true});
    await waitFor(liveVisible + ' && ' + baselineHidden);
    assert.deepEqual(actions,['reset','calibrate','calibrate','cancel','calibrate','baseline','baseline','reset']);
    console.log('Dashboard passed on desktop and mobile: manual sequence, stalled acknowledgement, motion abort, visibility, cancel and confirmed reset');
    await cdp('Browser.close').catch(() => {});
  } finally {
    socket?.close();
    if (chrome.exitCode === null && chrome.signalCode === null) chrome.kill();
    server.close();
    if (chrome.exitCode === null && chrome.signalCode === null) await once(chrome,'exit');
    const resolved = await fs.realpath(profile);
    assert(path.dirname(resolved) === temp && path.basename(resolved).startsWith('tower-dashboard-'));
    await fs.rm(resolved,{recursive:true,force:true,maxRetries:4,retryDelay:200});
  }
}
main().catch(error => { console.error(error); process.exitCode = 1; });
