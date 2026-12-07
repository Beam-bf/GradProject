// Integration-only instrumentation. Run on the same clock host as the producer.
const fs = require('node:fs');
const path = require('node:path');
const {performance} = require('node:perf_hooks');
const {spawn} = require('node:child_process');
const {chromium} = require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const [url, out, inputFile, countArg = '8', launchCmd] = process.argv.slice(2);
const target = Number(countArg);
const allPaths = (process.env.PROBE_PATHS||'thermal,gas').split(',');
const each=Number(process.env.PROBE_PER_PATH||2);
const hazards=Number(process.env.PROBE_HAZARDS_PER_PATH||1);
const maxMs=Number(process.env.PROBE_TIMEOUT_MS||60000);
const getNow = () => performance.timeOrigin + performance.now();
function stats(data) {
  const sorted = data.slice().sort((a,b) => a-b);
  const n=sorted.length;
  const median=n? (sorted[Math.floor((n-1)/2)]+sorted[Math.floor(n/2)])/2 : undefined;
  const nearestRank=p=>sorted[Math.ceil(n*p)-1];
  return { n, min:sorted[0], p50:median, p95:nearestRank(.95), max:sorted.at(-1) };
}
function inputs() {
  return inputFile.split(',').flatMap(file => {
    if (!fs.existsSync(file)) return [];
    const raw = fs.readFileSync(file,'utf8');
    return raw.split('\n').filter(s => s.startsWith('{') && s.endsWith('}')).map(s=>JSON.parse(s));
  }).map(x=>({...x,path:x.path || x.kind}));
}
(async () => {
  fs.mkdirSync(out,{recursive:true});
  const browser = await chromium.launch({headless:true,
    ...(process.env.CHROMIUM_PATH ? {executablePath:process.env.CHROMIUM_PATH} : {}),
    args:['--no-sandbox','--disable-dev-shm-usage','--no-proxy-server']});
  let launch;
  try {
    const page = await browser.newPage({viewport:{width:1440,height:1100}});
    const errors = [];
    page.on('pageerror', e=>errors.push(String(e)));
    await page.addInitScript(() => {
      window.__hazardscoutRenderProbe = Object.create(null);
      window.addEventListener('hazardscout-render', ({detail}) => {
        for (const eventId of detail.eventIds || []) {
          const row = document.querySelector('[data-event-id="'+CSS.escape(String(eventId))+'"]');
          if (!row || !row.getClientRects().length || !row.checkVisibility() || window.__hazardscoutRenderProbe[eventId]) continue;
          const measure = window.__hazardscoutRenderProbe[eventId] = {
            dom_epoch_ms: performance.timeOrigin+performance.now(),
            app_reported_epoch_ms: detail.renderedAtMs
          };
          requestAnimationFrame(() => requestAnimationFrame(() => {
            measure.double_raf_epoch_ms = performance.timeOrigin + performance.now();
          }));
        }
      });
    });
    await page.goto(url,{waitUntil:'domcontentloaded'});
    await page.waitForFunction(() => window.__hazardscoutRenderProbe !== undefined);
    const clock = [];
    for(let i=0;i<9;i++){
      const t0=getNow();
      const sample=await page.evaluate(()=>({browser_epoch_ms:performance.timeOrigin+performance.now()}));
      const t1=getNow();
      clock.push({delta_ms:sample.browser_epoch_ms-(t0+t1)/2, roundtrip_ms:t1-t0});
    }
    clock.sort((a,b)=>a.roundtrip_ms-b.roundtrip_ms);
    const best=clock[0];
    if (Math.abs(best.delta_ms)>20) throw Error('browser/producer host clocks are not aligned');
    const startEpoch = getNow();
    fs.writeFileSync(path.join(out,'browser-ready'),String(startEpoch));
    if(launchCmd) {
      const fd = fs.openSync(path.join(out,'producer-output.log'),'w');
      launch=spawn(launchCmd, {shell:true,stdio:['ignore',fd,fd],detached:true});
    }
    let matches, passed;
    const start=Date.now();
    do {
      const browserEvents=await page.evaluate(()=>window.__hazardscoutRenderProbe);
      const tracked=inputs().filter(x=>x.input_epoch_ms >= startEpoch);
      matches=tracked.filter(x=>Number.isFinite(browserEvents[x.event_id]?.double_raf_epoch_ms) && Number.isFinite(x.input_epoch_ms)).map(x=>{
        const browserEvent=browserEvents[x.event_id];
        return {...x,...browserEvent,
          input_to_dom_ms:browserEvent.dom_epoch_ms-x.input_epoch_ms-best.delta_ms,
          first_high_to_dom_ms:Number.isFinite(x.first_high_epoch_ms) ?
            browserEvent.dom_epoch_ms-x.first_high_epoch_ms-best.delta_ms : null,
          input_to_double_raf_ms:browserEvent.double_raf_epoch_ms-x.input_epoch_ms-best.delta_ms};
      });
      passed = matches.length >= target && allPaths.every(kind=>matches.filter(x=>x.path===kind).length>=each && matches.filter(x=>x.path===kind && x.decision==='HAZARD').length>=hazards) && matches.every(x=>x.input_to_dom_ms>=0 && x.input_to_double_raf_ms>=0);
      if(passed) break;
      await page.waitForTimeout(200);
    }while(Date.now()-start<maxMs);
    await page.screenshot({path:path.join(out,'dashboard-desktop.png'),fullPage:false});
    const stateResponse = await page.request.get(new URL('/state.json',url).href);
    if (stateResponse.ok())
      fs.writeFileSync(path.join(out,'state-after-probe.json'),JSON.stringify(await stateResponse.json(),null,2)+'\n');
    await page.setViewportSize({width:420,height:1080});
    await page.screenshot({path:path.join(out,'dashboard-mobile.png'),fullPage:false});
    const dimensions=await page.evaluate(()=>({windowCss:innerWidth,documentCss:document.documentElement.scrollWidth,
      mobileBodyFits:document.documentElement.scrollWidth<=innerWidth+1}));
    const data={passed,dimensions,clock_best:best,clock_all:clock,errors,expected_minimum_rows:target,matched_rows:matches,
      measurements:Object.fromEntries([...new Set(matches.map(x=>x.path))].map(kind=>{
        const rows=matches.filter(x=>x.path===kind);
        return [kind,{input_to_dom_ms:stats(rows.map(x=>x.input_to_dom_ms)),
          input_to_double_raf_ms:stats(rows.map(x=>x.input_to_double_raf_ms)),hazard_to_dom_ms:stats(rows.filter(x=>x.decision==='HAZARD').map(x=>x.input_to_dom_ms)),
          first_high_to_hazard_dom_ms:stats(rows.filter(x=>x.decision==='HAZARD'&&Number.isFinite(x.first_high_to_dom_ms)).map(x=>x.first_high_to_dom_ms))}];
      }))};
    fs.writeFileSync(path.join(out,'browser-latency.json'),JSON.stringify(data,null,2)+'\n');
    if (!passed || errors.length) process.exitCode=2;
    console.log(JSON.stringify({measurements:data.measurements,errors},null,2));
  }finally{
    if(launch?.pid) {try{process.kill(-launch.pid,'SIGTERM');}catch{}}
    await browser.close();
  }
})().catch(e=>{console.error(e);process.exitCode=1;});

