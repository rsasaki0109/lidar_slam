const { chromium } = require('playwright');
const sleep = ms => new Promise(r => setTimeout(r, ms));
(async () => {
  const [out, lang] = process.argv.slice(2);
  const b = await chromium.launch();
  const ctx = await b.newContext({ viewport: { width: 1280, height: 720 }, recordVideo: { dir: out, size: { width: 1280, height: 720 } } });
  const p = await ctx.newPage();
  p.on('console', m => { if (m.type() === 'error') console.log('ERR', m.text().slice(0, 200)); });
  const t0 = Date.now(); const mark = n => console.log('MARK', n, ((Date.now() - t0) / 1000).toFixed(2));
  await p.goto(`https://rsasaki0109.github.io/lidar_slam/demo/index.html?source=demo&lang=${lang}`, { waitUntil: 'networkidle' });
  // visible cursor (headless video has none)
  await p.addStyleTag({ content: '#fakecur{position:fixed;z-index:99999;width:22px;height:22px;border-radius:50%;background:rgba(255,255,255,.85);border:2px solid #222;pointer-events:none;transform:translate(-50%,-50%);transition:transform .1s}#fakecur.down{transform:translate(-50%,-50%) scale(.7)}' });
  await p.evaluate(() => { const c = document.createElement('div'); c.id = 'fakecur'; c.style.left = '900px'; c.style.top = '600px'; document.body.appendChild(c);
    addEventListener('mousemove', e => { c.style.left = e.clientX + 'px'; c.style.top = e.clientY + 'px'; }, true);
    addEventListener('mousedown', () => c.classList.add('down'), true); addEventListener('mouseup', () => c.classList.remove('down'), true); });
  const glide = async sel => { const r = await p.locator(sel).boundingBox(); await p.mouse.move(r.x + r.width / 2, r.y + r.height / 2, { steps: 25 }); await sleep(250); };
  mark('landing'); await p.mouse.move(900, 600); await sleep(1500);
  await glide('#hero-demo'); await p.click('#hero-demo'); mark('panel'); await sleep(1200);
  await glide('#dataset'); await p.selectOption('#dataset', { index: 1 }); await sleep(800);
  await p.selectOption('#speed', { index: 1 }); await p.locator('#follow').uncheck({ force: true });
  await glide('#start'); await p.click('#start'); mark('start');
  await p.mouse.move(840, 400, { steps: 20 }); await sleep(1200);
  for (let i = 0; i < 11; i++) { await p.mouse.wheel(0, 400); await sleep(80); }
  await p.mouse.move(700, 380); await p.mouse.down({ button: 'right' });
  await p.mouse.move(920, 300, { steps: 20 }); await p.mouse.up({ button: 'right' }); mark('framed');
  await p.mouse.move(1150, 560, { steps: 15 });
  // wait until the run ends: start button usable again and loop count settled
  let started = false;
  for (let i = 0; i < 600; i++) {
    await sleep(1000);
    const st = await p.evaluate(() => document.querySelector('#start').innerText.trim());
    if (i % 10 === 0) console.log(i, st);
    if (/実行中|Running|…/.test(st)) started = true;
    else if (started) break;
  }
  await sleep(1000);
  mark('done');
  await p.screenshot({ path: out + '/done.png' });
  // slow orbit by dragging the map
  await p.mouse.move(840, 380, { steps: 10 }); await p.mouse.down();
  await p.mouse.move(1040, 340, { steps: 90 }); await p.mouse.up(); mark('orbit');
  await sleep(1500);
  await ctx.close(); await b.close();
})();
