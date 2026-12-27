import http from 'node:http'; import fs from 'node:fs'; import path from 'node:path'; import { chromium } from 'playwright-core';
const ROOT=path.resolve('.'); const MIME={'.html':'text/html','.js':'text/javascript','.mjs':'text/javascript','.json':'application/json','.dae':'model/vnd.collada+xml','.ttf':'font/ttf','.png':'image/png','.jpg':'image/jpeg'};
const server=http.createServer((req,res)=>{const u=new URL(req.url,'http://x'); const f=path.join(ROOT,decodeURIComponent(u.pathname)); if(!fs.existsSync(f)||fs.statSync(f).isDirectory()){res.writeHead(404);res.end();return;} res.writeHead(200,{'Content-Type':MIME[path.extname(f)]||'application/octet-stream'}); fs.createReadStream(f).pipe(res);});
await new Promise(r=>server.listen(0,'127.0.0.1',r)); const port=server.address().port;
const browser=await chromium.launch({headless:true,executablePath:process.env.HOME+'/Library/Caches/ms-playwright/chromium-1260/chrome-mac-arm64/Google Chrome for Testing.app/Contents/MacOS/Google Chrome for Testing',args:['--use-angle=metal','--enable-webgl','--ignore-gpu-blocklist']});
const page=await browser.newPage({viewport:{width:1600,height:1000}}); page.on('pageerror',e=>console.error('PAGEERR',e.message)); page.on('console',m=>console.log('['+m.type()+']',m.text()));
await page.goto(`http://127.0.0.1:${port}/previews/fr3-probe.html`); await page.waitForFunction('window.__READY__===true',{timeout:120000});
const data=await page.evaluate(()=>document.getElementById('c').toDataURL('image/jpeg',0.93)); fs.writeFileSync('previews/fr3-probe.jpg',Buffer.from(data.split(',')[1],'base64'));
await browser.close(); server.close(); console.log('saved');
