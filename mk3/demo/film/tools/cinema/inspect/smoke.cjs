/* Exercise a delivered single-file viewer offline. Requires playwright and Chromium. */
const {chromium}=require('playwright');
const path=require('node:path');
const assert=require('node:assert/strict');
const fs=require('node:fs');
const filename=path.resolve(process.argv[2]);
const dump=process.argv[3];
const quick=process.argv.includes('--short');
const http=require('node:http');
const issues=[],other=[];
(async()=>{
    const browser=await chromium.launch({
        executablePath:process.env.CHROMIUM || undefined,
        headless:true,args:['--disable-dev-shm-usage','--enable-unsafe-swiftshader']
    });
    // Stream from a loopback-only test server. An intercepted response would
    // otherwise have to pass the entire model through the DevTools transport.
    const handler=(req,res)=>{
        if(req.url!=='/index.html'){res.writeHead(404);res.end();return}
        res.writeHead(200,{'Content-Type':'text/html; charset=utf-8','Content-Length':fs.statSync(filename).size});
        fs.createReadStream(filename).pipe(res);
    };
    const server=http.createServer(handler);
    try {
        await new Promise((ok,fail)=>{server.on('error',fail);server.listen(0,'127.0.0.1',ok)});
        const url='http://127.0.0.1:'+server.address().port+'/index.html';
        const p=await browser.newPage({viewport:{width:1380,height:910},deviceScaleFactor:1});
        p.setDefaultTimeout(75000);
        p.on('pageerror',e=>issues.push(e.message));
        p.on('console',e=>{if(e.type()==='error')issues.push(e.text().slice(-300))});
        await p.route('**/*',r=>{
            if(r.request().url()===url)return r.continue();
            other.push(r.request().url().slice(0,100));return r.abort();
        });
        function snap(tag) {
            if(!dump||dump.startsWith('--'))return;
            fs.mkdirSync(dump,{recursive:true});
            return p.screenshot({path:path.join(dump,tag+'.png')});
        }
        async function waitDraw() {
            await p.waitForFunction(()=>loaded&&!dirty&&!raf&&!state.moving);
            assert.equal(await p.evaluate(()=>gl.getError()),0);
            assert.deepEqual(issues,[]);
        }
        const act=async selector=>{await p.locator('#'+selector).click();await waitDraw()};
        const check=fn=>p.evaluate(fn);
        const choose=async name=>{
            await p.selectOption('#group',name);await waitDraw();
            const r=await check(()=>[document.querySelectorAll('#list .entry').length,new Set(currentMeshes.map(x=>x.world.part)).size]);
            assert.ok(r[0]>0);assert.equal(r[0],r[1]);return r[0];
        };
        await p.goto(url);
        await p.waitForFunction(()=>document.body.dataset.ready==='true'||$('loading').textContent==='Affichage interrompu');
        assert.deepEqual(issues,[]);await waitDraw();
        const meta=await check(()=>({
            parts:parts.size,joints:Object.keys(model.joints).length,flex:cableParts.size,
            frames:model.frameCount,objects:model.objects.length,keys:currentMeshes.length,
            triangles:triangles,preview:!!model.preview,groups:model.groupCount
        }));
        console.log('source',JSON.stringify(meta));
        assert.deepEqual([meta.parts,meta.joints,meta.flex,meta.frames,meta.objects,meta.groups],[1261,454,35,216,1491,1038]);
        assert.equal(meta.triangles,meta.preview?371360:2864518);
        assert.equal(await check(()=>model.indexCount/3),meta.preview?521244:3014402);
        assert.equal(await check(()=>choices.filter(([k])=>!parts.has(k)).length),0);
        await snap('assembled');
        await p.locator('#scene').click();
        await waitDraw();
        const part=await check(()=>state.selected);
        assert.ok(part);console.log('assembly centre',part);
        await act('isolate');
        assert.ok(await check(()=>state.solo&&currentMeshes.length>0&&currentMeshes.every(o=>o.world.part===state.selected)));
        await act('reset');
        await act('slice');
        assert.ok(await p.isVisible('#cutbox'));
        await snap('inside');
        const plane=await check(()=>clipping());await act('flip');
        assert.ok((await check(()=>clipping())).every((v,i)=>Math.abs(v+plane[i])<1e-8));
        await snap('cut');
        await act('reset');
        await act('spread');
        assert.equal(await check(()=>state.frame),0);await snap('layout');
        await act('next');assert.equal(await check(()=>state.frame),1);
        await act('prev');assert.equal(await check(()=>state.frame),0);
        await p.locator('#scrub').focus();await p.keyboard.press('End');
        await waitDraw();assert.equal(await check(()=>state.frame),215);
        await p.locator('#query').fill('Rebord imprimé');
        assert.ok(await p.locator('#list .entry').count()>0);
        await p.locator('#query').fill('plate_rim_R1');
        await p.locator('#query').press('Enter');await waitDraw();
        assert.equal(await check(()=>state.selected),'plate_rim_R1');
        assert.equal(await p.locator('#detail .ref').textContent(),'plate_rim_R1');
        await snap('rim');await act('clear');
        assert.equal(await choose('cables'),35);
        await snap('cables');
        await act('clear');
        await p.setViewportSize({width:390,height:844});await waitDraw();await snap('mobile');
        assert.ok(await check(()=>document.documentElement.scrollWidth<=innerWidth+1));
        await p.setViewportSize({width:1280,height:800});await waitDraw();
        if(!quick) {
            const counts={};
            for(const name of ['wheel','arm','power','mast','core','bare','shell','fasteners'])counts[name]=await choose(name);
            assert.equal(counts.fasteners,697);console.log('groups',counts);
            await act('screws');assert.equal(await check(()=>state.screws),true);
            assert.ok(await check(()=>currentMeshes.every(o=>parts.get(o.world.part).kind!=='fastener')));
            await act('clear');
            await p.locator('#shortcuts button').first().click();await waitDraw();
            assert.ok(await check(()=>state.solo&&state.selected==='plate_R'));
            await snap('plate');await act('clear');
            await p.locator('#query').fill('cam_lead_F');await p.locator('#query').press('Enter');
            await waitDraw();
            const views=await check(()=>Array.from({length:216},(_,i)=>frameMeshes(i).filter(q=>q.world.part==='cam_lead_F').length));
            assert.ok(views.every(v=>v>0));
            await act('spread');await snap('lead');await act('reset');
            await p.locator('#play').click();
            await p.waitForFunction(()=>state.frame>1&&state.frame<215);
            await p.evaluate(()=>stop());
            await waitDraw();assert.ok(await check(()=>state.frame>0));
            await p.evaluate(()=>seek(210));await waitDraw();
            await p.locator('#play').click();await p.waitForFunction(()=>!state.playing&&state.frame===215);
            await waitDraw();console.log('playback ok');
            for(const [width,height]of [[320,640],[768,1024],[992,740],[1920,1080]]){
                await p.setViewportSize({width,height});await waitDraw();
                assert.ok(await check(()=>document.documentElement.scrollWidth<=innerWidth+1),String(width));
            }
        }
        await act('help');assert.ok(await p.isVisible('#info'));await act('close');
        assert.deepEqual(other,[]);assert.deepEqual(issues,[]);console.log('OK');
    }catch(e){if(issues.length)console.error(issues);throw e}
    finally{server.close();await browser.close()}
})().catch(err=>{console.error(err);process.exit(1)});
