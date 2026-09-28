'use strict';
// 用项目现有二维渲染器查看真实导出路线；仅改变视野，不裁剪建图输入或重新规划。
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict'),{pathToFileURL}=require('node:url');
const root=path.resolve(process.argv[2] || 'native_nav/validation/full_pipeline_20260922');
const pw=process.env.PCDNAV_PLAYWRIGHT || 'C:/Users/曾云飞/AppData/Local/npm-cache/_npx/31e32ef8478fbf80/node_modules/playwright';
(async()=>{
 const browser=await require(pw).chromium.launch({channel:'chrome',headless:true});
 const reports=[];
 try{
  for(const map of ['park','garden'])for(const backend of ['local','grid_map','csf']){
   const dir=path.join(root,'fixed_'+map+'_'+backend),result=JSON.parse(fs.readFileSync(path.join(dir,'fixed_result.json'),'utf8'));
   assert(result.result,'固定路线没有导出结果：'+dir);
   const full=JSON.parse(fs.readFileSync(path.join(dir,'meta.json'),'utf8'));
   const meta=Object.fromEntries(['rows','cols','resolution','origin_x','origin_y','vehicle_height','headroom','backend_id','backend_label','backend_revision','backend_parameters'].map(k=>[k,full[k]]));
   const layers=fs.readFileSync(path.join(dir,'layer_mask.raw'));assert.equal(layers.length,meta.rows*meta.cols);
   const page=await browser.newPage({viewport:{width:1600,height:1000}});
   await page.addInitScript(()=>{window.pcdnav={onLog(){}};});
   await page.goto(pathToFileURL(path.resolve('electron_app/index.html')).href);
   await page.waitForFunction(()=>typeof drawNav==='function');
   await page.evaluate(()=>settingsInitialized);
   await page.evaluate(({meta,encoded,result,map,backend})=>{
    const bytes=Uint8Array.from(atob(encoded),c=>c.charCodeAt(0));
    navView={meta,rows:meta.rows,cols:meta.cols,path:result.result.points,layerMask:bytes,baseRegion:[],result:result.result};
    nativeView=null;mapNeedsRebuild=false;routeCurrent=true;
    $('pcd').value='离线结果复核：lio_'+map+'_GlobalMap.pcd';$('groundBackend').value=backend;
    $('mapName').textContent='已加载本轮保存的地图与路径结果';updateBackendResult(meta);
    $('backendResult').textContent+='（保存结果复核）';
    precheckMessage=result.result.message;
    $('start').value=result.requested.start;$('goal').value=result.requested.goal;
    waypointChecks=result.result.checks || [];checkRoles=['起点','终点'];
    const start=result.requested.start.split(',').map(Number),goal=result.requested.goal.split(',').map(Number);
    const xs=[start[0],goal[0],...result.result.points.map(p=>p.x)],ys=[start[1],goal[1],...result.result.points.map(p=>p.y)];
    const minX=Math.min(...xs)-5,maxX=Math.max(...xs)+5,minY=Math.min(...ys)-5,maxY=Math.max(...ys)+5;
    navCamera={centerX:(minX+maxX)/2,centerY:(minY+maxY)/2,zoom:1};
    resizeAll();const base=computeTransform();
    navCamera.zoom=Math.min((cvNav.width-64)/(maxX-minX),(cvNav.height-64)/(maxY-minY))/base.scale;
    drawNav();
    $('statusNav').textContent='读取真实导出结果，未重新规划：'+map+' / '+backend+' / '+result.result.message;
    for(const id of ['btnBuild','btnRun','btnNativeOutput','btnPick'])$(id).disabled=true;
    $('log').textContent='本图复用项目二维渲染器，视野聚焦原始请求点和实际路线。\n'+JSON.stringify(result.requested,null,2);
   },{meta,encoded:layers.toString('base64'),result,map,backend});
   await page.screenshot({path:path.join(dir,'route_focus.png')});
   reports.push({map,backend,success:result.result.success,points:result.result.points.length,image:path.join(dir,'route_focus.png'),source:'读取本次path.json与layer_mask.raw，复用electron_app/renderer.js，仅调整视野'});
   await page.close();
  }
 }finally{await browser.close();}
 fs.writeFileSync(path.join(root,'fixed_route_figures.json'),JSON.stringify(reports,null,2));console.log('固定路线局部结果图完成：'+reports.length+'组');
})().catch(e=>{console.error('固定路线图生成失败：',e);process.exitCode=1;});
