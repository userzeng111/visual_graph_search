'use strict';
// 渲染教学文档并检查公式、Mermaid及本地结果图片；输出仅写入验证目录。
const fs=require('node:fs'),path=require('node:path'),{pathToFileURL}=require('node:url');
const assert=require('node:assert/strict');
const deps=process.env.PCDNAV_DOC_DEPS || 'C:/Users/曾云飞/AppData/Local/npm-cache/_npx/bb5080edadc5bb36/node_modules';
const pw=process.env.PCDNAV_PLAYWRIGHT || 'C:/Users/曾云飞/AppData/Local/npm-cache/_npx/31e32ef8478fbf80/node_modules/playwright';
const katex=require(path.join(deps,'katex'));
const output=path.resolve(process.env.PCDNAV_DOC_OUTPUT || 'native_nav/validation/full_pipeline_20260922/docs');
const files=process.argv.slice(2);assert(files.length,'请传入需要验证的Markdown文档路径');
const escape=s=>s.replaceAll('&','&amp;').replaceAll('<','&lt;').replaceAll('"','&quot;');
(async()=>{
 fs.mkdirSync(output,{recursive:true});
 const {marked}=await import(pathToFileURL(path.join(deps,'marked/lib/marked.esm.js')));
 const browser=await require(pw).chromium.launch({headless:true,channel:'chrome'});
 const reports=[];
 try{
  for(const file of files){
   const absolute=path.resolve(file),md=fs.readFileSync(absolute,'utf8'),math=[];
   // 代码块和行内代码保持原样，避免把PowerShell变量当成公式。
   const masked=md.replace(/```[\s\S]*?```|`[^`\n]+`|\$\$([\s\S]*?)\$\$|\$([^$\n]+)\$|\\\[([\s\S]*?)\\\]|\\\(([\s\S]*?)\\\)/g,(whole,display,inline,bracket,parenthesis)=>{
    if(whole.startsWith('`'))return whole;
    const index=math.length;
    math.push(katex.renderToString(display??inline??bracket??parenthesis,{displayMode:display!==undefined||bracket!==undefined,throwOnError:true,strict:'error'}));
    return 'DOCMATHTOKEN'+index+'END';
   });
   let html=marked.parse(masked);
   html=html.replace(/DOCMATHTOKEN(\d+)END/g,(_,index)=>math[Number(index)]);
   const name=path.basename(file,'.md'),pageFile=path.join(output,name+'.html');
   const base=pathToFileURL(path.dirname(absolute)+path.sep).href;
   const css=pathToFileURL(path.join(deps,'katex/dist/katex.min.css')).href;
   fs.writeFileSync(pageFile,`<!doctype html><html lang="zh-CN"><meta charset="utf-8"><base href="${escape(base)}"><link rel="stylesheet" href="${css}"><title>${escape(name)}</title><style>body{font:17px/1.8 "Microsoft YaHei",sans-serif;color:#202b38;background:#f7f9fc;margin:0}main{max-width:1100px;margin:auto;padding:40px;background:white}h1,h2,h3{line-height:1.4}h2{margin-top:48px;border-bottom:2px solid #dce5ed;padding-bottom:12px}img,svg{max-width:100%;height:auto}table{border-collapse:collapse;width:100%;font-size:15px}th,td{border:1px solid #ccd6e0;padding:8px;text-align:left}pre{white-space:pre-wrap;overflow-wrap:anywhere;background:#edf2f7;padding:15px}details{border:1px solid #c7d6e5;padding:14px;margin:16px 0}summary{cursor:pointer;font-weight:bold}.katex-display{overflow-x:auto;padding:8px}.diagram{margin:22px 0;overflow:auto}a{color:#125ea5}</style><main>${html}</main></html>`);
   const page=await browser.newPage({viewport:{width:1440,height:1000}});
   await page.goto(pathToFileURL(pageFile).href);
   await page.addScriptTag({path:path.join(deps,'mermaid/dist/mermaid.min.js')});
   const diagrams=await page.evaluate(async()=>{
    mermaid.initialize({startOnLoad:false,securityLevel:'strict',theme:'default'});
    document.querySelectorAll('details').forEach(x=>x.open=true);
    const results=[];
    for(const [index,code] of [...document.querySelectorAll('code.language-mermaid')].entries()){
     const definition=code.textContent;await mermaid.parse(definition);
     const {svg}=await mermaid.render('diagram'+index,definition);
     const div=document.createElement('div');div.className='diagram';div.innerHTML=svg;code.parentElement.replaceWith(div);
     results.push({index,type:definition.trim().split(/\s/)[0]});
    }
    await document.fonts.ready;
    await Promise.all([...document.images].map(i=>i.complete?Promise.resolve():new Promise(resolve=>{i.onload=resolve;i.onerror=resolve;})));
    return results;
   });
   const broken=await page.evaluate(()=>[...document.images].filter(i=>!i.naturalWidth).map(i=>i.src));
   assert.equal(broken.length,0,'存在无法加载的结果图：'+broken.join(','));
   const count=await page.locator('img').count();
   await page.screenshot({path:path.join(output,name+'_首页.png')});
   for(let i=0;i<diagrams.length;i++)await page.locator('.diagram').nth(i).screenshot({path:path.join(output,name+'_图'+(i+1)+'.png')});
   reports.push({file:absolute,math_count:math.length,diagrams,image_count:count,broken_images:broken,html:pageFile,status:'通过'});
   await page.close();
  }
 }finally{await browser.close();}
 fs.writeFileSync(path.join(output,'render_check.json'),JSON.stringify(reports,null,2));
 console.log(JSON.stringify(reports,null,2));
})().catch(error=>{console.error('教学文档验证失败：',error);process.exitCode=1;});
