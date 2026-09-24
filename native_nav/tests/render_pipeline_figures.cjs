'use strict';
// 把真实程序同ROI截图排成对照图，不重着色、不修改点云或地图。
const fs=require('node:fs'),path=require('node:path'),{pathToFileURL}=require('node:url');
const assert=require('node:assert/strict');
const root=path.resolve(process.argv[2] || 'native_nav/validation/full_pipeline_20260922');
const unified=process.argv.includes('--unified');
const fixedOnly=process.argv.includes('--fixed-only');
const threshold=Number(process.env.PCDNAV_TEST_THRESHOLD || '.06');
assert(Number.isFinite(threshold)&&threshold>0,'测试分类阈值必须为正数');
const baseline=path.resolve(process.env.PCDNAV_TEST_BASELINE || 'native_nav/validation/full_pipeline_20260922');
const parameterNote=threshold>.12?'分类与共用拟合容差同时调整为'+threshold+'m；其余参数保持原值。':'算法专属参数保持原值。';
function classificationAt(directory,backend){
 const fd=fs.openSync(path.join(directory,'meta.json'),'r'),buffer=Buffer.alloc(65536);
 let size;try{size=fs.readSync(fd,buffer,0,buffer.length,0);}finally{fs.closeSync(fd);}
 const text=buffer.subarray(0,size).toString('utf8'),end=text.indexOf(',"ground_z":[');
 assert(end>0,'元数据标量头缺失或超长');
 const meta=JSON.parse(text.slice(0,end)+'}');
 return backend==='csf'?meta.backend_parameters.threshold:meta.ground_classification_threshold;
}
const pw=process.env.PCDNAV_PLAYWRIGHT || 'C:/Users/曾云飞/AppData/Local/npm-cache/_npx/31e32ef8478fbf80/node_modules/playwright';
(async()=>{
 const sections=[];
 for(const map of ['park','garden']){
  if(fixedOnly){
   for(const [id,file,label] of [['costmap','costmap.png','完整地图俯视导出'],['route','route_focus.png','相同请求路线的保存结果复核']])
    sections.push({id:map+'_'+id+'_compare',title:map+'：统一'+threshold+'m阈值，'+label,note:'local与CSF真实输出；曲率成功与参考回退以各图状态为准。此图不替代VTK分阶段验证。',cards:['local','csf'].map(b=>({label:b+' / '+classificationAt(path.join(root,'fixed_'+map+'_'+b),b)+' m',image:'fixed_'+map+'_'+b+'/'+file}))});
   continue;
  }
  if(unified){
   for(const b of ['local','csf'])assert.equal(classificationAt(path.join(root,map+'_'+b),b),threshold,'图标题与实际阈值不一致');
   for(const [id,file,label] of [['segmentation','05_segmentation','地面分割：绿=地面，红=非地面'],['ground','06_ground','提取的地面点'],['costmap','11_top','代价投影：绿=可行候选，红=车体障碍，橙=低障，紫=高空，灰=占据待定']])
    sections.push({id:map+'_'+id+'_compare',title:map+'：统一'+threshold+'m分类阈值，'+label,note:'完整真实地图计算，仅相机聚焦相同区域；'+parameterNote+'颜色或覆盖差异不是准确率。',cards:['local','csf'].map(b=>({label:b+' / '+threshold+' m',image:map+'_'+b+'/roi/'+file+'.png'}))});
   for(const b of process.env.PCDNAV_TEST_BASELINE?['local','csf']:['csf']){
    const before=JSON.parse(fs.readFileSync(path.join(baseline,map+'_'+b,'roi/roi_view.json'),'utf8'));
    const after=JSON.parse(fs.readFileSync(path.join(root,map+'_'+b,'roi/roi_view.json'),'utf8'));
    for(const key of ['center_x','center_y','world_height','width','height','pcd'])assert.equal(before[key],after[key],'前后对照相机或输入不一致：'+key);
    sections.push({id:map+'_'+b+'_threshold_compare',title:map+'：'+b+'分类阈值调整前后',note:'相同ROI最终代价投影；左侧为此前实跑基线，右侧为本轮新测试。'+parameterNote,cards:[{label:b+' / '+classificationAt(path.join(baseline,map+'_'+b),b)+' m（旧）',image:path.relative(root,path.join(baseline,map+'_'+b,'roi/11_top.png')).split(path.sep).join('/')},{label:b+' / '+threshold+' m（新）',image:map+'_'+b+'/roi/11_top.png'}]});
   }
   continue;
  }
  sections.push({id:map+'_costmap_compare',title:map+'：三后端定制代价地图，同一ROI',note:'三列共用车辆规则与颜色：绿=地面可行候选，红=车体障碍，橙=低障，紫=高空，灰=占据待定；类别可共存。',cards:['local','grid_map','csf'].map(b=>({label:b,image:map+'_'+b+'/roi/11_top.png'}))});
  sections.push({id:map+'_native_compare',title:map+'：原始观测与两种原生输出，同一ROI',note:'三列数据类型不同：原始点云、高程格、逐点地面标签。颜色不可当作相同车辆类别比较。',cards:[{label:'原始点云',image:map+'_native_csf/raw_roi.png'},{label:'grid_map 原生高程',image:map+'_native_grid_map/terrain_roi.png'},{label:'CSF 原生分割（绿地面/红非地面）',image:map+'_native_csf/segmentation_roi.png'}]});
 }
 for(const s of sections)for(const c of s.cards)assert(fs.existsSync(path.join(root,c.image)),'缺少真实运行截图：'+c.image);
 const html='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>真实运行同ROI对照</title><style>body{margin:0;background:#edf2f7;font:20px/1.5 "Microsoft YaHei",sans-serif;color:#1d2d42}section{padding:24px;width:1920px;box-sizing:border-box;margin-bottom:24px;background:white}h1{font-size:30px;margin:0 0 10px}p{margin:8px 0 18px}.cards{display:grid;grid-template-columns:repeat(3,1fr);gap:16px}.card{border:1px solid #9eafc1;background:#141c28}.card b{display:block;padding:10px;color:#fff;font-size:22px}.card img{width:100%;display:block}a{color:inherit}</style>'+sections.map(s=>'<section id="'+s.id+'"><h1>'+s.title+'</h1><p>'+s.note+'</p><div class="cards">'+s.cards.map(c=>'<div class="card"><b>'+c.label+'</b><a href="'+c.image+'"><img src="'+c.image+'"></a></div>').join('')+'</div></section>').join('')+'</html>';
 const file=path.join(root,'comparison_figures.html');fs.writeFileSync(file,(unified||fixedOnly)?html.replace('repeat(3,1fr)','repeat(2,1fr)'):html);
 const browser=await require(pw).chromium.launch({headless:true,channel:'chrome'});
 try{
  const page=await browser.newPage({viewport:{width:1960,height:1000}});await page.goto(pathToFileURL(file).href);
  await page.evaluate(async()=>{await document.fonts.ready;await Promise.all([...document.images].map(i=>i.decode()));});
  for(const s of sections)await page.locator('#'+s.id).screenshot({path:path.join(root,s.id+'.png')});
  const record={source:'本轮真实程序PNG，仅排版对照，没有重着色或改写数据',figures:sections};
  fs.writeFileSync(path.join(root,'figure_manifest.json'),JSON.stringify(record,null,2));
  console.log('已生成'+sections.length+'张真实运行对照图：'+root);
 }finally{await browser.close();}
})().catch(e=>{console.error('生成对照图失败：',e);process.exitCode=1;});
