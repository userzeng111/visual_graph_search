// 真实两图三后端的来源与兼容性检查；无人工标注，不计算识别精确率。
'use strict';
const fs=require('node:fs');
const path=require('node:path');
const assert=require('node:assert/strict');
const root=path.resolve(process.argv[2] || path.join(__dirname,'../validation/backends_20260921'));
const readJson=file=>JSON.parse(fs.readFileSync(file,'utf8'));
const rawNames=['region','base_region','layer_mask','lethal','inflated','occupied','unclassified','ceiling_known'];
const summaries=[];
function enclosedUnknown(layers,rows,cols) {
  const visited=new Uint8Array(layers.length),queue=new Int32Array(layers.length);
  let components=0,cells=0;
  for(let start=0;start<layers.length;++start) {
    if(visited[start] || !(layers[start]&32)) continue;
    let head=0,tail=1,touchesEdge=false;queue[0]=start;visited[start]=1;
    while(head<tail) {
      const id=queue[head++],row=Math.floor(id/cols),col=id%cols;
      if(row===0 || col===0 || row===rows-1 || col===cols-1) touchesEdge=true;
      for(let dr=-1;dr<=1;++dr) for(let dc=-1;dc<=1;++dc) {
        const rr=row+dr,cc=col+dc,next=rr*cols+cc;
        if(rr<0 || cc<0 || rr>=rows || cc>=cols || visited[next] || !(layers[next]&32)) continue;
        visited[next]=1;queue[tail++]=next;
      }
    }
    if(!touchesEdge) {++components;cells+=tail;}
  }
  // 这里只计“不与地图外边界连通”的未知格，不声称所有封闭缺测都是道路。
  return {components,cells};
}
for(const mapName of ['park','garden']) {
  const baseline=path.join(root,'baseline_'+mapName);
  const old=readJson(path.join(baseline,'meta.json'));
  for(const backend of ['local','grid_map','csf']) {
    const dir=path.join(root,mapName+'_'+backend);
    const meta=readJson(path.join(dir,'meta.json'));
    const completion=readJson(path.join(dir,'ground_completion.json'));
    const layers=fs.readFileSync(path.join(dir,'layer_mask.raw'));
    const lethal=fs.readFileSync(path.join(dir,'lethal.raw'));
    const observed=backend==='local' ? null : fs.readFileSync(path.join(dir,'terrain_observed.raw'));
    const modelHeight=observed ? fs.readFileSync(path.join(dir,'terrain_height.bin')) : null;
    const count=meta.rows*meta.cols;
    assert.equal(meta.backend_id,backend);
    for(const key of ['rows','cols','resolution','origin_x','origin_y','filtered_points']) assert.equal(meta[key],old[key],key+'改变');
    assert.equal(meta.ground_points+meta.obstacle_points,meta.filtered_points,'分割点数不守恒');
    assert(meta.ground_points>0 && meta.obstacle_points>0,'地面或实体点集为空');
    assert.equal(meta.voxel_size,0);assert.equal(meta.inflation_enabled,false);
    assert.equal(meta.terrain_limits_enabled,false);
    for(const key of ['ground_z','ground_patch','ground_model_cell','ground_evidence']) assert.equal(meta[key].length,count,key+'尺寸错误');
    assert.equal(layers.length,count);
    const terrainCount=meta.terrain_geometry ? meta.terrain_geometry.rows*meta.terrain_geometry.cols : count;
    if(observed) {assert.equal(observed.length,terrainCount);assert.equal(modelHeight.length,terrainCount*8);}
    const layerCounts=Array(8).fill(0),evidenceCounts=Array(4).fill(0);
    let multiHeight=0,knownGround=0;
    const inferred=new Set(completion.filter(item=>item.kind===2).map(item=>item.index));
    for(let i=0;i<count;++i) {
      for(let bit=0;bit<8;++bit) if(layers[i]&(1<<bit)) ++layerCounts[bit];
      const bands=layers[i]&14;
      if(bands && (bands&(bands-1))) ++multiHeight;
      const evidence=meta.ground_evidence[i];
      assert(evidence>=0 && evidence<=3,'未知来源类型');++evidenceCounts[evidence];
      if(meta.ground_z[i]!==null) {++knownGround;assert(evidence>0,'有限地面缺少来源');}
      else {assert.equal(evidence,0);assert(lethal[i],'无地面区域被放行');}
      if(evidence===3) assert(inferred.has(i),'推断地面缺少补全记录');
      if(observed) {
        assert.equal(meta.ground_patch[i],-1,'外部模型伪装为RANSAC块');
        const source=meta.ground_model_cell[i];
        if(evidence===1 || evidence===2) {
          assert(source>=0 && source<terrainCount && observed[source], '模型地面缺少实测源格');
          assert(Number.isFinite(modelHeight.readDoubleLE(source*8)), '模型地面来源高程无效');
        }
      }
    }
    if(backend==='local') {
      for(const name of rawNames) assert(fs.readFileSync(path.join(dir,name+'.raw')).equals(fs.readFileSync(path.join(baseline,name+'.raw'))),'默认后端图层回归：'+name);
      for(const key of ['ground_z','ground_patch','ground_surface','reference_ground_z','ceiling_z','cost']) assert.deepEqual(meta[key],old[key],'默认后端高程/来源回归：'+key);
    } else {
      assert.equal(meta.backend_revision.length,40,'缺少固定上游版本');
      assert(meta.model_points>0 && meta.terrain_observed_cells>0,'没有实际模型或地面观测');
    }
    const result=readJson(path.join(dir,'navigation_check.json'));
    assert(result.success && !result.fallback,'真实车辆规划未成功');
    const log=fs.readFileSync(path.join(dir,'navigation.log'),'utf8');
    const roiDir=path.join(dir,'roi');
    let roi=null;
    if(fs.existsSync(path.join(roiDir,'roi_view.json'))) {
      const view=readJson(path.join(roiDir,'roi_view.json'));
      assert(layers.equals(fs.readFileSync(path.join(roiDir,'layer_mask.raw'))),'ROI截图流程改变完整地图');
      for(const stage of view.stages) assert(fs.existsSync(path.join(roiDir,stage[2]+'.png')),'缺少ROI阶段截图');
      const counts=Array(8).fill(0),heights=[];
      const halfY=view.world_height/2,halfX=halfY*view.width/view.height;
      let cells=0;
      for(let row=0;row<meta.rows;++row) for(let col=0;col<meta.cols;++col) {
        const x=meta.origin_x+(col+.5)*meta.resolution,y=meta.origin_y+(row+.5)*meta.resolution;
        if(Math.abs(x-view.center_x)>halfX || Math.abs(y-view.center_y)>halfY) continue;
        ++cells;const id=row*meta.cols+col;
        for(let bit=0;bit<8;++bit) if(layers[id]&(1<<bit)) ++counts[bit];
        if(meta.ground_z[id]!==null) heights.push(meta.ground_z[id]);
      }
      heights.sort((a,b)=>a-b);
      roi={center:[view.center_x,view.center_y],worldHeight:view.world_height,cells,layerCounts:counts,
        knownGround:heights.length,z05:heights[Math.floor(heights.length*.05)],z95:heights[Math.floor(heights.length*.95)]};
    }
    summaries.push({map:mapName,backend,groundPoints:meta.ground_points,obstaclePoints:meta.obstacle_points,
      knownGround,layerCounts,multiHeight,evidenceCounts,completion:completion.length,
      enclosedUnknown:enclosedUnknown(layers,meta.rows,meta.cols),
      totalMs:Number(log.match(/总耗时 (\d+) ms/)?.[1]),route:result,roi});
  }
}
fs.writeFileSync(path.join(root,'comparison.json'),JSON.stringify(summaries,null,2));
const stages=readJson(path.join(root,'park_local/roi/roi_view.json')).stages;
const html=`<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>三后端同ROI对照</title>
<style>body{font:16px system-ui;background:#111722;color:#eee;margin:24px}select{font:inherit;margin:8px;padding:5px}main{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px}img{width:100%}a{color:#8ecbff}h2{font-size:18px}</style>
<h1>真实地图：三后端同ROI阶段对照</h1><p>完整 PCD 计算，仅相机聚焦；默认车辆 2×1×1.5m、顶部余量0.5m，不降采样、不膨胀。图片的点云显示抽样不等于计算丢点。</p>
<p>自实现保持默认。CSF 的0.12m地面容差大于自实现/grid_map的0.06m；绿色多不能单独证明更准确。灰色实体仍阻挡，深色缺测不因模型存在而放行。</p>
<label>地图<select id="map"><option>park</option><option>garden</option></select></label><label>阶段<select id="stage">${stages.map(s=>`<option value="${s[2]}">${s[0]==='patches'?'后端地面模型':s[3]}</option>`).join('')}</select></label>
<main>${['local','grid_map','csf'].map(b=>`<section data-backend="${b}"><h2>${b}</h2><a class="image"><img></a><p><a class="all">此后端全部11阶段</a></p></section>`).join('')}</main>
<script>const map=document.getElementById('map'),stage=document.getElementById('stage');function refresh(){document.querySelectorAll('section').forEach(s=>{const p=map.value+'_'+s.dataset.backend+'/roi/';s.querySelector('img').src=p+stage.value+'.png';s.querySelector('img').alt=map.value+' '+s.dataset.backend+' '+stage.selectedOptions[0].text;s.querySelector('.image').href=p+stage.value+'.png';s.querySelector('.all').href=p+'ROI阶段截图索引.html';});}stage.value='11_top';map.onchange=stage.onchange=refresh;refresh();</script></html>`;
fs.writeFileSync(path.join(root,'三后端同ROI对照.html'),html);
console.log('两图三后端来源/车辆规划通过，默认自实现与改造前图层及高程完全一致。');
console.log(JSON.stringify(summaries,null,2));
