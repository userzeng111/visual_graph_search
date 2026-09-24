'use strict';
// 对真实输出做参数、点数和地图差异核查；差异不是分类准确率。
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const {createHash}=require('node:crypto');
const root=path.resolve(process.argv[2] || 'native_nav/validation/unified_local_csf_20260923');
const baseline=path.resolve(process.env.PCDNAV_TEST_BASELINE || 'native_nav/validation/full_pipeline_20260922');
const threshold=Number(process.env.PCDNAV_TEST_THRESHOLD || '.06');
assert(Number.isFinite(threshold)&&threshold>0,'测试分类阈值必须为正数');
const fixedOnly=process.argv.includes('--fixed-only');
function read(file){
  if(path.basename(file)!=='meta.json')return JSON.parse(fs.readFileSync(file,'utf8'));
  // ponytail: 当前导出标量头小于64KB；超过时显式失败，再按导出结构扩大或改流式读取。
  const fd=fs.openSync(file,'r'),buffer=Buffer.alloc(65536);
  let count;try{count=fs.readSync(fd,buffer,0,buffer.length,0);}finally{fs.closeSync(fd);}
  const head=buffer.subarray(0,count).toString('utf8'),end=head.indexOf(',"ground_z":[');
  assert(end>0,'元数据标量头超出64KB或导出结构变化：'+file);
  return JSON.parse(head.slice(0,end)+'}');
}
function hash(file,mapArrays=false){
  const fd=fs.openSync(file,'r'),buffer=Buffer.alloc(1024*1024),digest=createHash('sha256');
  let first=true,count;
  try{while((count=fs.readSync(fd,buffer,0,buffer.length,null))>0){
    let start=0;
    if(first&&mapArrays){start=buffer.subarray(0,count).indexOf(Buffer.from(',"ground_z":['));assert(start>0,'地图数组起始字段缺失');}
    digest.update(buffer.subarray(start,count));first=false;
  }}finally{fs.closeSync(fd);}
  return digest.digest('hex');
}
const records=[],comparisons=[],inputs=[];
for(const map of ['park','garden']) {
  const pcd=path.resolve('PCD/maps/lio_'+map+'_GlobalMap.pcd');
  inputs.push({map,pcd,sha256:hash(pcd)});
  const current={};
  for(const backend of ['local','csf']) {
    const dir=path.join(root,(fixedOnly?'fixed_':'')+map+'_'+backend),m=read(path.join(dir,'meta.json'));
    const arraysHash=hash(path.join(dir,'meta.json'),true);
    assert.equal(m.backend_id,backend);
    assert.equal(m.resolution,.2);assert.equal(m.voxel_size,0);assert.equal(m.inflation_enabled,false);
    assert.equal(m.ground_classification_threshold,threshold);assert.equal(m.noise_radius,.35);assert.equal(m.noise_min_neighbors,3);
    assert.equal(m.ground_inlier_threshold,Math.max(.12,threshold),'共用拟合容差未按本轮合法配置设置');
    assert.equal(m.vehicle_height,1.5);assert.equal(m.headroom,.5);assert.equal(m.terrain_limits_enabled,false);
    assert.equal(backend==='local'?m.backend_parameters.classification_threshold:m.backend_parameters.threshold,threshold);
    assert.equal(m.ground_points+m.obstacle_points,m.filtered_points,'地面与非地面点数不守恒');
    if(!fixedOnly){
      const roi=read(path.join(dir,'roi/meta.json'));
      assert.deepEqual(roi.backend_parameters,m.backend_parameters,'阶段截图后端参数不一致');
      assert.equal(roi.ground_points,m.ground_points,'阶段截图分类点数不一致');
      assert.equal(hash(path.join(dir,'layer_mask.raw')),hash(path.join(dir,'roi/layer_mask.raw')),'阶段截图与自动导航的地图不一致');
      assert.equal(hash(path.join(dir,'roi/meta.json'),true),arraysHash,'阶段截图的地面高程/代价/来源数组不一致');
      const views=read(path.join(dir,'roi/roi_view.json'));
      assert.equal(views.stages.length,11,'阶段列表不完整');
      for(const stage of views.stages)assert(fs.existsSync(path.join(dir,'roi',stage[2]+'.png')),'阶段截图缺失：'+stage[2]);
    }
    const old=read(path.join(baseline,map+'_'+backend,'meta.json'));
    for(const key of ['rows','cols','origin_x','origin_y','resolution'])assert.equal(m[key],old[key],'旧基线几何不一致：'+key);
    const fixed=read(path.join(root,'fixed_'+map+'_'+backend,'fixed_result.json'));
    const oldFixed=read(path.join(baseline,'fixed_'+map+'_'+backend,'path.json'));
    const fm=read(path.join(root,'fixed_'+map+'_'+backend,'meta.json'));
    assert.equal(hash(path.join(dir,'layer_mask.raw')),hash(path.join(root,'fixed_'+map+'_'+backend,'layer_mask.raw')),'固定路线使用了不同地图');
    assert.equal(hash(path.join(root,'fixed_'+map+'_'+backend,'meta.json'),true),arraysHash,'固定路线的地面高程/代价/来源数组不一致');
    assert.equal(fm.backend_id,backend);assert.equal(fm.filtered_points,m.filtered_points);
    assert.deepEqual(fm.backend_parameters,m.backend_parameters,'固定路线后端参数不一致');
    const bits=Array(8).fill(0),mask=fs.readFileSync(path.join(dir,'layer_mask.raw'));
    const oldMask=fs.readFileSync(path.join(baseline,map+'_'+backend,'layer_mask.raw'));
    for(const value of mask)for(let b=0;b<8;b++)if(value&(1<<b))bits[b]++;
    const route=read(path.join(dir,'path.json'));
    const rec={map,backend,parameters:m.backend_parameters,filtered:m.filtered_points,rejected:m.rejected_points,
      ground:m.ground_points,non_ground:m.obstacle_points,ground_change:m.ground_points-old.ground_points,
      baseline_ground:old.ground_points,baseline_parameters:old.backend_parameters,
      inlier_threshold:m.ground_inlier_threshold,baseline_inlier_threshold:old.ground_inlier_threshold,
      normalized_ground_points:m.normalized_ground_points,removed_ghost_points:m.removed_ghost_points,
      ground_completion_cells:m.ground_completion_cells,
      csf_terrain_unchanged:backend==='csf'?hash(path.join(dir,'terrain_height.bin'))===hash(path.join(baseline,map+'_'+backend,'terrain_height.bin')):null,
      layers:bits,auto_success:fixedOnly?null:route.success,auto_fallback:fixedOnly?null:route.fallback,
      fixed_success:fixed.result.success,fixed_fallback:fixed.result.fallback,
      fixed_curvature_success:fixed.result.success&&!fixed.result.fallback,fixed_message:fixed.result.message,fixed_requested:fixed.requested,
      baseline_fixed_success:oldFixed.success,baseline_fixed_fallback:oldFixed.fallback,
      original_pose_conflicts:(fixed.result.checks||[]).map(check=>({requested_valid:check.requested_valid,
        cells:(check.blocked_cells||[]).map(([row,col])=>({row,col,old_mask:oldMask[row*m.cols+col],new_mask:mask[row*m.cols+col]}))})),
      fixed_length:fm.path_length,rows:m.rows,cols:m.cols,resolution:m.resolution,
      map_hash:hash(path.join(dir,'layer_mask.raw')),map_arrays_hash:arraysHash};
    records.push(rec);current[backend]={m,mask,requested:fixed.requested};
  }
  const a=current.local,b=current.csf;
  assert.deepEqual(a.requested,b.requested,'两后端固定请求不同，不能直接对比');
  if(!fixedOnly){
    const av=read(path.join(root,map+'_local/roi/roi_view.json')),bv=read(path.join(root,map+'_csf/roi/roi_view.json'));
    for(const key of ['center_x','center_y','world_height','width','height','pcd'])assert.equal(av[key],bv[key],'阶段相机/输入不一致：'+key);
  }
  for(const key of ['rows','cols','origin_x','origin_y','resolution','filtered_points','rejected_points','vehicle_height','headroom','noise_radius','noise_min_neighbors','ground_classification_threshold','ground_inlier_threshold','ground_support_radius','obstacle_ground_radius','ground_completion_enabled','terrain_limits_enabled'])assert.equal(a.m[key],b.m[key],'公共配置/输入不一致：'+key);
  let different=0,onlyLocal=0,onlyCsf=0,both=0;
  for(let i=0;i<a.mask.length;i++){
    if(a.mask[i]!==b.mask[i])different++;
    const x=!!(a.mask[i]&1),y=!!(b.mask[i]&1);
    if(x&&y)both++;else if(x)onlyLocal++;else if(y)onlyCsf++;
  }
  comparisons.push({map,different_layer_cells:different,free_both:both,free_only_local:onlyLocal,free_only_csf:onlyCsf});
}
const result={scope:'完整真实地图；分类阈值'+threshold+'m；共用拟合容差'+Math.max(.12,threshold)+'m；无真值，差异不代表准确率',threshold,baseline,validation_scope:fixedOnly?'仅固定路线，自动与阶段图未验收':'自动、固定及阶段图一致性',inputs,records,comparisons};
fs.writeFileSync(path.join(root,fixedOnly?'unified_fixed_summary.json':'unified_summary.json'),JSON.stringify(result,null,2));
console.log(JSON.stringify(result,null,2));
