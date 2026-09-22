'use strict';
// 只读分析原生导出。模型残差与算法间差异均不是独立真值误差。
const fs=require('node:fs'),path=require('node:path'),assert=require('node:assert/strict');
const base=path.resolve(__dirname,'../native_outputs_20260921');
function readPcd(file){
  const data=fs.readFileSync(file),header=data.subarray(0,4096).toString('latin1').match(/^[\s\S]*?^DATA binary\r?\n/m)?.[0];
  assert(header,'仅分析binary PCD');
  const vals=k=>header.match(new RegExp('^'+k+' (.+)$','m'))[1].trim().split(/\s+/);
  const fields=vals('FIELDS'),sizes=vals('SIZE').map(Number),counts=vals('COUNT').map(Number),types=vals('TYPE');
  const offsets=[];let stride=0;for(let j=0;j<fields.length;j++){offsets[j]=stride;stride+=sizes[j]*counts[j];}
  const xyz=['x','y','z'].map(key=>{const j=fields.indexOf(key);assert(j>=0 && sizes[j]===4 && types[j]==='F');return offsets[j];});
  const count=Number(vals('POINTS')[0]);assert.equal(data.length,header.length+count*stride);
  return {count,point(i){return xyz.map(offset=>data.readFloatLE(header.length+i*stride+offset));}};
}
function clothModel(file){
  const data=fs.readFileSync(file);assert.equal(data.length%24,0);
  const n=data.length/24,x0=data.readDoubleLE(0),y0=data.readDoubleLE(8),step=data.readDoubleLE(24)-x0;
  assert(step>0);let width=1;while(width<n && data.readDoubleLE(width*24+8)===y0)width++;
  assert.equal(n%width,0);const height=n/width;
  for(let i=0;i<n;i++){
    assert(Math.abs(data.readDoubleLE(i*24)-(x0+i%width*step))<1e-8);
    assert(Math.abs(data.readDoubleLE(i*24+8)-(y0+Math.floor(i/width)*step))<1e-8);
  }
  const z=(col,row)=>data.readDoubleLE((row*width+col)*24+16);
  return {width,height,step,x0,y0,at(x,y){
    const u=(x-x0)/step,v=(y-y0)/step;
    if(u<0||v<0||u>width-1||v>height-1)return NaN;
    const c=Math.min(Math.trunc(u),width-1),r=Math.min(Math.trunc(v),height-1),c1=Math.min(c+1,width-1),r1=Math.min(r+1,height-1),a=u-c,b=v-r;
    return z(c,r)*(1-a)*(1-b)+z(c,r1)*(1-a)*b+z(c1,r1)*a*b+z(c1,r)*a*(1-b);
  }};
}
function stats(){return {n:0,sum:0,squares:0,abs:[],signed:[],above_020:0,above_030:0,below_minus020:0,abs_over_020:0};}
function add(s,d){s.n++;s.sum+=d;s.squares+=d*d;s.abs.push(Math.abs(d));s.signed.push(d);if(d>.2)s.above_020++;if(d>.3)s.above_030++;if(d<-.2)s.below_minus020++;if(Math.abs(d)>.2)s.abs_over_020++;}
function finish(s){
  s.abs.sort((a,b)=>a-b);s.signed.sort((a,b)=>a-b);const q=(a,p)=>a[Math.floor((a.length-1)*p)]??null;
  return {count:s.n,mean_signed_m:s.n?s.sum/s.n:null,internal_rmse_m:s.n?Math.sqrt(s.squares/s.n):null,
    absolute_p50_m:q(s.abs,.5),absolute_p95_m:q(s.abs,.95),absolute_p99_m:q(s.abs,.99),signed_p05_m:q(s.signed,.05),signed_p95_m:q(s.signed,.95),
    above_model_020_count:s.above_020,above_model_020_fraction:s.n?s.above_020/s.n:null,
    above_model_030_count:s.above_030,above_model_030_fraction:s.n?s.above_030/s.n:null,
    below_model_minus020_count:s.below_minus020,abs_over_020_count:s.abs_over_020,abs_over_020_fraction:s.n?s.abs_over_020/s.n:null};
}
const result={meaning:'内部模型残差和算法间高程差异；没有真值，不是地面精度、误分率或车辆通行判断',maps:{}};
for(const name of ['park','garden']){
  const dir=path.join(base,name+'_csf'),meta=JSON.parse(fs.readFileSync(path.join(dir,'native_meta.json')));
  const cloud=readPcd(path.join(dir,'native_finite_input.pcd')),cloth=clothModel(path.join(dir,'native_csf_cloth.bin'));
  const labels=new Uint8Array(cloud.count),index=fs.readFileSync(path.join(dir,'native_ground_indices.bin'));
  for(let i=0;i<index.length;i+=4){const j=index.readInt32LE(i);assert(j>=0&&j<labels.length&&!labels[j]);labels[j]=1;}
  const cx=name==='park'?103.9509773:63,cy=name==='park'?200.7821655:-18,hh=12,hw=12*1280/900;
  const inside=(x,y)=>x>=cx-hw&&x<=cx+hw&&y>=cy-hh&&y<=cy+hh;
  const ground=stats(),roi=stats();let missing=0,mismatches=0,rawRoi=0,groundRoi=0;
  for(let i=0;i<cloud.count;i++){
    const [x,y,z]=cloud.point(i),h=cloth.at(x,y),inRoi=inside(x,y);if(inRoi)rawRoi++;
    if(!Number.isFinite(h)){missing++;continue;}const d=z-h;
    if((Math.abs(d)<meta.parameters.class_threshold)!==Boolean(labels[i]))mismatches++;
    if(labels[i]){add(ground,d);if(inRoi){groundRoi++;add(roi,d);}}
  }
  assert.equal(missing,0,'存在布料范围之外的原始点');assert.equal(mismatches,0,'重建CSF判定与导出索引不一致');
  const grid=readPcd(path.join(base,name+'_grid_map','native_model.pcd')),diff=stats(),diffRoi=stats(),largest=[];
  for(let i=0;i<grid.count;i++){
    const [x,y,z]=grid.point(i),h=cloth.at(x,y);if(!Number.isFinite(h))continue;const d=z-h;
    add(diff,d);if(inside(x,y))add(diffRoi,d);
    if(largest.length<10||Math.abs(d)>Math.abs(largest[largest.length-1].difference)){
      largest.push({x,y,grid_z:z,csf_z:h,difference:d});largest.sort((a,b)=>Math.abs(b.difference)-Math.abs(a.difference));largest.length=Math.min(largest.length,10);
    }
  }
  result.maps[name]={raw_points:cloud.count,ground_points:index.length/4,ground_fraction:(index.length/4)/cloud.count,
    csf_default_threshold_m:meta.parameters.class_threshold,cloth:{width:cloth.width,height:cloth.height,step:cloth.step},
    raw_outside_cloth:missing,reconstructed_classification_mismatches:mismatches,
    csf_ground_to_own_cloth:finish(ground),roi:{center_x:cx,center_y:cy,width:hw*2,height:hh*2,raw_points:rawRoi,ground_points:groundRoi,csf_ground_to_own_cloth:finish(roi)},
    grid_minus_csf_on_valid_grid_centers:finish(diff),roi_grid_minus_csf:finish(diffRoi),largest_model_disagreements:largest,
    coordinate_note:'算法差异在grid原生模型float32格心坐标采样CSF双精度布料；不是重拟合、真值或精确误差评定'};
  console.log(name,JSON.stringify(result.maps[name]));
}
fs.writeFileSync(path.join(__dirname,'geometry_metrics.json'),JSON.stringify(result,null,2)+'\n');
