// 保持完整地图计算，仅将各阶段相机聚焦到同一反馈区域。
'use strict';
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const {spawn} = require('node:child_process');
const root = path.resolve(__dirname, '..');
const output = path.resolve(process.argv[2] || path.join(root, 'validation/ghost_cleanup_20260920/park_roi_stages'));
const pcd = process.argv[3] ? path.resolve(process.argv[3]) : [path.resolve(root, '../PCD/maps/lio_park_GlobalMap.pcd'),
  path.resolve(root, '../../../PCD/maps/lio_park_GlobalMap.pcd')].find(file => fs.existsSync(file));
if (!pcd) throw new Error('未找到真实park地图，请放入仓库PCD/maps目录');
const backend = process.argv[4] || 'local';
if (!['local','grid_map','csf'].includes(backend)) throw new Error('后端须为local、grid_map或csf');
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const stages = [
  ['raw',0,'01_raw','原始点云'],
  ['voxel',0,'02_voxel','降采样关闭：保留原始点'],
  ['filtered',0,'03_filtered','孤立点去噪：青蓝保留、红色剔除'],
  [backend === 'local' ? 'patches' : 'terrain',backend === 'local' ? 4 : 5,'04_planes',backend === 'local' ? '粗块与连续局部地面' : '开源后端原生地面模型与绿色实测地面'],
  ['segmentation',3,'05_segmentation','地面分割：绿色地面、红色非地面'],
  ['ground',0,'06_ground','提取的地面点'],
  ['obstacles',0,'07_obstacles','分割后的非地面点'],
  ['relative',0,'08_relative','相对地面高度：仅此阶段使用相对Z'],
  ['rejected',0,'09_rejected','剔除点复查：红色孤立噪声、橙色疑似残影'],
  ['costmap',0,'10_costmap','保留真实高度的代价实体（顶视）'],
  ['top',0,'11_top','最终代价地图投影'],
];
const roi = {center_x:103.9509773, center_y:200.7821655, world_height:24, width:1280, height:900};
if (process.argv[5]) {
  const values=process.argv[5].split(',').map(Number);
  if(values.length!==3 || !values.every(Number.isFinite) || values[2]<=0) throw new Error('ROI相机参数须为x,y,正视野高度');
  [roi.center_x,roi.center_y,roi.world_height]=values;
}
const env={...process.env};
const pathKeys=Object.keys(env).filter(key=>key.toLowerCase()==='path');
const inherited=pathKeys.map(key=>env[key]).filter(Boolean).join(path.delimiter);
pathKeys.forEach(key=>delete env[key]);
env.PATH=[pcl+'/bin',pcl+'/3rdParty/VTK/bin',pcl+'/3rdParty/Boost/bin',pcl+'/3rdParty/OpenNI2/Redist',inherited].join(path.delimiter);
fs.mkdirSync(output,{recursive:true});
const child=spawn(path.join(root,'build/bin/Release/pcdnav_cli.exe'),[
  '--pcd',pcd,'--ground-backend',backend,'--costmap-only','--embedded-view','--export-dir',output,
],{windowsHide:true,env});
let buffer='', log='', ready=false, baseline, index=0, phase='initial', failure;
const timer=setTimeout(()=>fail(new Error('ROI阶段截图超时')),300000);
function fail(error){failure=error;child.kill();}
function next(){
  if(index===stages.length){phase='done';child.stdin.end('close\n');return;}
  phase='view';
  child.stdin.write(`view ${stages[index][0]} 255 ${stages[index][1]} ${roi.width} ${roi.height}\n`);
}
child.on('error',fail);
child.stderr.on('data',chunk=>{log+=chunk;});
child.stdout.setEncoding('utf8');
child.stdout.on('data',chunk=>{
  buffer+=chunk;log+=chunk;
  let end;
  while((end=buffer.indexOf('\n'))>=0){
    const line=buffer.slice(0,end).trim();buffer=buffer.slice(end+1);
    try{
      if(line==='@@VTK_READY'){ready=true;baseline=fs.readFileSync(path.join(output,'layer_mask.raw'));}
      if(line.startsWith('@@VTK_ERROR')){
        if(phase==='invalid'){next();continue;}
        throw Error(line);
      }
      if(!line.startsWith('@@VTK_FRAME'))continue;
      assert(ready,'截图早于地图计算完成');
      if(phase==='initial'){
        phase='invalid';child.stdin.write('focus NaN 200 24\n');continue;
      }
      if(phase==='view'){
        phase='focus';child.stdin.write(`focus ${roi.center_x} ${roi.center_y} ${roi.world_height}\n`);continue;
      }
      assert.equal(phase,'focus','截图状态不一致');
      const png=fs.readFileSync(path.join(output,'vtk_frame.png'));
      assert.equal(png.subarray(1,4).toString(),'PNG');
      assert.equal(png.readUInt32BE(16),roi.width);assert.equal(png.readUInt32BE(20),roi.height);
      fs.writeFileSync(path.join(output,stages[index][2]+'.png'),png);
      console.log(stages[index][3]);++index;next();
    }catch(error){fail(error);return;}
  }
});
child.on('close',code=>{
  clearTimeout(timer);fs.writeFileSync(path.join(output,'capture.log'),log);
  try{
    if(failure)throw failure;
    assert.equal(code,0);assert.equal(index,stages.length);
    assert(baseline.equals(fs.readFileSync(path.join(output,'layer_mask.raw'))),'截图操作改动计算结果');
    fs.writeFileSync(path.join(output,'roi_view.json'),JSON.stringify({...roi,pcd,backend,processing:'完整PCD计算，仅相机聚焦，未裁剪重拟合',stages},null,2));
    const html=`<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>同一ROI阶段验证</title><style>body{background:#10151e;color:#eee;font:16px system-ui;margin:24px}main{max-width:1280px;margin:auto}section{margin:24px 0}img{width:100%}a{color:#8cc8ff}</style><main><h1>反馈区域：同一ROI阶段验证</h1><p>完整真实地图计算（后端 ${backend}），仅相机聚焦；所有图片XY中心(${roi.center_x}, ${roi.center_y})、范围${(roi.world_height*roi.width/roi.height).toFixed(3)}×${roi.world_height}米一致。俯视方向一致；相对高度阶段的Z含义不同。原始PCD没有裁剪或改写。</p><p>显示说明：点云与三维网格沿用程序的显示抽样，不能按图片中的点数统计原始观测数量；最终投影图使用完整栅格。抽样仅影响显示，计算仍使用完整输入。</p>${stages.map(s=>`<section><h2>${s[3]}</h2><a href="${s[2]}.png"><img loading="lazy" src="${s[2]}.png" alt="${s[3]}"></a></section>`).join('')}</main></html>`;
    fs.writeFileSync(path.join(output,'ROI阶段截图索引.html'),html);
    console.log('同一ROI阶段截图完成：'+output);
  }catch(error){console.error(error);process.exitCode=1;}
});
