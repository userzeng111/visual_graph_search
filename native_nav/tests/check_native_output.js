'use strict';
// 完整真实PCD构建原生结果；ROI仅用于相机，不裁切算法输入。
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const {spawn} = require('node:child_process');
const {createHash} = require('node:crypto');
const [pcdArg, backend, outputArg, focusArg] = process.argv.slice(2);
assert(pcdArg && ['grid_map','csf'].includes(backend) && outputArg,
  '参数：node check_native_output.js 地图.pcd grid_map|csf 输出目录 [X,Y,视野高度]');
const output = path.resolve(outputArg), pcd = path.resolve(pcdArg);
const focus = (focusArg || '103.9509773,200.7821655,24').split(',').map(Number);
assert(focus.length === 3 && focus.every(Number.isFinite) && focus[2] > 0, '相机范围无效');
fs.mkdirSync(output,{recursive:true});
const env = {...process.env};
const cli = process.env.PCDNAV_CLI
  ? path.resolve(process.env.PCDNAV_CLI)
  : path.resolve(__dirname,'../build/bin/Release/pcdnav_cli.exe');
const keys = Object.keys(env).filter(key => key.toLowerCase() === 'path');
const inherited = keys.map(key => env[key]).filter(Boolean).join(path.delimiter);
keys.forEach(key => delete env[key]);
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
env.PATH = [pcl+'/bin',pcl+'/3rdParty/VTK/bin',pcl+'/3rdParty/Boost/bin',pcl+'/3rdParty/OpenNI2/Redist',inherited].join(path.delimiter);
const stages = backend === 'grid_map' ? ['raw','terrain'] : ['raw','terrain','segmentation','ground','obstacles'];
const actions = [];
for (const stage of stages) {
  actions.push([`view ${stage} 255 3 1280 900`,`${stage}_full`]);
  actions.push([`focus ${focus.join(' ')}`,`${stage}_roi`]);
  actions.push(['reset',null]);
}
actions.push(['drag rotate 75 35','rotate'],['drag pan 50 20','pan'],['wheel -180','zoom']);
const child = spawn(cli,[
  '--pcd',pcd,'--native-output','--ground-backend',backend,'--embedded-view','--export-dir',output,
],{env,windowsHide:true});
let log='',buffer='',ready=false,step=-1,phase='initial',failure,baseline,meta;
const frameHashes = {};
const digest = bytes => createHash('sha256').update(bytes).digest('hex');
const snapshots = () => Object.fromEntries(fs.readdirSync(output)
  .filter(name => /\.(json|raw|bin|pcd|csv)$/.test(name) && name !== 'check.json')
  .map(name => [name,digest(fs.readFileSync(path.join(output,name)))]));
const timer = setTimeout(() => fail(Error('原生完整地图验证超时')),600000);
function fail(error) {failure=error;child.kill();}
function next() {
  if (++step === actions.length) {phase='reject';child.stdin.write('view costmap 255 0 1280 900\n');return;}
  phase='frame';child.stdin.write(actions[step][0]+'\n');
}
child.on('error',fail);
child.stderr.on('data',data => {log+=data;});
child.stdout.setEncoding('utf8');
child.stdout.on('data',data => {
  log+=data;buffer+=data;
  let end;
  while ((end=buffer.indexOf('\n')) >= 0) {
    const line=buffer.slice(0,end).trim();buffer=buffer.slice(end+1);
    try {
      assert(!line.startsWith('@@NAV_READY'),'原生会话错误启用车辆规划');
      if (line==='@@NATIVE_READY') {
        ready=true;meta=JSON.parse(fs.readFileSync(path.join(output,'native_meta.json'),'utf8'));
        assert.equal(meta.mode,'native_output');assert.equal(meta.backend_id,backend);
        const sourceHeader=fs.readFileSync(pcd).subarray(0,4096).toString('latin1');
        const sourceCount=Number(sourceHeader.match(/^POINTS (\d+)/m)?.[1]);
        assert.equal(meta.counts.raw,sourceCount,'原生入口未保留完整PCD点数');
        const mapping=fs.readFileSync(path.join(output,'native_finite_source_indices.bin'));
        assert.equal(mapping.length,meta.counts.finite_input*8);
        let previous=-1n;
        for(let i=0;i<meta.counts.finite_input;i++) {
          const row=mapping.readBigUInt64LE(i*8);
          assert(row>previous && row<BigInt(sourceCount),'有限输入索引映射无序或越界');previous=row;
        }
        if(backend==='grid_map') {
          assert.equal(meta.parameters.cluster_tolerance,.05);assert.equal(meta.parameters.cluster_min_points,4);
          const elevation=fs.readFileSync(path.join(output,'native_grid_elevation.bin'));
          assert.equal(elevation.length,meta.grid_map.geometry.size_x*meta.grid_map.geometry.size_y*4);
          let valid=0;for(let i=0;i<elevation.length;i+=4) if(Number.isFinite(elevation.readFloatLE(i)))valid++;
          assert.equal(valid,meta.counts.model,'高程矩阵有效格与显示模型点不一致');
        } else {
          assert.equal(meta.parameters.class_threshold,.5);assert.equal(meta.parameters.cloth_resolution,1);
          const seen=new Uint8Array(meta.counts.finite_input);
          for(const file of ['native_ground_indices.bin','native_off_ground_indices.bin']) {
            const indices=fs.readFileSync(path.join(output,file));
            for(let i=0;i<indices.length;i+=4) {
              const index=indices.readInt32LE(i);
              assert(index>=0 && index<seen.length && !seen[index],'CSF分类索引重复或越界');seen[index]=1;
            }
          }
          assert(seen.every(value=>value===1),'CSF分类未覆盖全部有限输入');
        }
        assert(!fs.existsSync(path.join(output,'layer_mask.raw')),'原生输出混入车辆代价层');
        baseline=snapshots();
      }
      if (line.startsWith('@@VTK_ERROR')) {
        assert.equal(phase,'reject','合法原生显示命令被拒绝：'+line);
        phase='done';child.stdin.end('close\n');continue;
      }
      if (!line.startsWith('@@VTK_FRAME')) continue;
      assert(ready,'帧在原生结果完成前到达');
      if (phase==='initial') {next();continue;}
      assert.equal(phase,'frame');
      const [command,name]=actions[step];
      if (name) {
        const bytes=fs.readFileSync(path.join(output,'vtk_frame.png'));
        assert.equal(bytes.subarray(1,4).toString(),'PNG');
        assert.equal(bytes.readUInt32BE(16),1280);assert.equal(bytes.readUInt32BE(20),900);
        frameHashes[name]=digest(bytes);fs.writeFileSync(path.join(output,name+'.png'),bytes);
      }
      console.log(backend+': '+command);next();
    } catch(error) {fail(error);return;}
  }
});
child.on('close',code => {
  clearTimeout(timer);fs.writeFileSync(path.join(output,'capture.log'),log);
  try {
    if(failure)throw failure;
    assert.equal(code,0);assert.equal(phase,'done');assert.deepEqual(snapshots(),baseline,'显示操作改写了原生数据');
    assert.notEqual(frameHashes.rotate,frameHashes.pan,'平移未改变图像');
    assert.notEqual(frameHashes.pan,frameHashes.zoom,'缩放未改变图像');
    fs.writeFileSync(path.join(output,'check.json'),JSON.stringify({pcd,backend,focus,stages,
      native_data_unchanged:true,costmap_view_rejected:true,frameHashes,meta},null,2)+'\n');
    const labels={raw:'原始点云',terrain:backend==='grid_map'?'原生高程地图':'原生布料面',
      segmentation:'原生地面/非地面分类',ground:'原生地面点',obstacles:'原生非地面点'};
    fs.writeFileSync(path.join(output,'index.html'),'<!doctype html><meta charset="utf-8">'+
      '<title>'+backend+' 原生结果</title><style>body{background:#151b24;color:#eee;font:16px sans-serif;margin:24px}img{width:100%;max-width:1280px}h2{margin-top:40px}</style>'+
      '<h1>'+backend+' 原生结果</h1><p>完整PCD、固定上游默认参数；未进行项目去噪、二次分类或补全。全图显示可能抽样，局部相机显示该区域完整点；导出数据保持全量。</p>'+
      stages.map(stage=>'<h2>'+labels[stage]+'</h2><p>全图</p><img src="'+stage+'_full.png"><p>同一区域</p><img src="'+stage+'_roi.png">').join(''));
    console.log('原生结果、内嵌交互及同ROI截图通过：'+output);
  } catch(error) {console.error(error);process.exitCode=1;}
});
