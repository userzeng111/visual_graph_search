// 用真实地图检查内嵌 VTK：同一进程接收交互命令，不修改计算图层。
const { spawn } = require('node:child_process');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const { createHash } = require('node:crypto');
const [pcd, outputDir] = process.argv.slice(2);
if (!pcd || !outputDir) throw new Error('参数：node check_embedded.js 真实地图.pcd 输出目录');
const output = path.resolve(outputDir);
const root = path.resolve(__dirname, '..');
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const env = { ...process.env, PATH: [pcl+'/bin',pcl+'/3rdParty/VTK/bin',pcl+'/3rdParty/Boost/bin',process.env.PATH].join(path.delimiter) };
const child = spawn(path.join(root,'build/bin/Release/pcdnav_cli.exe'), [
  '--pcd',path.resolve(pcd),...(process.argv.includes('--full') ? [] : ['--roi','70.59,104.61,94.59,128.61']),
  '--costmap-only','--embedded-view','--export-dir',output,
], { env, windowsHide: true });
let log = '', pending = '', step = 0, ready = false, expected = null, baseline;
const commands = ['view costmap 255 27 960 640','drag rotate 75 35','drag pan 50 20',
  'wheel -200','view top 255 27 960 640','view top 239 27 960 640',
  'view top 0 0 960 640','view segmentation 255 27 960 640','reset',
  'view filtered 255 0 960 640','view rejected 255 0 960 640',
  'view top 255 0 960 640','view top 253 0 960 640',
  'view costmap 2 0 960 640','view costmap 8 0 960 640','view costmap 128 0 960 640',
  'view costmap 32 0 960 640','view top 128 0 960 640','view top 32 0 960 640',
  'view patches 255 0 960 640','view patches 255 4 960 640'];
const frames = [];
const hash = file => createHash('sha256').update(fs.readFileSync(file)).digest('hex');
const timer = setTimeout(() => { child.kill(); console.error(log); process.exitCode=1; }, 120000);
child.stderr.on('data', chunk => { log += chunk; });
child.on('error', error => { clearTimeout(timer); console.error(error); process.exitCode=1; });
child.stdout.setEncoding('utf8');
child.stdout.on('data', chunk => {
  log += chunk; pending += chunk;
  let end;
  while ((end=pending.indexOf('\n')) >= 0) {
    const line=pending.slice(0,end).trim(); pending=pending.slice(end+1);
    try {
      if (line === '@@VTK_READY') { ready=true; baseline=hash(path.join(output,'region.raw')); }
      if (line.startsWith('@@VTK_ERROR')) throw new Error(line);
      if (!line.startsWith('@@VTK_FRAME')) continue;
      assert(ready, '首帧早于数据就绪');
      const frame=path.join(output,'vtk_frame.png');
      const bytes=fs.readFileSync(frame);
      assert.equal(bytes.subarray(1,4).toString(),'PNG','输出不是PNG');
      assert.equal(bytes[25],2,'内嵌帧必须是RGB，避免透明通道隐藏地图');
      frames.push(hash(frame));
      fs.copyFileSync(frame,path.join(output,`frame_${String(step).padStart(2,'0')}.png`));
      if (step < commands.length) child.stdin.write(commands[step++]+'\n');
      else { expected=0; child.stdin.end('close\n'); }
    } catch(error) { console.error(error); expected=1; child.kill(); }
  }
});
child.on('close', code => {
  clearTimeout(timer);
  try {
    assert.equal(expected,0,'未走完全部内嵌命令'); assert.equal(code,0);
    assert.equal(frames.length,commands.length+1);
    for(const [a,b] of [[1,2],[2,3],[3,4],[6,7],[10,11],[12,13],[14,15],[16,17],[18,19],[20,21]])
      assert.notEqual(frames[a],frames[b],`交互或图层切换未改变帧：${a}/${b}`);
    const inflation = fs.readFileSync(path.join(output,'inflated.raw'));
    assert(inflation.every(value => value === 0),'默认建图不得计算膨胀');
    assert(fs.readFileSync(path.join(output,'region.raw')).equals(fs.readFileSync(path.join(output,'base_region.raw'))),'无膨胀时基础类别必须与最终类别一致');
    const layers = fs.readFileSync(path.join(output,'layer_mask.raw'));
    const occupied = fs.readFileSync(path.join(output,'occupied.raw'));
    const pending = fs.readFileSync(path.join(output,'unclassified.raw'));
    assert.equal(occupied.length,layers.length,'占据层长度不一致');
    assert(pending.some(Boolean),'真实地图应覆盖高度待定实体');
    assert(layers.every((value,i) => !pending[i] || (occupied[i] && (value & 128))), '高度待定实体必须计入占据并保留独立显示层');
    assert(layers.every((value,i) => !occupied[i] || !(value & 32)), '已占据实体不得混入未确定空间层');
    assert(layers.some(value => (value & 2) && (value & 8)), '真实区域必须验证同格致命和高空共存');
    assert(layers.every(value => !(value & 64)), '默认不得启用地形超限判定');
    assert.equal(JSON.parse(fs.readFileSync(path.join(output,'meta.json'))).voxel_size, 0, '默认必须关闭降采样');
    assert.equal(hash(path.join(output,'region.raw')),baseline,'显示操作污染计算数据');
    console.log('真实地图内嵌交互、多高度层共存、默认关闭降采样/膨胀/地形超限及去噪阶段通过');
  } catch(error) { console.error(error); console.error(log); process.exitCode=1; }
});
