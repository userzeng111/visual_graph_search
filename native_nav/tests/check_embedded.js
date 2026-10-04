// 用真实地图检查内嵌 VTK：同一进程接收交互命令，不修改计算图层。
const { spawn } = require('node:child_process');
const fs = require('node:fs');
const path = require('node:path');
const assert = require('node:assert/strict');
const { createHash } = require('node:crypto');
const [pcd, outputDir] = process.argv.slice(2);
if (!pcd || !outputDir) throw new Error('参数：node check_embedded.js 真实地图.pcd 输出目录 [--full] [--no-ground-completion] [--focus x,y,高度]');
const focusIndex = process.argv.indexOf('--focus');
const focusParts = focusIndex < 0 ? null : String(process.argv[focusIndex + 1] || '').split(',').map(v => v.trim());
const focus = focusParts?.map(Number);
if (focus && (focusParts.some(v => !v) || focus.length !== 3 || !focus.every(Number.isFinite) ||
    Math.abs(focus[0]) > 1e6 || Math.abs(focus[1]) > 1e6 || focus[2] < .001 || focus[2] > 1e6)) {
  throw new Error('--focus 应为有限 X,Y,正视野高度');
}
const output = path.resolve(outputDir);
const root = path.resolve(__dirname, '..');
const cli = process.env.PCDNAV_CLI
  ? path.resolve(process.env.PCDNAV_CLI)
  : path.join(root, 'build/bin/Release/pcdnav_cli.exe');
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const env = { ...process.env };
const pathKeys = Object.keys(env).filter(key => key.toLowerCase() === 'path');
const inherited = pathKeys.map(key => env[key]).filter(Boolean).join(path.delimiter);
pathKeys.forEach(key => delete env[key]);
env.PATH = [pcl+'/bin',pcl+'/3rdParty/VTK/bin',pcl+'/3rdParty/Boost/bin',
  pcl+'/3rdParty/OpenNI2/Redist',inherited].join(path.delimiter);
const child = spawn(cli, [
  '--pcd',path.resolve(pcd),...(process.argv.includes('--full') ? [] : ['--roi','70.59,104.61,94.59,128.61']),
  '--costmap-only','--embedded-view','--export-dir',output,
  ...(process.argv.includes('--no-ground-completion') ? ['--no-ground-completion'] : []),
], { env, windowsHide: true });
let log = '', pending = '', step = 0, ready = false, expected = null, baseline;
const commands = ['view costmap 255 27 960 640','drag rotate 75 35','drag pan 50 20',
  'wheel -200','view top 255 27 960 640','view top 239 27 960 640',
  'view top 0 0 960 640','view segmentation 255 27 960 640','reset',
  'view filtered 255 0 960 640','view rejected 255 0 960 640',
  'view top 255 0 960 640','view top 253 0 960 640',
  'view costmap 2 0 960 640','view costmap 8 0 960 640','view costmap 128 0 960 640',
  'view costmap 32 0 960 640','view top 128 0 960 640','view top 32 0 960 640',
  'view patches 255 0 960 640','view patches 255 4 960 640',
  'view ground_completion 255 0 960 640'];
const roiFrames = new Map();
const roiViewFrames = [];
const roiStats = new Map();
let focusResetFrame, focusInteractionFrame, expectedRawPoints;
if (focus) {
  // 本验证覆盖当前真实地图的 binary float32 XYZ；数量直接来自完整PCD，不用导出的抽样点云。
  const bytes = fs.readFileSync(path.resolve(pcd));
  const header = bytes.subarray(0, 4096).toString('latin1').match(/^[\s\S]*?^DATA binary\r?\n/m)?.[0];
  assert(header, '局部点数核验要求 binary PCD');
  const values = key => header.match(new RegExp(`^${key} (.+)$`, 'm'))?.[1].trim().split(/\s+/);
  const fields = values('FIELDS'), sizes = values('SIZE').map(Number), counts = values('COUNT').map(Number), types = values('TYPE');
  assert.deepEqual(fields.slice(0,3), ['x','y','z'], '局部点数核验要求PCD前三字段为XYZ');
  assert.deepEqual(sizes.slice(0,3), [4,4,4]); assert.deepEqual(counts.slice(0,3), [1,1,1]);
  assert.deepEqual(types.slice(0,3), ['F','F','F']);
  const stride = sizes.reduce((sum, size, i) => sum + size * counts[i], 0);
  const pointCount = Number(values('POINTS')[0]);
  assert.equal(bytes.length - header.length, pointCount * stride, 'PCD数据长度不符');
  const halfWidth = focus[2] * .5 * 960 / 640, halfHeight = focus[2] * .5;
  expectedRawPoints = 0;
  for (let i = 0; i < pointCount; i++) {
    const offset = header.length + i * stride;
    const x = bytes.readFloatLE(offset), y = bytes.readFloatLE(offset + 4), z = bytes.readFloatLE(offset + 8);
    if (![x,y,z].every(Number.isFinite)) continue;
    if (!process.argv.includes('--full') && (x < 70.59 || x > 94.59 || y < 104.61 || y > 128.61)) continue;
    if (x >= focus[0]-halfWidth && x <= focus[0]+halfWidth && y >= focus[1]-halfHeight && y <= focus[1]+halfHeight) expectedRawPoints++;
  }
  const focusCommand = `focus ${focus.join(' ')}`;
  commands.push(focusCommand); roiFrames.set(commands.length, 'roi_00_focus.png');
  ['raw','filtered','patches','segmentation','ground_completion','top'].forEach((stage, index) => {
    commands.push(`view ${stage} 255 ${stage === 'segmentation' ? 3 : stage === 'patches' ? 4 : 0} 960 640`);
    roiViewFrames.push(commands.length);
    // 切阶段必须保留聚焦；再次focus应保持同一帧，不裁切输入点云或重建地图。
    commands.push(focusCommand);
    roiFrames.set(commands.length, `roi_${String(index + 1).padStart(2,'0')}_${stage}.png`);
  });
  commands.push('reset'); focusResetFrame = commands.length;
  commands.push(focusCommand); focusInteractionFrame = commands.length;
  commands.push('drag pan 50 20','drag rotate 75 35','wheel -200','reset');
}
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
      const stats = line.match(/^\[VTK ROI\] (.+)：窗口内显示点云 (\d+)，地面 (\d+)，剔除\/非地面 (\d+)$/);
      if (stats) roiStats.set(step, { stage: stats[1], cloud: Number(stats[2]), ground: Number(stats[3]), rejected: Number(stats[4]) });
      if (!line.startsWith('@@VTK_FRAME')) continue;
      assert(ready, '首帧早于数据就绪');
      const frame=path.join(output,'vtk_frame.png');
      const bytes=fs.readFileSync(frame);
      assert.equal(bytes.subarray(1,4).toString(),'PNG','输出不是PNG');
      assert.equal(bytes[25],2,'内嵌帧必须是RGB，避免透明通道隐藏地图');
      frames.push(hash(frame));
      fs.copyFileSync(frame,path.join(output,`frame_${String(step).padStart(2,'0')}.png`));
      if (roiFrames.has(step)) fs.copyFileSync(frame,path.join(output,roiFrames.get(step)));
      if (step < commands.length) child.stdin.write(commands[step++]+'\n');
      else { expected=0; child.stdin.end('close\n'); }
    } catch(error) { console.error(error); expected=1; child.kill(); }
  }
});
child.on('close', code => {
  clearTimeout(timer);
  if (fs.existsSync(output)) fs.writeFileSync(path.join(output,'embedded.log'),log);
  try {
    assert.equal(expected,0,'未走完全部内嵌命令'); assert.equal(code,0);
    assert.equal(frames.length,commands.length+1);
    for(const [a,b] of [[1,2],[2,3],[3,4],[6,7],[10,11],[12,13],[14,15],[16,17],[18,19],[20,21],[21,22]])
      assert.notEqual(frames[a],frames[b],`交互或图层切换未改变帧：${a}/${b}`);
    if (focus) {
      for (const frame of roiViewFrames) {
        assert(roiStats.has(frame), '切阶段丢失局部显示窗口');
        assert.equal(frames[frame], frames[frame + 1], '切阶段未保留聚焦相机或重复focus改变了画面');
      }
      const raw = roiStats.get(roiViewFrames[0]), filtered = roiStats.get(roiViewFrames[1]);
      const segmentation = roiStats.get(roiViewFrames[3]);
      assert.equal(raw.cloud, Math.ceil(expectedRawPoints / Math.max(1, Math.ceil(expectedRawPoints / 220000))), '局部原始点显示仍被全图抽样漏掉');
      if (expectedRawPoints <= 220000) {
        assert.equal(filtered.cloud + filtered.rejected, expectedRawPoints, '去噪阶段未完整显示局部点');
        assert.equal(segmentation.ground + segmentation.rejected, filtered.cloud, '分离阶段未完整显示局部保留点');
      }
      assert.equal(frames[focusResetFrame], frames[12], '聚焦后reset未恢复全图俯视');
      assert(!roiStats.has(focusResetFrame), 'reset未清除局部显示窗口');
      for (let i = focusInteractionFrame; i < focusInteractionFrame + 3; i++)
        assert.notEqual(frames[i], frames[i + 1], '聚焦后平移/旋转/缩放无效');
      assert.equal(frames.at(-1), frames[12], '聚焦交互后reset未恢复全图');
      fs.writeFileSync(path.join(output,'roi_display_check.json'), JSON.stringify({focus,original_pcd_points:expectedRawPoints,raw,filtered,segmentation,stage_focus_preserved:true,reset_and_interaction_passed:true}, null, 2));
    }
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
