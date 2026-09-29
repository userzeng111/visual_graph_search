// 真实离线地图端到端验证：构建、车辆规划、路径高程与地图导出；默认自动选点。
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { spawnSync } = require('node:child_process');
const [pcd, destination, backend = 'local', ...backendArgs] = process.argv.slice(2);
if (!pcd || !destination || !['local','grid_map','csf'].includes(backend)) {
  throw new Error('参数：node check_navigation.js 真实地图.pcd 输出目录 [local|grid_map|csf] [后端CLI参数...]');
}
const output = path.resolve(destination);
const pcl = process.env.PCDNAV_PCL_ROOT || 'D:/DevTools/PCL 1.12.1';
const env = { ...process.env };
const pathKeys = Object.keys(env).filter(key => key.toLowerCase() === 'path');
const inherited = pathKeys.map(key => env[key]).filter(Boolean).join(path.delimiter);
pathKeys.forEach(key => delete env[key]);
env.PATH = [pcl+'/bin',pcl+'/3rdParty/VTK/bin',pcl+'/3rdParty/Boost/bin',
  pcl+'/3rdParty/OpenNI2/Redist',inherited].join(path.delimiter);
const run = spawnSync(path.resolve(__dirname, '../build/bin/Release/pcdnav_cli.exe'), [
  '--pcd', path.resolve(pcd), '--ground-backend', backend, ...backendArgs,
  ...(backendArgs.includes('--start') || backendArgs.includes('--goal') ? [] : ['--auto-goals']),
  '--export-dir', output,
  '--save-png', path.join(output, 'costmap.png'),
], {
  env, encoding: 'utf8', windowsHide: true, timeout: 300000,
});
if (run.error) throw run.error;
fs.mkdirSync(output,{recursive:true});
fs.writeFileSync(path.join(output,'navigation.log'),run.stdout+'\n'+run.stderr);
assert.equal(run.status, 0, `真实地图导航失败：${run.stdout}\n${run.stderr}`);
const result = JSON.parse(fs.readFileSync(path.join(output, 'path.json')));
const meta = JSON.parse(fs.readFileSync(path.join(output, 'meta.json')));
assert.equal(meta.backend_id,backend,'实际后端与请求不符');
assert(result.success && !result.fallback, '必须生成车辆曲率路径，不能用参考路径代替');
assert.equal(typeof result.low_obstacle_used, 'boolean', '缺少路线实际低障通行状态');
assert.equal(typeof result.low_obstacle_relaxed, 'boolean', '缺少低障条件规划阶段状态');
assert.equal(typeof result.preference_message, 'string', '缺少优先避让阶段说明');
assert(result.points.length >= 2 && meta.path_length > 0, '路径为空');
assert.equal(meta.path_count, result.points.length, '路径统计不一致');
for (const point of result.points) {
  assert(['x', 'y', 'z', 'yaw'].every(key => Number.isFinite(point[key])), '路径包含无效位姿');
  const fx = (point.x - meta.origin_x) / meta.resolution;
  const fy = (point.y - meta.origin_y) / meta.resolution;
  // 导出保留十位有效数字；格边界允许在量化误差范围内检查两侧格。
  const cells = value => Math.abs(value - Math.round(value)) < 1e-6
    ? [Math.round(value) - 1, Math.round(value)] : [Math.floor(value)];
  assert(cells(fy).some(row => cells(fx).some(col => row >= 0 && col >= 0 &&
    row < meta.rows && col < meta.cols && meta.ground_z[row * meta.cols + col] !== null &&
    Math.abs(point.z - meta.ground_z[row * meta.cols + col]) < 1e-6)), '路径高度未贴合局部地面');
}
assert.equal(meta.voxel_size, 0, '默认不得启用降采样');
assert.equal(meta.inflation_enabled, false, '默认不得启用膨胀');
assert.equal(fs.readFileSync(path.join(output, 'costmap.png')).subarray(1, 4).toString(), 'PNG', '导出图片不是PNG');
const summary = { backend, parameters: meta.backend_parameters, success: true, fallback: result.fallback, points: result.points.length,
  length: meta.path_length, message: result.message,
  low_obstacle_used: result.low_obstacle_used, low_obstacle_relaxed: result.low_obstacle_relaxed,
  preference_message: result.preference_message };
fs.writeFileSync(path.join(output, 'navigation_check.json'), JSON.stringify(summary, null, 2));
console.log('真实地图车辆导航验证通过：' + JSON.stringify(summary));
