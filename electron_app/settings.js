'use strict';

const fs = require('fs');
const path = require('path');
const pipeline = require('./pipeline_config');

const record = value => value !== null && typeof value === 'object' && !Array.isArray(value);
const numeric = value => typeof value === 'string' && value.length <= 128 &&
  value.trim() !== '' && Number.isFinite(Number(value));
const positive = value => numeric(value) && Number(value) > 0;
const nonnegative = value => numeric(value) && Number(value) >= 0;
const boolean = value => typeof value === 'boolean';
const stages = ['raw', 'voxel', 'filtered', 'rejected', 'patches', 'terrain', 'segmentation',
  'relative', 'ground', 'obstacles', 'ground_completion', 'costmap', 'top',
  'post_noise', 'post_noise_rejected', 'normalized_ground', 'removed_ghost'];
const values = {
  veh: ['车辆尺寸与顶部余量', value => typeof value === 'string' && value.length <= 128 &&
    value.split(',').length === 4 && value.split(',').every((part, i) =>
      (i === 3 ? nonnegative(part) : positive(part) && Number(part) >= .001) && Number(part) <= 100)],
  radius: ['最小转弯半径', value => positive(value) && Number(value) >= .001 && Number(value) <= 1000],
  margin: ['安全余量', value => nonnegative(value) && Number(value) <= 10],
  planner: ['规划器', value => ['hybrid', 'grid'].includes(value)],
  stageSel: ['VTK阶段', value => stages.includes(value)],
  vtkPointSize: ['VTK点大小', value => numeric(value) && Number.isInteger(Number(value)) && Number(value) >= 1 && Number(value) <= 20],
};
for (const field of pipeline.fields) {
  if (field.persistent && field.type !== 'boolean') {
    values[field.id] = [field.label, value => pipeline.validateField(field, value)];
  }
}
const groups = { values,
  checks: { reverse: ['允许倒车', boolean], smooth: ['路径平滑', boolean], showCompletion: ['补全标记', boolean],
    ...Object.fromEntries(pipeline.fields.filter(field => field.persistent && field.type === 'boolean')
      .map(field => [field.id, [field.label, boolean]])) },
  details: { ...Object.fromEntries(pipeline.groups.filter(group => group.collapsible !== false)
    .map(group => [`pipeline-stage-${group.id}`, [group.title, boolean]])),
    vehicleSettings: ['车辆参数栏', boolean], inspectSettings: ['车高检查栏', boolean], logPanel: ['日志栏', boolean],
    vtkSettings: ['VTK阶段与显示设置栏', boolean] },
};

function sanitizeSettings(input, previous = {}) {
  if (!record(input)) throw new Error('配置必须是对象');
  const settings = { values: {}, checks: {}, details: {} };
  const invalid = [];
  const copy = (source, report) => {
    if (!record(source)) return;
    for (const [group, rules] of Object.entries(groups)) {
      if (source[group] !== undefined && !record(source[group])) {
        if (report) invalid.push(group === 'values' ? '参数' : group === 'checks' ? '勾选项' : '折叠栏');
        continue;
      }
      for (const [key, [label, valid]] of Object.entries(rules)) {
        if (!Object.hasOwn(source[group] || {}, key)) continue;
        const value = source[group][key];
        if (valid(value)) settings[group][key] = typeof value === 'string' ? value.trim() : value;
        else if (report) invalid.push(label);
      }
    }
    for (const [key, label, valid] of [
      ['regionMask', '分类图层', value => Number.isInteger(value) && value >= 0 && value <= 255],
      ['overlayMask', '叠加图层', value => Number.isInteger(value) && value >= 0 && value <= 63],
      ['panel', '当前页面', value => ['nav', 'dbg'].includes(value)],
    ]) {
      if (!Object.hasOwn(source, key)) continue;
      if (valid(source[key])) settings[key] = source[key];
      else if (report) invalid.push(label);
    }
  };
  copy(previous, false);
  copy(input, true);
  return { settings, warning: invalid.length
    ? `以下配置无效，已保留上次有效值或默认值：${invalid.join('、')}` : '' };
}

function readSettings(file) {
  let text;
  let tooLarge = false;
  try {
    tooLarge = fs.statSync(file).size > 65536;
    if (!tooLarge) text = fs.readFileSync(file, 'utf8');
  } catch (error) {
    if (error.code === 'ENOENT') return { settings: {}, warning: '' };
    throw new Error(`配置读取失败（${error.code || '读取错误'}），请检查配置目录权限`);
  }
  try {
    if (tooLarge) throw new Error('配置文件过大');
    const data = JSON.parse(text.replace(/^\uFEFF/, ''));
    if (!record(data) || data.version !== 1 || !record(data.settings)) throw new Error('配置格式或版本无效');
    return sanitizeSettings(data.settings);
  } catch (error) {
    // 保留原文件副本，后续正常保存不会抹掉损坏配置的排查证据。
    const backup = `${file}.invalid-${Date.now()}-${process.pid}`;
    let warning = '配置读取失败，已使用默认设置';
    try {
      fs.copyFileSync(file, backup, fs.constants.COPYFILE_EXCL);
      warning += `；原文件已备份到 ${backup}`;
    } catch (_) { throw new Error('配置损坏且备份失败，原文件保持原样；请检查配置目录权限'); }
    return { settings: {}, warning };
  }
}

function writeSettings(file, input, previous = {}) {
  const result = sanitizeSettings(input, previous);
  const temporary = `${file}.${process.pid}.tmp`;
  let descriptor;
  try {
    fs.mkdirSync(path.dirname(file), { recursive: true });
    // ponytail: 多进程并存时最后一次完整保存生效；需要合并窗口修改时再处理冲突。
    descriptor = fs.openSync(temporary, 'w');
    fs.writeFileSync(descriptor, JSON.stringify({ version: 1, settings: result.settings }, null, 2) + '\n', 'utf8');
    fs.fsyncSync(descriptor);
    fs.closeSync(descriptor); descriptor = undefined;
    fs.renameSync(temporary, file);
    return result;
  } catch (error) {
    throw new Error(`配置保存失败（${error.code || '写入错误'}），请检查配置目录权限和磁盘空间`);
  } finally {
    if (descriptor !== undefined) fs.closeSync(descriptor);
    try { fs.unlinkSync(temporary); } catch (_) { /* 写入成功后临时文件已被替换；失败时尽力清理。 */ }
  }
}

module.exports = { readSettings, writeSettings, sanitizeSettings };
