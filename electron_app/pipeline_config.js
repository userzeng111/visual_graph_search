'use strict';

// 界面、配置保存、CLI和地图签名共用同一份建图参数定义。
(() => {
  const groups = [
    { id: 'preprocess', title: '1 · 点云前处理', description: '各建图后端共用：范围裁切 → 可选降采样 → 可选去噪。' },
    { id: 'ground', title: '2 · 地面提取', description: '在顶部选择建图算法；这里调整对应的地面提取参数。' },
    { id: 'costmap', title: '3 · 网格与障碍分类', description: '根据局部地面及固定车高分类，同格可保留多种高度层。' },
    { id: 'refinement', title: '4 · 地面审核与补全', description: '独立开关用于对照；关闭审核步骤时，其未定点或缺口保留。' },
  ];
  const fields = [
    { id: 'groundBackend', option: 'groundBackend', flag: '--ground-backend', type: 'select', group: 'ground', label: '代价地图算法', default: 'local', choices: [['local', '自实现局部平面'], ['csf', 'CSF 地面分离'], ['grid_map', 'grid_map 高程']] },
    { id: 'voxel', option: 'voxel', flag: '--voxel', group: 'preprocess', label: '降采样体素', unit: 'm', default: 0, min: 0, step: .05, hint: '0表示关闭，保留原始点。' },
    { id: 'noiseFilterEnabled', option: 'noiseFilterEnabled', falseFlag: '--no-noise', type: 'boolean', group: 'preprocess', label: '孤立点去噪', default: true },
    { id: 'noiseRadius', option: 'noiseRadius', flag: '--noise-radius', group: 'preprocess', label: '去噪邻域半径', unit: 'm', default: .35, min: .001, step: .05, enabledBy: 'noiseFilterEnabled' },
    { id: 'noiseNeighbors', option: 'noiseNeighbors', flag: '--noise-min-neighbors', group: 'preprocess', label: '最少邻居数', default: 3, min: 1, max: 10000000, integer: true, enabledBy: 'noiseFilterEnabled' },
    { id: 'groundVoxel', option: 'groundVoxel', flag: '--ground-voxel', group: 'ground', label: '局部地面块', unit: 'm', default: 6, min: .001, step: .5, backends: ['local'] },
    { id: 'groundLowPercentile', option: 'groundLowPercentile', flag: '--ground-low-percentile', group: 'ground', label: '低位候选分位', unit: '%', default: 30, min: .001, max: 100, step: 1, backends: ['local'] },
    { id: 'groundInlier', option: 'groundInlier', flag: '--ground-inlier', group: 'ground', label: '近地审核 / 拟合容差', unit: 'm', default: .12, min: .001, step: .01, hint: '共用近地审核阈值；自实现还用于平面拟合。' },
    { id: 'groundMinNormalZ', option: 'groundMinNormalZ', flag: '--ground-min-normal-z', group: 'ground', label: '法向一致性 / Z 下限', default: .92, min: .001, max: 1, step: .01, hint: '共用小孔审核限制邻面法向差；自实现还限制地面坡度，越接近1越严格。' },
    { id: 'groundMaxRms', option: 'groundMaxRms', flag: '--ground-max-rms', group: 'ground', label: '拟合 RMS 上限', unit: 'm', default: .08, min: .001, step: .01, backends: ['local'] },
    { id: 'ransacIters', option: 'ransacIters', flag: '--ransac-iters', group: 'ground', label: 'RANSAC 迭代次数', default: 150, min: 1, max: 10000000, integer: true, backends: ['local'] },
    { id: 'minInliers', option: 'minInliers', flag: '--min-inliers', group: 'ground', label: '最少平面内点', default: 6, min: 3, max: 10000000, integer: true, backends: ['local'] },
    { id: 'minInlierRatio', option: 'minInlierRatio', flag: '--min-inlier-ratio', group: 'ground', label: '最小内点比例', default: .5, min: .001, max: 1, step: .05, backends: ['local'] },
    { id: 'minCoverageRatio', option: 'minCoverageRatio', flag: '--min-coverage-ratio', group: 'ground', label: '最小平面覆盖率', default: .2, min: .001, max: 1, step: .05, backends: ['local'] },
    { id: 'groundClusterTolerance', option: 'groundClusterTolerance', flag: '--ground-cluster-tolerance', group: 'ground', label: '地面点簇距离', unit: 'm', default: .4, min: .001, step: .05, backends: ['local'] },
    { id: 'localSurfaceGrowthEnabled', option: 'localSurfaceGrowthEnabled', falseFlag: '--no-local-surface-growth', type: 'boolean', group: 'ground', label: '连续局部面区域生长', default: true, backends: ['local'], hint: '跟随连续坡面；关闭时仅保留粗平面严格种子。' },
    { id: 'gridClusterTolerance', option: 'gridClusterTolerance', flag: '--grid-cluster-tolerance', group: 'ground', label: 'grid_map 点簇距离', unit: 'm', default: .15, min: .001, max: 100, step: .01, backends: ['grid_map'] },
    { id: 'gridMinClusterPoints', option: 'gridMinClusterPoints', flag: '--grid-min-cluster-points', group: 'ground', label: 'grid_map 最少点簇点数', default: 2, min: 1, max: 1000000, integer: true, backends: ['grid_map'] },
    { id: 'csfResolution', option: 'csfResolution', flag: '--csf-resolution', group: 'ground', label: 'CSF 布料分辨率', unit: 'm', default: .5, min: .001, max: 100, step: .1, backends: ['csf'] },
    { id: 'csfThreshold', option: 'csfThreshold', flag: '--csf-threshold', group: 'ground', label: 'CSF 地面阈值', unit: 'm', default: .12, min: .001, max: 100, step: .01, backends: ['csf'] },
    { id: 'csfRigidness', option: 'csfRigidness', flag: '--csf-rigidness', group: 'ground', label: 'CSF 布料刚度', default: 2, min: 1, max: 3, integer: true, backends: ['csf'] },
    { id: 'csfIterations', option: 'csfIterations', flag: '--csf-iterations', group: 'ground', label: 'CSF 迭代次数', default: 500, min: 1, max: 100000, integer: true, backends: ['csf'] },
    { id: 'csfSlopeSmoothing', option: 'csfSlopeSmoothing', falseFlag: '--csf-no-slope-smoothing', type: 'boolean', group: 'ground', label: 'CSF 坡面后处理', default: true, backends: ['csf'] },
    { id: 'res', option: 'resolution', flag: '--resolution', group: 'costmap', label: '代价栅格分辨率', unit: 'm', default: .2, min: .001, step: .05 },
    { id: 'groundClassify', option: 'groundClassify', flag: '--ground-classify', group: 'costmap', label: '近地分类容差', unit: 'm', default: .06, min: .001, step: .01, hint: '不得大于近地审核 / 拟合容差。' },
    { id: 'supportRadius', option: 'supportRadius', flag: '--support-radius', group: 'costmap', label: '地面支撑半径', unit: 'm', default: .35, min: 0, step: .05 },
    { id: 'obstacleGroundRadius', option: 'obstacleGroundRadius', flag: '--obstacle-ground-radius', group: 'costmap', label: '障碍地面参考半径', unit: 'm', default: 3, min: .001, step: .1, hint: '仅用于障碍相对高度，不填充可通行地面。' },
    { id: 'minPointsPerCell', option: 'minPointsPerCell', flag: '--min-points', group: 'costmap', label: '每格每类最少点数', default: 1, min: 1, max: 65535, integer: true, hint: '分别作用于低障、车体和高空类别；提高会减少稀疏实体类别。' },
    { id: 'terrainLimits', option: 'terrainLimits', trueFlag: '--terrain-limits', type: 'boolean', group: 'costmap', label: '地形落差限制', default: false },
    { id: 'maxStep', option: 'maxStep', flag: '--max-step', group: 'costmap', label: '局部落差阈值', unit: 'm', default: .2, min: 0, step: .01, hint: '也参与地面连续性与近地审核，关闭地形限制后仍有作用。' },
    { id: 'inflate', option: 'inflate', trueFlag: '--inflate', type: 'boolean', group: 'costmap', label: '障碍膨胀', default: false, hint: '默认关闭；开启时使用车辆尺寸及安全余量。' },
    { id: 'groundNormalizationEnabled', option: 'groundNormalizationEnabled', falseFlag: '--no-ground-normalization', type: 'boolean', group: 'refinement', label: '零散近地点归一', default: true, hint: '保留已审核的小分量与同层地面约束。' },
    { id: 'groundGhostRemovalEnabled', option: 'groundGhostRemovalEnabled', falseFlag: '--no-ground-ghost-removal', type: 'boolean', group: 'refinement', label: '疑似残影点移除', default: true, hint: '仅处理满足原有邻域与高度证据的小分量。' },
    { id: 'groundCompletion', option: 'groundCompletion', falseFlag: '--no-ground-completion', type: 'boolean', group: 'refinement', label: '真实点回收与封闭小孔补全', default: true, hint: '保留最多9格、跨度不超过1m及同层包围审核；与画面的补全标记开关不同。' },
  ].map(field => Object.freeze({ type: 'number', persistent: true, affectsMap: true, ...field }));

  function valid(field, value) {
    if (field.type === 'boolean') return typeof value === 'boolean';
    if (field.type === 'select') return field.choices.some(([choice]) => choice === value);
    if (!['string', 'number'].includes(typeof value) || String(value).trim() === '' || String(value).length > 128) return false;
    const number = Number(value);
    return Number.isFinite(number) && number >= (field.min ?? -Infinity) &&
      number <= (field.max ?? Infinity) && (!field.integer || Number.isInteger(number));
  }

  function normalize(options = {}) {
    const result = {};
    for (const field of fields) {
      const supplied = options[field.option];
      const value = supplied === undefined || supplied === '' ? field.default : supplied;
      if (!valid(field, value)) throw new Error(`${field.label}超出允许范围或格式无效`);
      result[field.option] = field.type === 'number' ? Number(value) : value;
    }
    if (result.groundClassify > result.groundInlier) throw new Error('近地分类容差不得大于近地审核 / 拟合容差');
    return result;
  }

  function toOptions({ values = {}, checks = {} } = {}) {
    return normalize(Object.fromEntries(fields.map(field => [field.option,
      field.type === 'boolean' ? checks[field.id] : values[field.id]])));
  }

  function cliArguments(options = {}) {
    const values = normalize(options);
    const args = [];
    for (const field of fields) {
      const value = values[field.option];
      if (field.backends && !field.backends.includes(values.groundBackend)) continue;
      if (field.type === 'boolean') {
        const flag = value ? field.trueFlag : field.falseFlag;
        if (flag) args.push(flag);
      } else args.push(field.flag, String(value));
    }
    return args;
  }

  const config = Object.freeze({ groups: Object.freeze(groups), fields: Object.freeze(fields),
    valueIds: Object.freeze(fields.filter(field => field.type !== 'boolean').map(field => field.id)),
    checkIds: Object.freeze(fields.filter(field => field.type === 'boolean').map(field => field.id)),
    validateField: valid, normalize, toOptions, cliArguments,
  });
  if (typeof module !== 'undefined' && module.exports) module.exports = config;
  else globalThis.PcdNavPipeline = config;
})();
