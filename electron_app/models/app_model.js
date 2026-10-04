(() => {
  const api = globalThis.PcdNavMVC || (globalThis.PcdNavMVC = {});
  const pipeline = globalThis.PcdNavPipeline;
  if (!pipeline) throw new Error('缺少共享建图参数定义');
  const settingValueIds = ['veh', 'radius', 'margin', 'planner', 'stageSel', 'vtkPointSize',
    ...pipeline.fields.filter(field => field.persistent && field.type !== 'boolean').map(field => field.id)];
  const settingCheckIds = ['reverse', 'smooth', 'showCompletion',
    ...pipeline.fields.filter(field => field.persistent && field.type === 'boolean').map(field => field.id)];
  const settingDetailIds = [...pipeline.groups.filter(group => group.collapsible !== false)
    .map(group => `pipeline-stage-${group.id}`), 'vehicleSettings', 'inspectSettings', 'logPanel', 'vtkSettings'];

  const createModel = () => {
    const state = {
      navView: null, stages: null, nativeView: null, T: null, running: false,
      vtkBusy: false, vtkScheduled: false, vtkNeedView: false, vtkDirect: null,
      vtkDrag: null, vtkWheel: 0, vtkFrameSequence: -1, vtkFrameGeneration: -1,
      vtkRequestEpoch: 0, vtkPointer: null, navCamera: null, navPointer: null,
      navSuppressClick: false, waypointChecks: [], checkRoles: [], checkSequence: 0,
      mapNeedsRebuild: false, routeCurrent: true, vtkVehicleCurrent: true,
      establishedInspect: '', precheckMessage: '', settingsPanel: 'nav',
      settingsReady: false, waypoints: { start: '', goal: '', via: '', inspect: '' },
      pcd: '', form: { values: {}, checks: {}, regionMask: 255, overlayMask: 27, panel: 'nav', details: {} },
    };

    return {
      state,
      resetForPcd(pcd) {
        Object.assign(state, {
          navView: null, stages: null, nativeView: null, T: null,
          navCamera: null, navPointer: null, navSuppressClick: false,
          waypointChecks: [], checkRoles: [], mapNeedsRebuild: false,
          routeCurrent: true, vtkVehicleCurrent: true, establishedInspect: '',
          precheckMessage: '', pcd,
          waypoints: { start: '', goal: '', via: '', inspect: '' },
        });
        state.checkSequence += 1;
        state.vtkRequestEpoch += 1;
      },
      setWaypoints(waypoints) {
        state.waypoints = { ...state.waypoints, ...waypoints };
      },
      setFormSnapshot(snapshot) {
        state.form = {
          values: { ...(snapshot.values || {}) }, checks: { ...(snapshot.checks || {}) },
          regionMask: snapshot.regionMask, overlayMask: snapshot.overlayMask,
          panel: snapshot.panel, details: { ...(snapshot.details || {}) },
        };
      },
      settingsSnapshot() {
        const values = Object.fromEntries(settingValueIds
          .filter(id => typeof state.form.values[id] === 'string')
          .map(id => [id, state.form.values[id]]));
        const checks = Object.fromEntries(settingCheckIds
          .filter(id => typeof state.form.checks[id] === 'boolean')
          .map(id => [id, state.form.checks[id]]));
        const details = Object.fromEntries(settingDetailIds
          .filter(id => typeof state.form.details[id] === 'boolean')
          .map(id => [id, state.form.details[id]]));
        return {
          values, checks, regionMask: state.form.regionMask, overlayMask: state.form.overlayMask,
          panel: state.form.panel, details,
        };
      },
      pipelineOptions(useAuto = false, costmapOnly = false) {
        const { values: v, checks: c } = state.form;
        const point = state.waypoints;
        const configured = pipeline.toOptions(state.form);
        return {
          ...configured, pcd: state.pcd, embeddedView: true, roi: v.roi?.trim() || undefined,
          costmapOnly, autoGoals: useAuto, vehicle: v.veh,
          radius: v.radius, margin: v.margin, planner: v.planner,
          allowReverse: !!c.reverse, noSmooth: !c.smooth,
          via: point.via.split(/\n/).map(value => value.trim()).filter(Boolean),
          inspect: point.inspect.trim() || undefined,
          start: useAuto ? undefined : point.start.trim() || undefined,
          goal: useAuto ? undefined : point.goal.trim() || undefined,
        };
      },
      invalidateChecks() {
        state.checkSequence += 1;
        state.waypointChecks = [];
        state.checkRoles = [];
        state.precheckMessage = '';
        return state.checkSequence;
      },
      setChecks(checks, roles) {
        state.waypointChecks = checks;
        state.checkRoles = roles;
        state.precheckMessage = checks.some(check => check.low_obstacle_required)
          ? '部分预检候选涉及低障：规划会先完整避开低障，只有避让路线无法完成且整车净空、足迹通过时才条件通行。'
          : checks.some(check => !check.valid)
            ? '部分路径点无法放置整车，请查看下方预检与红色足迹。'
            : '已找到各点可用位姿；全程可达性仍需点击“开始路径规划”验证。';
      },
      clearRoute(inspect) {
        state.routeCurrent = false;
        state.vtkVehicleCurrent = state.vtkVehicleCurrent &&
          !!state.establishedInspect && state.establishedInspect === inspect;
        if (state.navView) {
          state.navView.path = [];
          state.navView.meta.path_count = 0;
          state.navView.meta.path_length = 0;
          state.navView.result = null;
        }
      },
      markMapParametersChanged(hasMap) {
        state.vtkVehicleCurrent = false;
        state.mapNeedsRebuild = !!hasMap;
        this.clearRoute(state.waypoints.inspect.trim());
      },
      markVehicleParametersChanged(height, headroom) {
        state.vtkVehicleCurrent = false;
        if (state.navView && (height !== state.navView.meta.vehicle_height ||
            headroom !== state.navView.meta.headroom)) state.mapNeedsRebuild = true;
        this.clearRoute(state.waypoints.inspect.trim());
      },
      beginTask() {
        state.running = true;
        state.establishedInspect = '';
        state.vtkVehicleCurrent = false;
        state.navPointer = null;
        this.invalidateChecks();
        this.clearRoute(state.waypoints.inspect.trim());
      },
      endTask() { state.running = false; },
      setCostmapResult(payload, stages, inspect) {
        state.navView = payload;
        state.nativeView = null;
        state.stages = stages;
        state.mapNeedsRebuild = false;
        state.routeCurrent = true;
        state.establishedInspect = inspect || '';
        state.vtkVehicleCurrent = true;
      },
      setPlanResult(result, inspect) {
        if (!state.navView || !result || typeof result !== 'object') return false;
        const path = Array.isArray(result.points) ? result.points : [];
        state.navView.result = result;
        state.navView.path = path;
        state.navView.meta.path_count = path.length;
        state.navView.meta.path_length = path.reduce((sum, point, index) =>
          sum + (index ? Math.hypot(point.x - path[index - 1].x, point.y - path[index - 1].y) : 0), 0);
        state.mapNeedsRebuild = false;
        state.routeCurrent = !!result.success && path.length > 0;
        state.establishedInspect = inspect || '';
        state.vtkVehicleCurrent = Array.isArray(result.checks) && result.checks.length > 0;
        return true;
      },
      setNativeResult(meta, stages) {
        state.navView = null;
        state.nativeView = { meta, stages };
        state.stages = null;
        state.T = null;
        state.navCamera = null;
        state.navPointer = null;
        state.navSuppressClick = false;
        state.mapNeedsRebuild = false;
        state.routeCurrent = false;
        state.vtkVehicleCurrent = false;
        state.establishedInspect = '';
        this.invalidateChecks();
      },
      prepareNativeOutput() {
        state.navView = null;
        state.nativeView = null;
        state.stages = null;
        state.T = null;
        state.navCamera = null;
        state.navPointer = null;
        state.navSuppressClick = false;
        state.mapNeedsRebuild = false;
        state.routeCurrent = false;
        state.vtkVehicleCurrent = false;
        state.establishedInspect = '';
        this.invalidateChecks();
      },
      lowObstacleCellStatus(index) {
        const map = state.navView;
        if (!map?.layerMask || map.layerMask.length !== map.meta.rows * map.meta.cols) {
          return '旧导出缺少同格共存层证据，低障保持阻挡';
        }
        const layers = map.layerMask[index] ?? (1 << ((map.baseRegion || map.region)?.[index] ?? 5));
        if ((layers & (1 << 2)) === 0) return '';
        if (layers & ((1 << 1) | (1 << 5) | (1 << 6) | (1 << 7))) {
          return '低障与致命障碍、未知空间、地形超限或高度待定层共存，仍按硬阻挡处理';
        }
        const ground = map.meta.ground_z?.[index];
        if (!Number.isFinite(ground)) return '低障格没有可靠地面高度，保持阻挡';
        const known = map.nonLowCeilingKnown?.[index];
        const ceiling = map.meta.non_low_ceiling_z?.[index];
        if (![1, 2, 3, 4].includes(known)) return '低障优先避让；导出缺少排除低障后的净空证据，保持阻挡';
        const inferred = known >= 3 ? '推断净空' : '观测净空';
        const values = state.form.values;
        const [length, width, vehicleHeight, headroom] = String(values.veh || '').split(',').map(Number);
        const height = Number.isFinite(vehicleHeight) ? vehicleHeight : map.meta.vehicle_height;
        const extra = Number.isFinite(headroom) ? headroom : map.meta.headroom;
        const top = ground + height + extra;
        const enough = known === 1 || known === 3 || (Number.isFinite(ceiling) && ceiling >= top - 1e-9);
        if (![length, width, height, extra, top].every(Number.isFinite) || !enough) {
          return `低障优先避让；${inferred}不足以满足车顶净空 ${Number.isFinite(top) ? top.toFixed(3) + ' m' : '要求'}，保持阻挡`;
        }
        return `低障：优先绕行；${inferred}满足单格车顶净空 ${top.toFixed(3)} m，只有整车足迹与全程验证通过后才条件通行`;
      },
      lowObstaclePlanStatus(result) {
        if (!result || typeof result.low_obstacle_used !== 'boolean' ||
            typeof result.low_obstacle_relaxed !== 'boolean') return '';
        if (result.low_obstacle_used) return `本路线已条件通行低障；${result.preference_message || '低障优先避让阶段未找到可行路线'}`;
        const hasRoute = result.success && Array.isArray(result.points) && result.points.length > 0;
        if (result.low_obstacle_relaxed && hasRoute) return `已启动低障条件通行复核，但本路线没有经过低障；${result.preference_message || '最终路线保持避开低障'}`;
        if (result.low_obstacle_relaxed) return `低障优先避让与条件通行阶段均未找到路径；${result.preference_message || '请检查路段和整车约束'}`;
        return hasRoute ? '本路线未使用低障，低障优先避让有效' :
          (result.preference_message ? `低障优先避让：${result.preference_message}` : '');
      },
    };
  };

  api.createModel = createModel;
  if (typeof module === 'object' && module.exports) module.exports = { createModel };
})();
