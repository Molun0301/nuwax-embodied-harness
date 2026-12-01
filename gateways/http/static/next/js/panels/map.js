/* 地图面板：当前地图卡片、已保存地图列表与地图详情。
   从 map-manager.js 迁出，能力与参数不变：激活 load_map、重定位 relocalize_active_map、新建与续建 start_mapping、
   保存与另存 save_map、结束会话 end_map_session、删除 delete_map；激活、新建、续建、结束会话、删除先确认并写清后果；
   任务类按任务进度显示，失败写后端原因；当前会话随 geometry.state 更新。 */
import { h, icon, toast, confirmDialog } from '/static/shared/neh-ui.js';
import { isTerminalTaskState, GEOMETRY_PHASES } from '../status.js';
import { poseAt, trackPoseDrag } from '../stage/posedrag.js';
import { slideIn } from '../motion.js';

const BADGE = { off: '', busy: 'n-badge--accent', warn: 'n-badge--warn', ok: 'n-badge--ok', bad: 'n-badge--bad' };
// 换内容时略过条件为假的子元素（replaceChildren 会把 null 写成文字）。
const fill = (el, ...kids) => el.replaceChildren(...kids.filter(kid => kid != null && kid !== false));
const formatTime = value => (value ? new Date(value).toLocaleString('zh-CN', { hour12: false }) : '时间未知');
const formatSize = bytes => (bytes >= 1048576 ? (bytes / 1048576).toFixed(1) + ' MB' : Math.max(1, Math.round(bytes / 1024)) + ' KB');

export function mountMap(root, ctx) {
  const { api, stream, tasks, stage } = ctx;
  const state = { maps: [], phase: null, current: '', busy: false, task: null, page: 'list', detail: null, query: '', shown: false };
  const status = h('p', { class: 'c-status-line', role: 'status' });
  const view = h('div');
  root.append(view);
  const hasSession = () => Boolean(state.phase && state.phase !== 'idle');
  function say(text, level = '') { status.textContent = text; status.dataset.level = level; }
  async function load() {
    try {
      const data = await api.invoke('list_maps');
      state.maps = data.maps;
      state.phase = data.phase;
      state.current = data.map_name;
      render();
    } catch (error) { say('读取地图列表失败：' + error.message, 'error'); }
  }
  // 动作类能力直接返回结果；任务类能力返回任务，进度随任务更新。end() 在结束时调用（成功、失败或取消）。
  async function run(label, name, args, done, end) {
    if (state.busy) return;
    state.busy = true; render();
    say(label + '：已提交，等待网关应答。');
    try {
      const reply = await api.invoke(name, args);
      if (reply.task) { state.task = { id: reply.task.task_id, label, done, end }; say(label + '：' + reply.task.message); }
      else { say(done(reply)); toast(done(reply)); end?.(); await load(); }
    } catch (error) {
      say(label + '失败：' + error.message, 'error');
      end?.();
    } finally { state.busy = false; render(); }
  }
  tasks.onUpdate(task => {
    if (!state.task || task.task_id !== state.task.id) return;
    const { label, done, end } = state.task;
    if (!isTerminalTaskState(task.state)) { say(label + '：' + task.message); return; }
    state.task = null;
    end?.();
    if (task.state === 'succeeded') { const text = done(task.result || {}); say(text); toast(text); }
    else say(label + (task.state === 'cancelled' ? '已取消：' : '失败：') + task.message, 'error');
    void load();
  });
  stream.on('geometry.state', frame => {
    const snapshot = frame.payload;
    if (!snapshot || (snapshot.phase === state.phase && snapshot.map_name === state.current)) return;
    const listed = state.maps.some(map => map.name === snapshot.map_name);
    state.phase = snapshot.phase;
    state.current = snapshot.map_name;
    if (!state.shown) return;
    render();
    if (snapshot.map_name && !listed) void load();
  });

  const relocalized = result => '重定位成功' + (Number.isFinite(result.fitness) ? '，匹配度 ' + result.fitness.toFixed(3) : '');

  /* ---------- 指定位置后重定位 ----------
     舞台进入指定模式：按下处是机器狗位置，拖动方向是它面向的方向（stage/posedrag.js，与导航选点同一套），
     松手后画出位置与朝向标记，调用 relocalize_active_map({planar_seed: [x, y, yaw]})；重定位结束后标记消失。 */
  const seed = { picking: false };
  function showSeed(pose) { stage.map.setSeedPose(pose); window.pointcloud3d?.previewNavigationPoint(pose); }
  function startSeed() {
    if (stage.map.viewMode === 'graph') stage.setView('2d');
    seed.picking = true;
    stage.setPicking(true);
    window.__nuwaxResetMapInteraction?.();
    stage.hint(h('div', { class: 'n-float c-hint', html: icon('locate-fixed', 'n-icon--sm') }, '在地图上按下机器狗所在位置，拖动指出它面向的方向；Esc 取消',
      h('button', { class: 'n-btn n-btn--sm', type: 'button', onclick: () => cancelSeed() }, '取消')));
    say('指定位置：在地图上按下机器狗所在位置，按住拖出它面向的方向。');
  }
  function endSeed() { seed.picking = false; stage.setPicking(false); stage.hint(null); }
  function cancelSeed() { endSeed(); showSeed(null); say('已取消指定位置。'); }
  stage.mapLayer.addEventListener('pointerdown', event => {
    if (!seed.picking || event.button !== 0 || event.isPrimary === false) return;
    // 捕获阶段拦下这次按下，地图不旋转平移，也不点选物品或区域。
    event.stopPropagation();
    event.preventDefault();
    const view = stage.map.viewMode === '3d' ? '3d' : '2d';
    const point = poseAt(view, event);
    if (!point) { say('按下处没有地图，请在地图上按下机器狗所在位置。', 'warn'); return; }
    showSeed(point);
    if (view === '3d') window.pointcloud3d?.setBoundaryEditing(true);
    trackPoseDrag(stage.mapLayer, event, point, view, {
      onYaw: yaw => showSeed({ ...point, yaw }),
      onEnd: yaw => {
        if (view === '3d') window.pointcloud3d?.setBoundaryEditing(false);
        if (!seed.picking) return;
        if (yaw === undefined) {
          showSeed(null);
          say('需要按住拖出机器狗面向的方向，这次没有发送重定位。', 'warn');
          toast('按住后拖动，指出机器狗面向的方向', { tone: 'warn' });
          return;
        }
        endSeed();
        showSeed({ ...point, yaw });
        run('按指定位置重定位', 'relocalize_active_map', { planar_seed: [point.x, point.y, yaw] }, relocalized, () => showSeed(null));
      },
    });
  }, true);
  document.addEventListener('keydown', event => { if (seed.picking && event.key === 'Escape') { event.preventDefault(); cancelSeed(); } });

  /* ---------- 确认后执行 ---------- */
  async function activate(name) {
    if (!await confirmDialog({ title: '激活「' + name + '」', text: '会加载这张地图并重新定位，当前地图会话被替换；正在执行的导航与探索会停止。', confirmText: '激活并定位' })) return;
    state.page = 'list';
    run('激活「' + name + '」', 'load_map', { map_name: name }, result => (result.localized === false ? '已加载「' + name + '」，未定位：' + result.reason : '已激活「' + name + '」并完成定位'));
  }
  async function startMapping(name, continueSaved) {
    const ok = await confirmDialog({ title: continueSaved ? '在「' + name + '」上继续建图' : '新建地图「' + name + '」',
      text: (continueSaved ? '从机器人当前位置继续扫描，补全之前没走到的地方。' : '机器人从当前位置开始建图。') + '当前地图会话会被替换（已保存的地图内容保留）。',
      confirmText: continueSaved ? '继续建图' : '开始建图' });
    if (!ok) return;
    state.page = 'list';
    run(continueSaved ? '续建「' + name + '」' : '新建「' + name + '」', 'start_mapping', { map_name: name, continue_saved: continueSaved }, () => '已开始在「' + name + '」上建图');
  }
  async function remove(name) {
    const current = hasSession() && name === state.current ? '这是当前地图，会先结束地图会话。' : '';
    if (!await confirmDialog({ title: '删除地图「' + name + '」', text: current + '会同时删除这张地图同目录的记忆库（语义区域与空间记忆），删除后无法恢复。', confirmText: '删除地图', danger: true })) return;
    state.page = 'list';
    run('删除「' + name + '」', 'delete_map', { map_name: name }, () => '已删除地图「' + name + '」');
  }
  async function endSession() {
    if (!await confirmDialog({ title: '结束地图会话', text: '结束后机器人不再在这张地图上定位，导航和探索会停止；未保存的建图内容会丢失。地图本身保留，可随时重新激活。', confirmText: '结束会话' })) return;
    run('结束会话', 'end_map_session', {}, () => '已结束地图会话');
  }
  async function newMap() {
    const input = h('input', { class: 'n-input', placeholder: '例如 三楼办公区', maxlength: 64 });
    setTimeout(() => input.focus(), 40);
    const ok = await confirmDialog({ title: '新建地图', text: '机器人会从当前位置开始建图。当前地图会话会结束（已保存的地图内容保留）。',
      extra: h('label', { class: 'n-field' }, h('span', { class: 'n-label' }, '地图名称'), input), confirmText: '开始建图' });
    const name = input.value.trim();
    if (!ok || !name) return;
    state.page = 'list';
    run('新建「' + name + '」', 'start_mapping', { map_name: name, continue_saved: false }, () => '已开始在「' + name + '」上建图');
  }
  function saveAs(row) {
    const input = h('input', { class: 'n-input', placeholder: '另存为的新名称', maxlength: 64 });
    const confirm = () => {
      const name = input.value.trim();
      if (!name) { input.focus(); return; }
      row.replaceChildren();
      run('另存为「' + name + '」', 'save_map', { map_name: name }, result => '已另存为「' + result.map_name + '」');
    };
    const ok = h('button', { class: 'n-btn n-btn--sm n-btn--primary', type: 'button', onclick: confirm }, '另存');
    // 回车确认；Esc 只取消输入，不收起面板。
    input.addEventListener('keydown', event => { if (event.key === 'Enter') { event.preventDefault(); confirm(); } if (event.key === 'Escape') { event.preventDefault(); event.stopPropagation(); row.replaceChildren(); } });
    row.replaceChildren(h('div', { class: 'c-inline-form' }, input, ok, h('button', { class: 'n-btn n-btn--sm', type: 'button', onclick: () => row.replaceChildren() }, '取消')));
    input.focus();
  }

  /* ---------- 页面 ---------- */
  // 换页时带方向：进入详情从右侧进，返回从左侧进；同一页刷新数据不动。
  const PAGE_DEPTH = { list: 0, detail: 1 };
  let shownPage = null;
  function pageMoved() {
    if (shownPage !== null && shownPage !== state.page) slideIn(view, Math.sign(PAGE_DEPTH[state.page] - PAGE_DEPTH[shownPage]));
    shownPage = state.page;
  }
  function render() {
    if (state.page === 'detail') { renderDetail(); return; }
    const session = hasSession();
    const [phaseLabel, phaseTone] = GEOMETRY_PHASES[state.phase] || GEOMETRY_PHASES.idle;
    const phaseClass = BADGE[phaseTone];
    const currentEntry = state.maps.find(map => map.name === state.current);
    const nameRow = h('div');
    const btn = (label, onclick, extra = {}) => h('button', { class: 'n-btn n-btn--sm', type: 'button', disabled: state.busy || !session, onclick, ...extra }, label);
    const card = h('div', { class: 'c-card' },
      h('div', { class: 'c-card-head' }, h('div', { class: 'c-hero-main' }, h('div', { class: 'n-meta' }, '当前地图'),
        h('div', { class: 'c-card-title' }, session ? state.current || '未命名地图' : '没有加载地图')), h('span', { class: 'n-badge ' + phaseClass }, phaseLabel)),
      session && currentEntry ? h('div', { class: 'c-card-stats' }, h('span', {}, '保存于 ', h('b', { class: 'n-num' }, currentEntry.saved ? formatTime(currentEntry.updated_at) : '尚未保存')),
        h('span', {}, '大小 ', h('b', { class: 'n-num' }, formatSize(currentEntry.size_bytes)))) : null,
      nameRow,
      session ? h('div', { class: 'c-card-actions' },
        btn('重定位', () => run('重定位', 'relocalize_active_map', {}, relocalized), { title: '在当前地图上重新估计机器人位置' }),
        btn('指定位置后重定位', startSeed, { title: '机器狗离建图起点较远、直接重定位失败时，在地图上指出它的位置和朝向作为初值再重定位' }),
        btn('保存', () => run('保存「' + state.current + '」', 'save_map', {}, result => '已保存地图「' + result.map_name + '」')),
        btn('另存为…', () => saveAs(nameRow)),
        h('button', { class: 'n-btn n-btn--sm n-btn--quiet', type: 'button', disabled: state.busy, onclick: endSession }, '结束会话'))
        : h('p', { class: 'n-meta c-gap-t' }, '在下面激活一张已保存的地图，或新建地图后遥控或自动探索走一圈再保存。'));
    const search = h('input', { class: 'n-input', type: 'search', placeholder: '搜索地图', value: state.query });
    const list = h('div', { class: 'n-list' });
    const fill = () => {
      state.query = search.value;
      const q = search.value.trim().toLowerCase();
      const maps = state.maps.filter(map => (map.display_name || map.name).toLowerCase().includes(q));
      list.replaceChildren(...(maps.length ? maps.map(map => {
        const current = session && map.name === state.current;
        const open = () => { state.page = 'detail'; state.detail = map.name; render(); };
        return h('div', { class: 'n-row n-row--hover c-maprow' },
          h('button', { class: 'c-maprow-main', type: 'button', onclick: open, title: '查看这张地图能做的事' }, h('span', { class: 'c-row-icon', html: icon('map', 'n-icon--sm') }),
            h('div', { class: 'n-row-main' }, h('div', { class: 'n-row-title', title: map.name }, map.display_name || map.name),
              h('div', { class: 'n-row-sub n-num' }, (map.saved ? formatTime(map.updated_at) : '未保存') + '　' + formatSize(map.size_bytes)))),
          current ? h('span', { class: 'n-badge n-badge--accent' }, '当前') : h('button', { class: 'n-btn n-btn--sm', type: 'button', disabled: state.busy, onclick: () => activate(map.name) }, '激活'),
          h('button', { class: 'n-btn n-btn--quiet n-btn--icon n-btn--sm', type: 'button', title: '继续建图、删除', 'aria-label': '打开「' + (map.display_name || map.name) + '」', html: icon('chevron-right', 'n-icon--sm'), onclick: open }));
      }) : [h('p', { class: 'n-meta' }, state.maps.length ? '没有匹配的地图。' : '还没有地图。点“新建地图”开始建图。')]));
    };
    search.addEventListener('input', fill);
    fill();
    view.replaceChildren(h('div', { class: 'c-pane-head' }, h('h2', {}, '地图'),
      h('div', { class: 'c-pane-actions' }, h('button', { class: 'n-btn n-btn--sm', type: 'button', disabled: state.busy, html: icon('plus', 'n-icon--sm'), onclick: newMap }, '新建地图'))),
      card, status,
      h('div', { class: 'n-group-title' }, '已保存的地图（' + state.maps.length + '）', h('span', { class: 'n-group-actions' }, h('button', { class: 'n-btn n-btn--quiet n-btn--sm', type: 'button', onclick: () => load().then(() => say('地图列表已刷新。')) }, '刷新'))),
      h('div', { class: 'c-gap-b' }, search), list);
    pageMoved();
  }
  function renderDetail() {
    const map = state.maps.find(item => item.name === state.detail);
    if (!map) { state.page = 'list'; render(); return; }
    const current = hasSession() && map.name === state.current;
    const act = (ic, title, desc, onclick, danger = false) => h('button', { class: 'n-row n-row--hover c-actrow' + (danger ? ' c-actrow--danger' : ''), type: 'button', onclick, disabled: state.busy },
      h('span', { class: 'c-actrow-icon', html: icon(ic, 'n-icon--sm') }), h('div', { class: 'n-row-main' }, h('div', { class: 'n-row-title' }, title), h('div', { class: 'n-row-sub c-wrap' }, desc)),
      h('span', { class: 'c-rowchev', html: icon('chevron-right', 'n-icon--sm') }));
    fill(view, 
      h('button', { class: 'c-back', type: 'button', html: icon('chevron-left', 'n-icon--sm'), onclick: () => { state.page = 'list'; render(); } }, '已保存的地图'),
      h('div', { class: 'c-pane-head' }, h('h2', { title: map.name }, map.display_name || map.name), current ? h('span', { class: 'n-badge n-badge--accent' }, '当前') : null,
        map.saved ? null : h('span', { class: 'n-badge n-badge--warn' }, '未保存')),
      h('dl', { class: 'n-kv c-gap-b' }, h('dt', {}, '保存于'), h('dd', { class: 'n-num' }, map.saved ? formatTime(map.updated_at) : '尚未保存'), h('dt', {}, '大小'), h('dd', { class: 'n-num' }, formatSize(map.size_bytes))),
      current ? null : h('button', { class: 'n-btn n-btn--primary n-btn--block c-gap-b', type: 'button', disabled: state.busy, onclick: () => activate(map.name) }, '激活并定位'),
      h('div', { class: 'n-list' },
        act('pencil', '在此地图上继续建图', '从机器人当前位置继续扫描，补全之前没走到的地方；当前地图会话会被替换。', () => startMapping(map.name, true)),
        act('trash-2', '删除地图', '同时删除这张地图的语义区域与空间记忆，无法恢复。', () => remove(map.name), true)),
      status);
    pageMoved();
  }

  return {
    show() { state.shown = true; render(); void load(); },
    hide() { state.shown = false; if (seed.picking) cancelSeed(); },
  };
}
