// 前端主线：拉取 /api/state → 按当前视图渲染；按钮 POST 动作；图像使用独立轮询。
(function frontend(){
'use strict';
let targetModeEdited = false;
const $ = id => document.getElementById(id);
const roles = ['eih', 'eth'];
const kinds = ['intrinsic', 'handeye'];
const labels = {eih: 'EIH · 305', eth: 'ETH · 335', intrinsic: '内参', handeye: '手眼'};
const boardProfiles = {a4: 'A4 · 266 × 190 mm · 38 mm 格', compact: '紧凑板 · 175 × 125 mm · 25 mm 格',
  legacy: '旧板 · 105 × 75 mm · 15 mm 格'};
const checks = [
  '已实测格长、标记尺寸与打印比例', '已核对相机序列号、USB3 供电和线缆应力释放',
  '当前相机在本阶段采样姿态中能稳定看到标定板', '机器人使用法兰 tool0，未混用带偏置的 TCP',
  '机器人桥为 READ_ONLY，法兰 TF 连续', '按本阶段固定板，拍摄前停稳至少 1 秒'
];
// 页面状态与向导状态独立；selected 只持久化标定选择，speedEdited 保留尚未提交的调速草稿。
let view = 'overview';
let state = null;
let token = '';
let selected = {};
try { selected = JSON.parse(localStorage.getItem('vservo-calibration') || '{}') || {}; } catch {}
let wizard = {role: 'eih', purpose: 'train', session: null, confirmed: new Set(), result: null, boardProfile: 'a4'};
let gallery = null;
let busy = false;
let speedEdited = false;
let refreshedPage = false;
// 命令文本按键缓存；WeakMap 跟踪图像 blob URL 和上次 HTML，减少重复 DOM 替换与内存泄漏。
const commandValues = new Map();
const urls = new WeakMap();
const rendered = new WeakMap();
// 进入 HTML 模板的外部文本必须转义；普通提示优先用 textContent。
const esc = value => String(value ?? '').replace(/[&<>"']/g, char =>
  ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'}[char]));
const badge = (text, tone = 'neutral') => `<span class="badge ${tone}">${esc(text)}</span>`;
const fmt = (value, digits = 2) => Number.isFinite(value) ? value.toFixed(digits) : '—';
const localTime = value => Number.isFinite(value) ? new Date(value * 1000).toLocaleString('zh-CN', {hour12: false}) : '—';
const pre = data => `<pre>${esc(JSON.stringify(data, null, 2))}</pre>`;
const path = (name, params = {}) => `/api/${name}?${new URLSearchParams(params)}`;

// 将板的米制尺寸转换为 mm 供阅读；不修改用于求解的原参数。
function boardLabel(board) {
  if (!board) return '规格未记录';
  const mm = value => (value * 1000).toLocaleString('zh-CN', {maximumFractionDigits: 3});
  return `${board.squares_x} × ${board.squares_y} 格 · 格长 ${mm(board.square_m)} mm · 标记边长 ${mm(board.marker_m)} mm`;
}

// 仅在内容改变时替换 innerHTML，避免每秒刷新破坏控件焦点和交互。
function renderHTML(el, html) {
  if (typeof el === 'string') el = $(el);
  if (rendered.get(el) !== html) {
    el.innerHTML = html;
    rendered.set(el, html);
  }
}
// GET 读状态；传 body 时 POST JSON 并带后端会话令牌；动作等待时间长于状态读取。
async function api(url, body) {
  const options = {cache: 'no-store', signal: AbortSignal.timeout(body === undefined ? 5000 : ['watermelon_cut','watermelon_center'].includes(body.target_id) ? 135000 : 47000)};
  if (body !== undefined) {
    options.method = 'POST';
    options.headers = {'Content-Type': 'application/json', 'X-Vservo-Console': token};
    options.body = JSON.stringify(body);
  }
  const response = await fetch(url, options);
  const data = await response.json();
  if (!response.ok) throw Error(data.error || `HTTP ${response.status}`);
  return data;
}
// 显示操作反馈，使用文本赋值避免把错误内容当作 HTML 执行。
function notice(text, tone = 'good') {
  $('toast').textContent = text;
  $('toast').className = `toast ${tone}`;
  $('toast').hidden = false;
}
// 渲染备用终端命令，复制按钮通过缓存键取回原始多行命令。
function commandCards(commands, namespace) {
  return Object.entries(commands || {}).map(([label, cmd], i) => {
    const key = `${namespace}-${i}`;
    commandValues.set(key, cmd);
    return `<div class="command"><div class="row"><strong>${esc(label)}</strong><button data-copy="${key}">复制</button></div><pre>${esc(cmd)}</pre></div>`;
  }).join('');
}
// 显示在线、序列号、分辨率、帧率、帧龄和已加载内参来源。
function cameraMeta(camera) {
  if (!camera) return '等待 ROS 图像和 metadata';
  const meta = camera.metadata || {};
  return `${badge(camera.online ? '在线' : '离线', camera.online ? 'good' : 'bad')}
    ${esc(meta.camera?.serial || '未知序列号')} · ${esc(camera.size?.join(' × ') || '未知尺寸')} · ${fmt(camera.hz, 1)} Hz<br>
    最近帧 ${localTime(camera.stamp)} · 年龄 ${fmt(camera.age_s)} s<br>
    ${esc(meta.source || '等待 metadata')} · ${meta.validated === true ? '已验证内参已加载' : '未加载已验证内参'}`;
}
// 区分文件不存在、内容有效、待在线核对、与设备兼容四类状态。
function fileText(file) {
  if (!file) return '等待文件检查';
  if (file.compatible === true) return '已完成 · 可跳过';
  if (file.valid && file.compatible === null) return '文件通过 · 等待相机';
  return file.exists ? '需核对或重标' : '未标定';
}
// 把文件核对状态映射到 UI 的绿/黄/红提示。
function fileTone(file) {
  return file?.compatible === true ? 'good' : file?.valid ? 'warn' : 'bad';
}
// 角色与类型组合成稳定选择键，例如 eih_intrinsic。
function keyFor(role, kind) { return `${role}_${kind}`; }
// 保存标定文件选择并刷新核对；选择文件本身不重启节点加载。
function setSelected(role, kind, value) {
  selected[keyFor(role, kind)] = value;
  localStorage.setItem('vservo-calibration', JSON.stringify(selected));
  void refreshState();
}
// 按内参、独立验证、两路手眼及监控顺序计算已完成步骤和当前阻断原因。
function workflow() {
  const stages = [
    ['双路内参', 'intrinsic', 'train', roles],
    ['独立内参验证', 'intrinsic', 'check', roles],
    ['EIH 手眼标定', 'handeye', 'train', ['eih']],
    ['EIH 独立手眼验证', 'handeye', 'check', ['eih']],
    ['ETH 手眼标定', 'handeye', 'train', ['eth']],
    ['ETH 独立手眼验证', 'handeye', 'check', ['eth']]
  ];
  let blocked = false;
  const rows = stages.map(([label, kind, purpose, cameraRoles]) => {
    const issues = cameraRoles.filter(role => {
      const file = state.files[role][kind];
      return purpose === 'check' ? !file.verification || file.compatible !== true : file.compatible !== true;
    });
    const done = issues.length === 0;
    const tone = done ? 'good' : blocked ? 'neutral' : 'warn';
    const status = done ? '已完成 / 可跳过' : blocked ? '待前序步骤' : '当前步骤';
    if (!done) blocked = true;
    const role = issues[0] || cameraRoles[0];
    const detail = done ? '结果与在线相机匹配' : issues.map(r => {
      const f = state.files[r][kind];
      return `${r.toUpperCase()} ${purpose === 'check' && f.compatible === true ? '缺少已通过的独立报告' : f.reason}`;
    }).join('；');
    return `<div class="step"><strong>${label} ${badge(status, tone)}</strong><div class="muted">${esc(detail)}</div><button data-view="${kind}" data-role="${role}" data-purpose="${purpose}">${done ? '查看 / 重做' : '进入步骤'}</button></div>`;
  });
  const robot = state.values.robot;
  const monitorReady = !!state.values.localization && (['READ_ONLY', 'DISARMED', 'ARMED'].includes(robot) || state.values.follow?.enabled);
  rows.push(`<div class="step"><strong>双画面伺服 ${badge(monitorReady ? '监控在线' : '等待启动', monitorReady ? 'good' : 'warn')}</strong><div class="muted">${blocked ? '检查前序标定及验证。' : '在监控页启动双画面并观察单标记定位。'}</div><button data-view="servo">打开监控</button></div>`);
  renderHTML('workflow', rows.join(''));
}
// 总览同时展示在线相机、工作流与标定历史对比。
function renderOverview() {
  renderHTML('overview-cameras', roles.map(r =>
    `<article class="panel"><h3>${labels[r]}</h3><div class="camera-meta">${cameraMeta(state.cameras[r])}</div></article>`).join(''));
  workflow();
  renderHTML('files', roles.flatMap(role => kinds.map(kind => {
    const file = state.files[role][kind];
    const candidates = state.candidates[role][kind];
    const options = candidates.map(c =>
      `<option value="${esc(c.path)}" ${c.path === file.path ? 'selected' : ''}>${esc(c.path)} · ${esc(fileText(c))}</option>`).join('');
    const comparison = candidates.filter(c => c.exists).map(c =>
      `<p><code>${esc(c.path)}</code> · ${esc(c.serial || '未知序列号')} · ${localTime(c.modified)}</p>${pre(c.metrics || {状态: c.reason})}`).join('');
    return `<div class="file-group"><label>${labels[role]} ${labels[kind]} ${badge(fileText(file), fileTone(file))}
      <select data-select-role="${role}" data-select-kind="${kind}">${options}</select></label>
      <p>${esc(file.reason)} · ${file.verification ? `独立报告 ${esc(file.verification)}` : '等待独立验证'}</p>
      ${comparison ? `<details><summary>查看标定对比</summary><div>${comparison}</div></details>` : ''}</div>`;
  })).join(''));
}
// 一次性创建内参/手眼向导的固定 DOM；后续由 renderWizard 更新具体状态。
function buildWizard(kind) {
  const root = $(kind).querySelector('.wizard');
  root.innerHTML = `<div class="panel">
    <div class="actions wizard-controls"></div><div class="wizard-file"></div>
    ${kind === 'handeye' ? `<fieldset class="checklist"><legend>本会话装配检查</legend>${checks.map((text, i) => `<label><input type="checkbox" data-check="${i}"> ${text}</label>`).join('')}</fieldset>` : ''}
    </div><div class="grid">
      <div class="panel"><h3 class="wizard-title"></h3><div class="viewport" data-camera="eih" data-variant="raw"><img alt="标定相机预览" hidden><span>等待图像</span></div><div class="camera-meta wizard-camera"></div></div>
      <div class="panel"><h3>实时采集条件</h3><div class="wizard-preview"></div><div class="wizard-actions"></div><div class="wizard-result" role="status"></div></div>
    </div><details class="panel"><summary>会话备用命令</summary><div class="wizard-commands"></div></details>`;
}
// 绑定当前会话与预览的角色/模式/输出/板规格，计算采样和求解按钮是否可用。
function renderWizard(kind) {
  const root = $(kind).querySelector('.wizard');
  const find = selector => root.querySelector(selector);
  const {role, purpose, session, confirmed, result} = wizard;
  const file = state?.files?.[role]?.[kind];
  const camera = state?.cameras?.[role];
  const preview = state?.values?.[`${role}_preview`];
  const hasPreview = preview?.mode === kind && preview.role === role && state.calibration_nodes[role] === 1;
  const locked = kind === 'handeye' && confirmed.size !== checks.length;
  const service = state?.services?.[role] || {};
  const validResult = result?.output && result?.result?.valid;
  const outputPath = session && `sessions/${session.name}/${role}_${kind === 'intrinsic' ? 'intrinsics' : 'handeye'}.json`;
  const match = !!(session && hasPreview && preview.session_dir?.endsWith(`/${session.name}`) &&
    preview.output?.endsWith(`/${outputPath}`));
  const boardMismatch = match && session.plan.board &&
    Object.entries(session.plan.board).some(([key, value]) => preview.board?.[key] !== value);
  const fileOutput = state?.candidates?.[role]?.[kind]?.find(c => c.path === outputPath);
  const solved = validResult || !!fileOutput?.exists;
  const blockers = [];
  if (!session) blockers.push('先创建或打开 Web 会话');
  else if (!match || !service.capture) blockers.push('启动本会话的采集节点并等待连接');
  if (boardMismatch) blockers.push('节点板规格与会话不匹配，重启本会话采集');
  if (locked) blockers.push('勾选全部装配检查项');
  if (kind === 'handeye' && state?.values?.robot !== 'READ_ONLY') blockers.push('等待只读机器人桥');
  if (kind === 'handeye' && state?.values?.[`${roles.find(r => r !== role)}_preview`]?.mode === 'handeye') {
    blockers.push('等待另一台相机的手眼采集节点停止');
  }
  if (match && !preview.ready) blockers.push(preview.reason || '等待有效采样帧');
  const captureReady = !blockers.length;
  renderHTML(find('.wizard-controls'), `${roles.map(r => `<button data-action="role" data-role="${r}" aria-pressed="${r === role}">${labels[r]}</button>`).join('')}
    <button data-action="purpose" data-purpose="train" aria-pressed="${purpose === 'train'}">采集与求解</button>
    <button data-action="purpose" data-purpose="check" aria-pressed="${purpose === 'check'}">独立验证</button>
    <button class="primary" data-action="new" ${!state || busy || (purpose === 'check' && !file?.valid) ? 'disabled' : ''}>${purpose === 'check' ? '创建独立验证会话' : file?.valid ? '重新标定 · 新建会话' : '新建标定会话'}</button>`);
  renderHTML(find('.wizard-file'), `<p>${badge(fileText(file), fileTone(file))} ${esc(file?.reason || '等待状态')}
    ${file?.path ? `<code>${esc(file.path)}</code>` : ''}</p>${file?.compatible === true ?
    `<button data-action="next" data-kind="${kind}">${purpose === 'train' ? '跳过已标定 · 进入独立验证' : file.verification ? '跳过已验证步骤 · 返回总览' : '返回总览'}</button>` : ''}
    ${purpose === 'check' ? `<p>验证会话沿用所选结果的板规格，采满至少 5 ${kind === 'intrinsic' ? '张' : '组'}后运行验证。${kind === 'handeye' ? '验证应保持训练时板的固定关系。' : ''}</p>` :
      `<label>新会话标定板 <select id="board-profile">${Object.entries(boardProfiles).map(([id, label]) =>
        `<option value="${id}" ${id === wizard.boardProfile ? 'selected' : ''}>${label}</option>`).join('')}</select></label>
      <p><a href="/charuco-a4.pdf" download>下载 A4 板</a> · <a href="/charuco-compact.pdf" download>下载紧凑板</a></p>`}
    ${session || (purpose === 'check' && file?.board) ? `<p>${session ? '当前会话' : '所选结果'}板规格 ${esc(boardLabel(session?.board || file?.board))}</p>` : ''}`);
  find('.wizard-title').textContent = `${labels[role]} · ${hasPreview ? 'ChArUco 角点预览' : '原始图像'}`;
  const viewport = find('.viewport');
  const variant = hasPreview && preview.stamp_ns ? 'overlay' : 'raw';
  if (viewport.dataset.camera !== role || viewport.dataset.variant !== variant) clearImage(viewport, '等待图像');
  viewport.dataset.camera = role;
  viewport.dataset.variant = variant;
  renderHTML(find('.wizard-camera'), cameraMeta(camera));
  for (const input of root.querySelectorAll('[data-check]')) input.checked = confirmed.has(Number(input.dataset.check));
  const focusHint = preview?.sharpness === undefined ? '—' : `${fmt(preview.sharpness, 1)}${preview.sharpness < 25 ? '（疑似模糊）' : ''}`;
  const lightHint = preview?.bright_fraction === undefined ? '—' : `${fmt(100*preview.bright_fraction, 1)}%${preview.bright_fraction > .3 ? '（检查反光或曝光）' : ''}`;
  renderHTML(find('.wizard-preview'), `<p>当前会话 <code>${esc(session?.name || '未创建')}</code></p>
    <p>${badge(captureReady && !busy ? '可采集' : '待改善', captureReady && !busy ? 'good' : 'warn')} ${esc(busy ? '等待操作返回' : blockers.join(' · '))}</p>
    <p>${badge(service.capture ? '采集服务可用' : '采集服务未发现', service.capture ? 'good' : 'warn')} ${badge(service.solve ? '求解服务可用' : '求解服务未发现', service.solve ? 'good' : 'warn')}</p>
    ${hasPreview ? `<p>${preview.corners} 个角点 · ${preview.sample_count} 个已保存样本${match ? '' : '（其他会话）'}</p>
      <p>预览帧 ${localTime(preview.stamp_ns / 1e9)} · 年龄 ${fmt((state.ros_now - preview.stamp_ns/1e9))} s · 清晰度 ${focusHint} · 高亮像素 ${lightHint}。两项仅作观察提示。</p>
      ${kind === 'handeye' ? `<p>法兰静止 ${preview.still === null ? '等待 TF 或有效检测' : preview.still ? '通过' : '未通过'} · ${fmt(preview.flange_mm)} mm / ${fmt(preview.flange_deg)}° · 最新 TF ${state.tf.ok ? '有效' : '不可用'}</p>` : ''}
      ` : '<p>采集节点连接后显示角点叠加和质量信息。</p>'}`);
  const actions = find('.wizard-actions');
  renderHTML(actions, `<div class="actions">
    <button data-action="start-calibration">启动本会话采集</button>
    <button class="primary" data-action="capture">保存有效${kind === 'intrinsic' ? '图片' : '样本'}</button>
    ${purpose === 'train' ? `<button data-action="solve">求解${labels[kind]}</button>` : '<button data-action="verify">运行独立验证</button>'}
    ${solved && (validResult || fileOutput?.valid) ? `<button data-action="adopt" data-file="${esc(outputPath)}">在本页选用新结果</button>` : ''}
    ${session ? `<button data-action="samples">查看样本</button>` : ''}</div>`);
  actions.querySelector('[data-action="start-calibration"]').disabled = !session || busy;
  actions.querySelector('[data-action="capture"]').disabled = !captureReady || busy;
  const solve = actions.querySelector('[data-action="solve"]');
  if (solve) solve.disabled = !match || boardMismatch || busy || locked || !service.solve || solved;
  const verify = actions.querySelector('[data-action="verify"]');
  if (verify) verify.disabled = !session || busy || (match ? preview.sample_count : session.samples.length) < 5;
  const explanation = result?.success === false ? `<p>检查角点数量、图像时效、重复帧、已加载内参、TF 与停稳情况。求解失败时检查样本数及姿态覆盖。</p>` : '';
  renderHTML(find('.wizard-result'), busy ? '<p class="notice warn">等待 ROS 服务返回…</p>' : result ?
    `<div class="notice ${result.success ? 'good' : 'bad'}"><strong>${result.success ? '成功' : '失败'}</strong> · ${esc(result.message)}</div>
      ${explanation}${result.result ? pre({输出: result.output, 状态: result.result.reason, ...result.result.metrics}) : ''}
      ${result.report ? `<a href="${esc(path('report', {name: result.report, download: 1}))}">下载验证报告</a>${pre(result.metrics)}` : ''}` : '');
  renderHTML(find('.wizard-commands'), session ? commandCards(session.commands, kind) :
    `<p>创建会话后生成独立路径。${purpose === 'check' ? '验证脚本读取会话清单、所选标定文件并写入独立报告。' : '启动采集节点后可在此调用采集和求解。'}</p>`);
}
// 显示双路定位/TF/控制诊断；区分用户调速草稿与桥接已确认参数，避免轮询覆盖输入。
function renderServo() {
  const values = state?.values || {};
  const movej = state?.motion_backend === 'movej';
  const cutStages = {fruit_center_2d:'框中心已检出，等待真实深度', fruit_center_measured:'西瓜框中心三维测量可用', fruit_center_depth_rejected:'框中心深度缺失或不一致', no_fruit:'未检测到西瓜', multiple_fruits:'检测到多个西瓜，暂停三维选点',
    no_cut_region:'可剪区域响应未达门槛', cut_region:'已检测到二维可剪区域', depth_rejected:'二维可剪区域已找到，真实深度未通过',
    no_depth:'已找到二维目标，缺少同帧有效深度', measured:'当前三维切点已测量', stale_rgbd:'图像超过300ms，仅显示预测',
    intrinsics_unavailable:'内参未就绪，仅显示二维预测', inference_error:'模型推理异常'};
  for (const role of roles) {
    renderHTML(`servo-${role}`, cameraMeta(state?.cameras?.[role]));
    const cut = values[`${role}_cut`];
    renderHTML(`servo-${role}-detection`, !cut ? '' : `<p>${badge(cutStages[cut.stage] || cut.stage || '预测', cut.visible ? 'good' : 'warn')}</p>
      <p>西瓜 ${cut.fruit_count ?? cut.boxes?.length ?? 0} 个${cut.target_id === 'watermelon_center' ? ' · 模式：框中心7×7有效深度均值；未运行瓜藤网络' : ` · 可剪可见性 ${fmt(cut.cut_visibility, 3)} / 0.500 · 热图峰值 ${fmt(cut.cut_peak, 3)} / ${fmt(cut.cut_threshold, 3)}`}</p>
      ${cut.target_id === 'watermelon_center' ? '' : `<p>根部可见性 ${fmt(cut.root_visibility, 3)} · 根部峰值 ${fmt(cut.root_peak, 3)}</p>`}
      <p>帧龄 ${fmt(cut.age_ms, 0)} ms · 推理 ${fmt(cut.inference_ms, 0)} ms</p>
      ${movej && cut.movej_center_xyz_m ? `<p>MoveJ 瓜框中心 · 相机坐标 ${cut.movej_center_xyz_m.map(v => fmt(v*1000, 1)).join(' / ')} mm</p>` : ''}
      ${movej && cut.movej_center_error ? `<p>${esc(cut.movej_center_error)}</p>` : ''}
      ${cut.reason ? `<p>${esc(cut.reason)}</p>` : ''}`);
  }
  const robot = values.robot || '等待机器人状态';
  const follow = values.follow;
  const harvest = follow?.harvest;
  const harvestLabels = {IDLE:'未请求采摘', WAIT_STABLE:'跟随中，等待平稳悬停', PLANNING_BLIND:'后台检查盲逼近路径',
    BLIND_APPROACH:'已锁定目标，正在盲逼近', CUT_DRY_RUN:'剪切空跑，无DO输出', RETURN_HOME:'采摘空跑后复位', COMPLETE:'空跑完成，已停止', CANCELLED:'已取消'};
  const readiness = values.harvest_readiness;
  const timing = follow?.fault_timing ?? follow?.control_timing;
  const movejState = movej ? follow?.movej : null;
  if (!targetModeEdited) $('servo-target').value = state?.target_mode || 'aruco_42';
  const experimentalTarget = $('servo-target').value !== 'aruco_42';
  $('servo-start-hint').textContent = state?.allow_motion ?
    (experimentalTarget ? '启动西瓜监控后，点击「开启 MoveJ 跟随」开始运动。' :
    '启动 ID42 监控后自动进入持续伺服，双路丢失目标会复位。') : '当前为只读监控。';
  const running = !!state?.processes?.servo?.running;
  $('servo-target').disabled = busy;
  $('servo-target-hint').textContent = $('servo-target').value === 'watermelon_center' ?
    '重载后生效。用瓜框中心周围 7×7 有效深度定位。EIH 稳定悬停后，工具直线前伸至瓜框中心。' : $('servo-target').value === 'watermelon_cut' ?
    '重载后生效。显示瓜藤切点诊断，MoveJ 使用瓜框中心的深度。' :
    '重载监控后生效。沿用 ID42 位姿跟随与现有距离配置。';
  $('servo-target-hint').textContent += ` 当前监控目标：${state?.target_mode === 'watermelon_center' ? '西瓜框中心' : state?.target_mode === 'watermelon_cut' ? '西瓜切点' : 'ID42'}。`;
  const canStart = state?.arm_available && !follow?.enabled;
  const speed = $('servo-speed');
  if (!speedEdited) {
    speed.value = state?.speed_percent ?? 100;
    const profile = state?.motion_profile;
    $('servo-linear').value = profile?.linear_mm_s ?? 100;
    $('servo-angular').value = profile?.angular_deg_s ?? 30;
    $('servo-accel').value = profile?.joint_accel_rad_s2 ?? 0.5;
  }
  $('servo-accel').disabled = movej;
  $('servo-accel').title = movej ? '关节加速度设置用于 ServoJ，MoveJ 由控制器生成轨迹' : '';
  $('servo-speed-draft').textContent = `${speed.value}%`;
  const applied = values.speed?.percent;
  $('servo-speed-current').textContent = movejState ?
    `桥接已生效 ${fmt(applied, 0)}% · MoveJ SDK 速度 ${fmt(movejState.sdk_speed_percent, 2)}% · 线速度和角速度用于限制每段目标步长` :
    Number.isFinite(applied) ?
    `桥接已生效 ${fmt(applied, 0)}% · ${fmt(values.speed.effective_linear_mm_s, 1)} mm/s · ${fmt(values.speed.effective_angular_deg_s, 1)}°/s · 关节上限 ${fmt(values.speed.max_joint_speed_rad_s, 3)} rad/s · 加速度 ${fmt(values.speed.max_joint_accel_rad_s2, 2)} rad/s²` :
    `下次启动 ${fmt(state?.speed_percent ?? 100, 0)}%`;
  $('servo').querySelector('[data-action="speed"]').disabled = !state || busy ||
    (running && !state.speed_available);
  const actions = $('servo-actions');
  renderHTML(actions, `<button data-action="start-monitor">启动或重载监控</button>
    <button data-action="stop-monitor">结束监控</button>
    ${state?.allow_motion ? `<button class="primary" data-action="start-motion">${movej ? '开启 MoveJ 跟随' : '恢复持续伺服'}</button><button data-action="stop-motion">${movej ? '停止 MoveJ 运动' : '停止伺服'}</button>${movej ? (follow?.fault ? '<button data-action="recover-movej">清除指令报警并复位</button>' : '') : '<button data-action="harvest-cycle">执行一次采摘空跑（无DO）</button>'}` : '<span>只读模式</span>'}`);
  actions.querySelector('[data-action="start-monitor"]').disabled = !state || busy;
  actions.querySelector('[data-action="stop-monitor"]').disabled = !running || busy;
  const start = actions.querySelector('[data-action="start-motion"]');
  if (start) start.disabled = !running || busy || !canStart;
  const stop = actions.querySelector('[data-action="stop-motion"]');
  if (stop) stop.disabled = !running || busy || !state.arm_available;
  const recover = actions.querySelector('[data-action="recover-movej"]');
  if (recover) recover.disabled = !running || busy || !state.recovery_available || follow?.drive_armed || follow?.enabled;
  const cycleButton = actions.querySelector('[data-action="harvest-cycle"]');
  if (cycleButton) cycleButton.disabled = !running || busy || !follow?.enabled || state?.target_mode !== 'watermelon_cut' || !!harvest?.requested;
  const modes = {PLANNING_BLIND:'正在预检盲逼近路径', BLIND_APPROACH:'沿锁定方向盲逼近', CUT_DRY_RUN:'剪切空跑（无DO）',FOLLOWING_ETH: 'ETH 主相机跟随', FOLLOWING_EIH: 'EIH 主相机跟随', RETURNING_HOME: '双路丢失 · 正在复位',
    BRAKING_FOR_HOME: '双路丢失 · 正在减速', PREPARING_HOME: '双路丢失 · 正在检查复位路径',
    WAITING_TARGET: '持续伺服 · 等待目标', WAITING_COMMAND: '持续伺服 · 等待有效指令',
    MOVEJ_WAIT_WINDOW: 'MoveJ · 等待下一个 1 秒窗口', MOVEJ_PLANNING: 'MoveJ · 检查路径和关节目标',
    MOVEJ_MOVING: 'MoveJ · 正在执行单段', MOVEJ_HOVER: 'MoveJ · 已到悬停范围',
    MOVEJ_APPROACH: 'MoveL · 朝瓜框中心前伸', MOVEJ_RETRACT: 'MoveL · 沿接近路径退回',
    MOVEJ_RETURN_HOME: 'MoveJ · 正在复位',
    MOVEJ_CLEARING_ALARM: 'MoveJ · 等待控制器确认报警消失',
    MOVEJ_WAIT_IDLE: 'MoveJ · 等待控制器空闲',
    WAITING_LOCALIZATION: '等待定位节点', DISARMED: '运动已停止', READ_ONLY: '只读监控'};
  if (movej) {
    modes.WAITING_TARGET = 'MoveJ · 等待有效瓜框中心 XYZ';
    modes.WAITING_COMMAND = 'MoveJ · 路径预检暂停';
  }
  renderHTML('servo-mode', esc(robot.startsWith('FAULT') ? '伺服故障' : modes[robot] || robot));
  $('servo-mode').className = `badge ${robot.startsWith('FAULT') ? 'bad' :
    ['BRAKING_FOR_HOME', 'PREPARING_HOME', 'RETURNING_HOME', 'WAITING_COMMAND', 'MOVEJ_CLEARING_ALARM'].includes(robot) ? 'warn' : follow?.enabled ? 'good' : 'neutral'}`;
  const mode = values.localization || '等待定位状态';
  const agreement = values.agreement;
  const difference = agreement?.translation_mm;
  const consistent = Number.isFinite(difference) && difference <= agreement.agreement_mm &&
    (['xyz_cut','xyz_center'].includes(agreement.target_kind) || agreement.rotation_deg <= agreement.agreement_deg);
  const source = agreement?.source === 'eth' ? 'ETH 主相机' : agreement?.source === 'eih' ? 'EIH 主相机' : '';
  const reason = {
    waiting_eth: '等待 ETH 获取目标', eth_tracking: 'ETH 引导接近目标',
    waiting_eih: 'ETH 数据已超时，等待 EIH 捕获',
    eih_confirming: `EIH 近距确认 ${agreement?.handoff_count ?? 0} / ${agreement?.handoff_confirmations ?? 3}`,
    eih_tracking: 'EIH 主相机持续跟随', eih_lost: 'EIH 丢失或超距，短暂停留等待重新捕获',
    eth_primary: 'ETH 目标有效，优先跟随 ETH', eih_fallback: 'ETH 丢失，使用 EIH 目标继续跟随',
    eth_leading: 'ETH 当前主导，持续可见时保持主导权', eih_leading: 'EIH 当前主导，持续可见时保持主导权',
    both_lost: movej ? '双路没有有效目标，停止本段运动并等待重新捕获' : '双路没有有效目标，持续伺服将执行复位并等待重新捕获',
    waiting_tf: '相机已检测到目标，等待图像时刻的定位变换，保持等待并暂停复位',
    pair_mismatch: '同步双路位姿超差，暂停输出'
  }[agreement?.reason];
  const pairLabel = Number.isFinite(difference) ? (consistent ? '双路核对一致' : 'ETH 辅助核对存在偏差') :
    agreement?.pair_status === 'skew' ? '两路时间差超限' : '无同步双路观测';
  const pose = data => data ? pre({坐标系: data.frame, 位置_m: data.position_m, ...(['xyz_cut','xyz_center'].includes(agreement?.target_kind) && data === values.target ? {说明: 'XYZ点载体，四元数无测量意义'} : {四元数_xyzw: data.quaternion_xyzw})}) : '<p>等待有效位姿或位姿已超时。</p>';
  renderHTML('servo-state', `<div class="panel"><h3>定位来源与跟随</h3>
    ${movej ? `<p>Handoff · ETH 先引导，EIH 接管后跟随到本轮复位。</p>` : `${badge(mode, ['COARSE', 'FINE'].includes(mode) ? 'good' : mode === 'INCONSISTENT' ? 'bad' : 'warn')}
    ${source ? badge(source, 'good') : ''}
    ${badge(pairLabel, Number.isFinite(difference) ? consistent ? 'good' : 'warn' : 'neutral')}
    <p>${agreement?.selection_policy === 'first_seen' ? '先看到的相机先主导，主相机丢失后由仍有目标的相机接管' :
      agreement?.selection_policy === 'eth_primary' ? 'ETH 优先，ETH 丢失时 EIH 接管，双路偏差仅供观察' :
      agreement?.pair_enforced ? '启用了双路一致性阻断' : 'ETH 提供接近引导与辅助观测，EIH 接管后独立跟随'}</p>`}
    ${!movej && state?.target_mode === 'watermelon_cut' ? `<p>采摘状态：${esc(harvestLabels[harvest?.phase] || harvest?.phase || '未请求采摘')} · ${esc(readiness?.state || '等待视觉/悬停判定')} · 盲逼近 ${fmt(harvest?.progress_mm, 0)} / 100 mm</p>
      <p>TCP：法兰 +Z 200 mm；悬停距切点300 mm；空跑后盲走100 mm，名义上限100 mm/s，仍受Web倍率与速度/加速度限制。不触发DO，完成后复位并停止。</p>
      ${harvest?.last_event ? `<p>${esc(harvest.last_event)}</p>` : ''}` : ''}
    ${follow?.fault ? `<p class="notice bad">${esc(follow.fault)}</p>` : ''}
    ${Number.isFinite(follow?.localization_age_s) ? `<p>定位心跳年龄 ${fmt(follow.localization_age_s*1000, 0)} ms / 超时门槛 ${fmt(follow.localization_timeout_s*1000, 0)} ms</p>` : ''}
    ${movejState ? `<p>${esc(movejState.role?.toUpperCase() || '等待主相机')} · 取样周期 ${fmt(movejState.interval_s, 0)} s · XYZ 帧龄 ${fmt(movejState.sample_age_ms, 0)} ms · MoveJ ${fmt(movejState.sent, 0)} 段 · MoveL ${fmt(movejState.linear_sent, 0)} 段 · 完成 ${fmt(movejState.cycles, 0)} 轮</p>
      <p>法兰 +Z 随目标规划。EIH 法兰距瓜框中心 ${fmt(movejState.eih_hover_mm, 0)} mm 悬停，持续 2 秒 XY 位移 ≤ 50 mm 后，直线前伸约 30 mm 至瓜框中心，再退回并复位。</p>
      ${Number.isFinite(movejState.hover_s) ? `<p>EIH 已在悬停范围 ${fmt(Math.min(movejState.hover_s, 2), 1)} / 2.0 秒</p>` : ''}
      ${Number.isFinite(movejState.final_tip_error_mm) ? `<p>前伸完成时，估算 TCP 至所用瓜框中心 ${fmt(movejState.final_tip_error_mm, 1)} mm</p>` : ''}` : ''}
    ${!movej && Number.isFinite(timing?.period_ms) ? `<p>状态读取 ${fmt(timing.read_ms, 1)} ms · 控制锁等待 ${fmt(timing.control_lock_wait_ms, 1)} ms · 指令间隔 ${fmt(timing.command_gap_ms, 1)} ms / 门槛 ${fmt(timing.timeout_ms, 0)} ms · 控制周期 ${fmt(timing.period_ms, 1)} ms · 循环耗时 ${fmt(timing.work_ms, 1)} ms · ServoJ 调用 ${fmt(timing.servoj_ms, 1)} ms · 使能 ${fmt(timing.enable_ms, 1)} ms${follow?.fault_timing ? '（故障时记录）' : ''}</p>` : ''}
    ${follow?.reason ? (movej ? `<p class="notice warn" role="status">${movejState?.phase === 'FOLLOW' && !movejState?.recovering ? '本次路径未通过，停住并等待下一个有效 XYZ。' : '当前阶段路径未通过，机械臂保持停止。'} ${esc(follow.reason)}</p>` : `<p>${esc(follow.reason)}</p>`) : ''}
    ${follow?.enabled && !movej ? `<p>双路丢失复位角度 ${esc((follow.home_joint_deg || [90, -110, 110, -180, -90, 0]).map(v => `${fmt(v, 0)}°`).join('、'))}。复位完成后等待并自动恢复跟随。</p>` : ''}
    ${movej ? '' : ['BLIND_APPROACH','CUT_DRY_RUN','RETURN_HOME'].includes(harvest?.phase) ? '<p>目标已锁定，预期视觉丢失不提前复位；定位心跳和控制保护继续生效。</p>' : reason ? `<p>${esc(reason)}</p>` : ''}
    ${movej ? '' : roles.map(role => {
      const camera = agreement?.cameras?.[role];
      if (!camera) return '';
      const status = camera.localized ? '目标定位可用' : camera.visible ? '已检测到目标，等待定位变换' : '未收到有效目标';
      return `<p>${role.toUpperCase()}：${esc(status)} · TF ${camera.tf_ready ? '可用' : '缺失'}${camera.error ? `<br>${esc(camera.error)}` : ''}</p>`;
    }).join('')}
    ${agreement?.sway ? roles.map(role => {
      const motion = agreement.sway[role];
      return motion ? `<p>${role.toUpperCase()}：${motion.tracking_ready ? '平滑跟随可用' : '累计三维测量中'} · ${motion.visual_still ? '视觉已平稳' : '等待视觉平稳'} · 原始摆幅 ${fmt(motion.span_mm)} / ${fmt(motion.still_span_mm)} mm · 趋势 ${fmt(motion.trend_mm_s)} mm/s · 窗口 ${fmt(motion.window_s, 2)} s</p>` : '';
    }).join('') : ''}
    <p>辅助位置差 ${fmt(difference)} mm（参考 ${fmt(agreement?.agreement_mm)} mm） · ${['xyz_cut','xyz_center'].includes(agreement?.target_kind) ? 'XYZ 模式：不比较模型姿态' : `姿态差 ${fmt(agreement?.rotation_deg)}°（参考 ${fmt(agreement?.agreement_deg)}°）`} · 305 距离 ${fmt(agreement?.eih_distance_m)} m</p>
    <p>配对时间差 ${fmt(agreement?.pair_skew_s, 3)} / ${fmt(agreement?.max_skew_s, 3)} s · 观测时效门槛 ${fmt(agreement?.max_age_s)} s</p>
    <p>305 检测 ${esc(values.eih_detector || '等待')} · 335 检测 ${esc(values.eth_detector || '等待')}</p>
    ${['xyz_cut','xyz_center'].includes(agreement?.target_kind) ? roles.map(role => {
      const cut = values[`${role}_cut`];
      return `<p>${role.toUpperCase()} ${agreement?.target_kind === 'xyz_center' ? '框中心表面点' : '切点'}相机坐标：${cut?.visible && cut.point && state.ros_now-cut.stamp_ns*1e-9 <= .3 ? cut.point.map(v => fmt(v*1000)).join(' / ')+' mm' : '无有效实测点'}${Number.isFinite(cut?.inference_ms) ? ` · 推理 ${fmt(cut.inference_ms, 0)} ms` : ''}</p>`;
    }).join('') : ''}
    <p>伺服 ${esc(values.servo || '等待状态')} · 机器人 ${esc(robot)}</p></div>
    <div class="grid"><div class="panel"><h3>定位目标</h3>${pose(values.target)}</div><div class="panel"><h3>下一步法兰目标</h3>${pose(values.next_flange)}</div></div>`);
}
// 只刷新当前视图，并更新共用的备用命令区和按钮可用性。
function render() {
  if (state && view === 'overview') renderOverview();
  $('overview').querySelector('[data-action="start-cameras"]').disabled = !state || busy || !!state.processes?.servo?.running;
  if (kinds.includes(view)) renderWizard(view);
  if (view === 'servo') renderServo();
  if (view === 'diagnostics') renderHTML('process-logs', Object.entries(state?.processes || {}).map(([name, proc]) =>
    `<button data-action="process-log" data-name="${esc(name)}">${esc(name)} · ${proc.running ? '已启动' : `退出 ${proc.exit_code}`} · 查看日志</button>`).join(''));
  renderHTML('commands', state ? commandCards({...state.commands,
    '设置当前 ROS 域': `export ROS_DOMAIN_ID=${state.domain.match(/^\d+$/) ? state.domain : '99'}`}, 'shared') : '<p>等待后端连接。</p>');
}
let polling = false;
// 同一时刻只发一次状态请求；若等待期间选择已变，丢弃旧响应避免覆盖新选择。
async function refreshState() {
  if (polling) return;
  polling = true;
  try {
    const query = {...selected};
    const data = await api(path('state', query));
    if (JSON.stringify(query) !== JSON.stringify(selected)) return;
    state = data;
    token = state.token;
    $('connection').textContent = '后端已连接';
    $('connection').className = 'badge good';
    $('domain').textContent = `ROS 域 ${state.domain}`;
    if (!refreshedPage) {
      refreshedPage = true;
      void api(path('page'), {}).catch(() => {});
    }
  } catch (err) {
    if (err.message.includes('标定文件不属于')) {
      selected = {};
      localStorage.removeItem('vservo-calibration');
    }
    state = null;
    if (wizard.result?.success) wizard.result = null;
    $('connection').textContent = '后端连接中断';
    $('connection').className = 'badge bad';
    if (view === 'overview') {
      for (const id of ['workflow', 'files', 'overview-cameras']) renderHTML(id, '<p>等待后端重新连接。</p>');
    }
  } finally {
    polling = false;
    render();
  }
}
// 切换视图或断流时释放 blob URL、清空旧画面并显示原因，防止陈旧画面看似实时。
function clearImage(box, reason) {
  const img = box.querySelector('img');
  if (urls.has(img)) {
    URL.revokeObjectURL(urls.get(img));
    urls.delete(img);
  }
  img.removeAttribute('src');
  img.hidden = true;
  const placeholder = box.querySelector('span');
  placeholder.textContent = reason;
  placeholder.hidden = false;
}
// 按角色和 raw/overlay/servo 变体请求 JPEG；响应到来后再次核对视图，过期响应不显示。
async function loadImage(box) {
  const {camera, variant} = box.dataset;
  try {
    if (!state?.cameras?.[camera]?.online) throw Error('相机离线或图像超时');
    const response = await fetch(path('image', {role: camera, variant}), {cache: 'no-store', signal: AbortSignal.timeout(2000)});
    if (!response.ok) throw Error('等待新图像');
    const blob = await response.blob();
    if (box.closest('[hidden]') || box.dataset.camera !== camera || box.dataset.variant !== variant) return;
    const img = box.querySelector('img');
    const url = URL.createObjectURL(blob);
    const previous = urls.get(img);
    urls.set(img, url);
    img.src = url;
    img.hidden = false;
    box.querySelector('span').hidden = true;
    if (previous) URL.revokeObjectURL(previous);
  } catch (err) {
    if (!box.closest('[hidden]') && box.dataset.camera === camera && box.dataset.variant === variant) clearImage(box, err.message);
  }
}
// 并行更新当前视图画面，本轮结束后等 250 ms 再请求；此频率不改变相机或伺服周期。
async function imageLoop() {
  await Promise.all([...$(view).querySelectorAll('.viewport')].map(loadImage));
  setTimeout(imageLoop, 250);
}
// 切换页面，必要时重置向导，清理隐藏画面并加载对应列表。
function show(next, role, purpose) {
  if (kinds.includes(next) && (view !== next || role || purpose)) {
    wizard = {role: role || 'eih', purpose: purpose || 'train', session: null, confirmed: new Set(), result: null,
      boardProfile: role === 'eth' && next === 'handeye' ? 'compact' : 'a4'};
  }
  for (const element of document.querySelectorAll('.view')) {
    element.hidden = element.id !== next;
    if (element.hidden) for (const box of element.querySelectorAll('.viewport')) clearImage(box, '等待图像');
  }
  for (const button of document.querySelectorAll('nav [data-view]')) {
    if (button.dataset.view === next) button.setAttribute('aria-current', 'page');
    else button.removeAttribute('aria-current');
  }
  view = next;
  if (next === 'sessions') void refreshSessions().catch(e => notice(e.message, 'bad'));
  if (next === 'reports') void refreshReports().catch(e => notice(e.message, 'bad'));
  if (next === 'diagnostics') void refreshLogs().catch(e => notice(e.message, 'bad'));
  render();
}
// 刷新会话列表，保留所选项或定位新会话，再加载明细。
async function refreshSessions(focus) {
  const names = await api(path('sessions'));
  const list = $('session-list');
  const old = focus || list.value;
  list.replaceChildren(...names.map(name => new Option(name, name)));
  if (names.includes(old)) list.value = old;
  await loadSession(list.value);
}
// 展示样本缩略图与人工重采标记；标记只记录原因，不自动删原始数据。
async function loadSession(name) {
  gallery = name ? await api(path('session', {name})) : null;
  if (!gallery) {
    renderHTML('session-detail', '<p>暂无会话。</p>');
    return;
  }
  renderHTML('session-detail', `<p>${esc(gallery.role || gallery.plan?.role || '—')} · ${esc(gallery.mode || gallery.plan?.kind || '—')} · ${gallery.samples.length} 个样本</p>
    ${gallery.plan ? '<button data-action="resume">打开会话操作页</button>' : ''}
    <div class="gallery">${gallery.samples.slice(-120).map(s =>
      `<div class="sample"><img loading="lazy" alt="${esc(s.filename)}" src="${esc(path('sample', {name, filename: s.filename}))}">
      <p>${esc(s.filename)} · ${s.corners} 角点 · RMS ${fmt(s.reprojection_px)} px</p>
      ${s.resample ? `<p class="warn notice">${esc(s.resample)}</p>` : ''}
      <button data-action="mark" data-file="${esc(s.filename)}" data-marked="${!!s.resample}">${s.resample ? '取消标记' : '标记重采'}</button></div>`).join('')}</div>`);
}
// 刷新验证报告列表并尽量保留选择。
async function refreshReports() {
  const names = await api(path('reports'));
  const list = $('report-list');
  const old = list.value;
  list.replaceChildren(...names.map(name => new Option(name, name)));
  if (names.includes(old)) list.value = old;
  await loadReport(list.value);
}
// 分别展示报告 passed 与脚本退出码；无退出文件时明确显示推断值。
async function loadReport(name) {
  const report = name ? await api(path('report', {name})) : null;
  renderHTML('report-detail', report ?
    `<p>${badge(report.data?.passed === true ? '通过' : report.data?.passed === false ? '未通过' : '无通过结论',
      report.data?.passed === true ? 'good' : 'warn')} 退出码 ${esc(report.exit_code ?? (report.inferred_code === null ? '未记录' : `${report.inferred_code}（按报告推断）`))}</p>
      ${report.data ? `<a href="${esc(path('report', {name, download: 1}))}" download="${esc(name.split('/').pop())}">下载 JSON</a>${pre(report.data)}` : '<p>脚本没有生成报告，请查看终端错误输出。</p>'}` :
    '<p>暂无报告。使用会话命令运行独立验证，或按操作手册运行定位精度脚本。</p>');
}
// 读取后端操作日志，所有字段经过转义后展示。
async function refreshLogs() {
  const rows = await api(path('logs'));
  renderHTML('logs', rows.map(r => `<div class="check-row"><code>${esc(r.time)} · ${esc(r.event)}</code><div>${esc(r.message)}</div></div>`).join(''));
}
// 优先使用 Clipboard API，失败时用临时文本域回退，并报告复制失败。
async function copyText(text) {
  try {
    await navigator.clipboard.writeText(text);
  } catch {
    const area = document.createElement('textarea');
    area.value = text;
    document.body.appendChild(area);
    area.select();
    const copied = document.execCommand('copy');
    area.remove();
    if (!copied) throw Error('浏览器未授权剪贴板，请手动复制命令。');
  }
  notice('命令已复制');
}
// 统一分发动作；busy 防止重复提交，调速一次提交四项并等待成功后清除草稿标记。
async function handleAction(button) {
  const action = button.dataset.action;
  const {role, purpose, session} = wizard;
  if (action === 'role' || action === 'purpose') {
    show(view, button.dataset.role || role, button.dataset.purpose || purpose);
  } else if (action === 'next') {
    if (purpose === 'check') show('overview');
    else show(view, role, 'check');
  } else if (action === 'new') {
    const active = wizard;
    const board_profile = active.boardProfile;
    const created = await api(path('session'), {role, kind: view, purpose, board_profile, selected: selected[keyFor(role, view)] || ''});
    active.session = created;
    active.result = null;
    active.confirmed.clear();
    notice(`已创建会话 ${created.name}`);
    render();
  } else if (['capture', 'solve', 'verify', 'start-calibration', 'start-cameras', 'start-monitor',
              'stop-monitor', 'start-motion', 'stop-motion', 'recover-movej', 'harvest-cycle', 'speed'].includes(action)) {
    if (busy) return;
    const active = wizard;
    const sessionAction = ['capture', 'solve', 'verify', 'start-calibration'].includes(action);
    busy = true;
    if (sessionAction) active.result = null;
    render();
    try {
      if (action === 'speed' && ['servo-linear', 'servo-angular', 'servo-accel'].some(id => !$(id).reportValidity()))
        throw Error('请填写范围内的速度和加速度');
      const result = await api(path(action), {name: session?.name, selected,
        target_id: action === 'start-monitor' ? $('servo-target').value : undefined,
        percent: action === 'speed' ? Number($('servo-speed').value) : undefined,
        linear_mm_s: action === 'speed' ? Number($('servo-linear').value) : undefined,
        angular_deg_s: action === 'speed' ? Number($('servo-angular').value) : undefined,
        joint_accel_rad_s2: action === 'speed' ? Number($('servo-accel').value) : undefined,
        confirmed: action === 'start-motion' || active.confirmed.size === checks.length});
      if (action === 'start-monitor' && result.success) {
        state.target_mode = result.target_id;
        state.motion_backend = result.motion_backend;
        targetModeEdited = false;
      }
      if (action === 'speed' && result.success) {
        state.speed_percent = result.percent;
        state.motion_profile = result.motion_profile;
        speedEdited = false;
      }
      if (sessionAction) active.result = result;
      notice(result.message, result.success ? 'good' : 'bad');
    } catch (err) {
      if (sessionAction) active.result = {success: false, message: err.message};
      throw err;
    } finally {
      busy = false;
      render();
      void refreshState();
    }
  } else if (action === 'adopt') {
    setSelected(role, view, button.dataset.file);
    notice('已选择新结果。重新启动采集或监控后生效。');
  } else if (action === 'samples') {
    show('sessions');
    await refreshSessions(session.name);
  } else if (action === 'resume') {
    const saved = gallery;
    show(saved.plan.kind, saved.plan.role, saved.plan.purpose);
    wizard.session = saved;
    render();
  } else if (action === 'mark') {
    const reason = button.dataset.marked === 'true' ? '' : window.prompt('重采原因', '角点质量不足或姿态需重采');
    if (reason === null) return;
    await api(path('resample'), {name: gallery.name, filename: button.dataset.file, reason});
    await loadSession(gallery.name);
  } else if (action === 'diagnose') {
    show('diagnostics');
    const rows = await api(path('diagnostics'), {selected});
    renderHTML('diagnostic-result', rows.map(r => `<div class="check-row"><strong>${esc(r.name)}</strong> ${badge(r.ok ? '通过' : '待排查', r.ok ? 'good' : 'warn')}<p>${esc(r.detail)}</p>${r.ok ? '' : `<p>${esc(r.hint)}</p>`}</div>`).join(''));
    await refreshLogs();
  } else if (action === 'process-log') {
    renderHTML('process-output', `<pre>${esc(await api(path('process-log', {name: button.dataset.name})))}</pre>`);
  } else if (action === 'logs') await refreshLogs();
  else if (action === 'refresh-sessions') await refreshSessions();
  else if (action === 'refresh-reports') await refreshReports();
}
// 事件委托让动态生成的按钮也能处理点击，异常统一显示提示。
document.addEventListener('click', async event => {
  const button = event.target.closest('button');
  if (!button) return;
  try {
    if (button.dataset.copy) await copyText(commandValues.get(button.dataset.copy));
    else if (button.dataset.view) show(button.dataset.view, button.dataset.role, button.dataset.purpose);
    else if (button.dataset.action) await handleAction(button);
  } catch (err) {
    notice(err.message, 'bad');
  }
});
// 处理标定文件/板规格选择、检查项和会话/报告选择变化。
document.addEventListener('change', event => {
  const input = event.target;
  if (input.id === 'servo-target') { targetModeEdited = true; renderServo(); }
  if (input.id === 'board-profile') wizard.boardProfile = input.value;
  const {selectRole, selectKind, check} = input.dataset;
  if (selectRole) setSelected(selectRole, selectKind, input.value);
  if (check !== undefined) {
    if (input.checked) wizard.confirmed.add(Number(check));
    else wizard.confirmed.delete(Number(check));
    render();
  }
  if (input.id === 'session-list') void loadSession(input.value).catch(err => notice(err.message, 'bad'));
  if (input.id === 'report-list') void loadReport(input.value).catch(err => notice(err.message, 'bad'));
});
// 用户编辑运动参数时置草稿标志，使下一轮状态渲染保留当前输入。
document.addEventListener('input', event => {
  if (['servo-speed', 'servo-linear', 'servo-angular', 'servo-accel'].includes(event.target.id)) {
    speedEdited = true;
    $('servo-speed-draft').textContent = `${$('servo-speed').value}%`;
  }
});
// 初始化向导、状态轮询和图像循环；状态每秒刷新，与图像更新分别调度。
for (const kind of kinds) buildWizard(kind);
void refreshState();
void imageLoop();
setInterval(refreshState, 1000);
})();
