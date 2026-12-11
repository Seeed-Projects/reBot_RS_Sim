import { startVisibleFrameLoop } from './visible-frame-loop.js';
import { loadPingpong } from './load-pingpong.js';
import { mountSceneNavigation } from './navigation.js';
import markup from './upstream/desktop.html?raw';
import style from './upstream/desktop.css?inline';

const host = document.createElement('div');
const root = host.attachShadow({ mode: 'open' });
root.innerHTML = `<style>${style}</style>${markup}`;
const byId = (id) => root.getElementById(id);
const viewport = byId('viewport');
const resetBtn = byId('reset');
const resetLabel = byId('reset-label');
const dropBtn = byId('drop-btn');
const dropLabel = byId('drop-label');
const status = byId('status');
const statusCode = byId('status-code');
const statusText = byId('status-text');
const hits = byId('hits');
const apex = byId('apex');
const best = byId('best');
const seconds = byId('seconds');
const fpsEl = byId('fps');
const osdClock = byId('osd-clock');
const hint = byId('hint');
const bootOverlay = byId('boot-overlay');
const bootMessage = byId('boot-message');
const bootBar = byId('boot-bar');
const errorEl = byId('error');
const brandSub = byId('brand-sub');
const langToggle = byId('lang-toggle');
const helpToggle = byId('help-toggle');
const helpPopover = byId('help-popover');
const helpClose = byId('help-close');
const viewButtons = Array.from(root.querySelectorAll('.view-btn'));

// Reset from the product toolbar also restores the original camera and closes help.
let resetSandbox = () => window.location.reload();
mountSceneNavigation(host, () => resetSandbox());

const I18N = {
  zh: {
    htmlLang: 'zh-CN',
    brandSub: '颠球仿真沙盒 · PPO v10 · 50 Hz',
    viewportLabel: '三维仿真视口。点击拍上方圆圈放置单球，按空格或回车在圆心放球，拖拽可旋转视角。',
    views: { default: '默认', side: '侧视', top: '俯视' },
    langButton: 'EN',
    langTitle: 'Switch to English',
    helpTitle: '操作说明',
    help: {
      click: '点击圆圈放置单球（再点会替换当前球）',
      space: '在圆心快速放置 / 替换单球',
      drag: '拖拽画面旋转视角 · 滚轮缩放',
      reset: '重置机械臂与本轮数据',
      view: '恢复默认视角',
    },
    stats: { hits: '击球', apex: '峰值', best: '最高', seconds: '时长' },
    dropIdle: '放球',
    dropActive: '重新放球',
    reset: '重置',
    hintIdle: '点击拍上方圆圈放置单球 · 空格在圆心放球 · 拖拽旋转视角',
    hintActive: '点击圆圈或按空格可随时放置新球（旧球自动消失）· R 重置',
    bootLoading: '正在载入 MuJoCo WASM 与机械臂网格…',
    bootFail: '启动阶段发生错误，未能初始化仿真环境。',
    errorText: '请使用支持 WebGL 2 的现代浏览器打开此页面，或刷新页面后重试。',
    phases: {
      loading: { code: 'BOOT', text: '正在初始化仿真' },
      ready: { code: 'READY', text: '等待放球' },
      falling: { code: 'DROP', text: '球体下落中' },
      bouncing: { code: 'LIVE', text: '策略颠球中' },
      finished: { code: 'DONE', text: '本轮结束 · 可继续放球' },
      error: { code: 'ERR', text: '仿真加载失败' },
    },
  },
  en: {
    htmlLang: 'en',
    brandSub: 'Bounce Sandbox · PPO v10 · 50 Hz',
    viewportLabel: '3D simulation viewport. Click the ring above the paddle to drop a ball, press Space or Enter for center, or drag to orbit.',
    views: { default: 'Default', side: 'Side', top: 'Top' },
    langButton: '中文',
    langTitle: '切换为中文',
    helpTitle: 'Controls',
    help: {
      click: 'Click ring to drop a ball (replaces active ball)',
      space: 'Drop or replace ball at ring center',
      drag: 'Drag to orbit camera · Scroll to zoom',
      reset: 'Reset arm and round stats',
      view: 'Reset camera view',
    },
    stats: { hits: 'Hits', apex: 'Apex', best: 'Best', seconds: 'Time' },
    dropIdle: 'Drop',
    dropActive: 'Re-drop',
    reset: 'Reset',
    hintIdle: 'Click ring above paddle to drop · Space for center · Drag to orbit',
    hintActive: 'Click ring or press Space anytime to replace ball · R to reset',
    bootLoading: 'Loading MuJoCo WASM and arm meshes…',
    bootFail: 'Initialization failed before simulation could start.',
    errorText: 'Please open this page in a browser with WebGL 2 support, or refresh and try again.',
    phases: {
      loading: { code: 'BOOT', text: 'Initializing sim' },
      ready: { code: 'READY', text: 'Ready to drop' },
      falling: { code: 'DROP', text: 'Ball falling' },
      bouncing: { code: 'LIVE', text: 'Policy bouncing' },
      finished: { code: 'DONE', text: 'Round ended · Drop again' },
      error: { code: 'ERR', text: 'Failed to load' },
    },
  },
};

function detectLanguage() {
  const param = new URLSearchParams(window.location.search).get('lang');
  if (param === 'en' || param === 'zh') return param;
  try {
    const saved = localStorage.getItem('rebot_lang');
    if (saved === 'en' || saved === 'zh') return saved;
  } catch { /* ignore storage restrictions */ }
  return 'zh';
}

let lang = detectLanguage();
let activePhase = 'loading';
let activeBall = false;

function applyLanguage() {
  const t = I18N[lang];
  host.lang = t.htmlLang;
  viewport.setAttribute('aria-label', t.viewportLabel);
  brandSub.textContent = t.brandSub;
  for (const button of viewButtons) {
    button.textContent = t.views[button.dataset.view];
  }
  langToggle.textContent = t.langButton;
  langToggle.title = t.langTitle;
  langToggle.setAttribute('aria-label', t.langTitle);
  langToggle.classList.toggle('is-active', lang === 'en');
  helpToggle.title = t.helpTitle;
  byId('help-click').textContent = t.help.click;
  byId('help-space').textContent = t.help.space;
  byId('help-drag').textContent = t.help.drag;
  byId('help-reset').textContent = t.help.reset;
  byId('help-view').textContent = t.help.view;
  byId('label-hits').textContent = t.stats.hits;
  byId('label-apex').textContent = t.stats.apex;
  byId('label-best').textContent = t.stats.best;
  byId('label-seconds').textContent = t.stats.seconds;
  resetLabel.textContent = t.reset;
  dropLabel.textContent = activeBall ? t.dropActive : t.dropIdle;
  hint.textContent = activeBall ? t.hintActive : t.hintIdle;

  const phaseMeta = t.phases[activePhase];
  statusCode.textContent = phaseMeta.code;
  statusText.textContent = phaseMeta.text;
  if (activePhase === 'loading') bootMessage.textContent = t.bootLoading;
  if (activePhase === 'error') {
    bootMessage.textContent = t.bootFail;
    errorEl.textContent = t.errorText;
  }
}

langToggle.addEventListener('click', () => {
  lang = lang === 'zh' ? 'en' : 'zh';
  try { localStorage.setItem('rebot_lang', lang); } catch { /* ignore */ }
  applyLanguage();
});

applyLanguage();

async function start() {
  bootMessage.textContent = I18N[lang].bootLoading;
  const { model, config, simulation, createView } = await loadPingpong();
  const view = createView(viewport, model, simulation, config);
  const { state, ball } = simulation;

  viewport.removeAttribute('aria-disabled');
  dropBtn.disabled = false;
  bootOverlay.classList.add('is-hidden');

  let lastFrame;
  let lastDisplay;
  let remaining = 0;
  let dirty = true;
  let pointerDownAt = null;
  let fpsFrames = 0;
  let fpsStamp = performance.now();

  function setHelpOpen(open) {
    helpPopover.hidden = !open;
    helpToggle.setAttribute('aria-expanded', String(open));
  }

  function selectView(name) {
    view.setPreset(name);
    for (const button of viewButtons) {
      button.classList.toggle('is-active', button.dataset.view === name);
    }
    dirty = true;
  }

  function updateDisplay() {
    if (status.dataset.phase !== state.phase) {
      activePhase = state.phase;
      activeBall = ball.active;
      const t = I18N[lang];
      const meta = t.phases[state.phase];
      status.dataset.phase = state.phase;
      statusCode.textContent = meta.code;
      statusText.textContent = meta.text;
      resetBtn.disabled = state.phase === 'ready' && state.bestApex === null;
      dropBtn.disabled = false;
      dropLabel.textContent = ball.active ? t.dropActive : t.dropIdle;
      hint.classList.toggle('is-quiet', ball.active);
      hint.textContent = ball.active ? t.hintActive : t.hintIdle;
    }
    const elapsed = state.seconds.toFixed(1);
    const display = `${state.phase}:${state.hits}:${state.apex}:${state.bestApex}:${elapsed}:${ball.active}`;
    if (lastDisplay === display) return;
    hits.textContent = state.hits;
    apex.textContent = state.apex === null ? '—' : (state.apex * 100).toFixed(1);
    best.textContent = state.bestApex === null ? '—' : (state.bestApex * 100).toFixed(1);
    seconds.textContent = elapsed;
    osdClock.textContent = `T+${elapsed.padStart(4, '0')}s`;
    lastDisplay = display;
  }

  function setAim(point) {
    view.setAim(point);
    dirty = true;
  }

  function triggerDrop(x, y) {
    if (simulation.release(x, y)) {
      dirty = true;
      updateDisplay();
    }
  }

  function triggerReset() {
    simulation.reset();
    remaining = 0;
    dirty = true;
    updateDisplay();
  }

  resetSandbox = () => {
    triggerReset();
    selectView('default');
    setHelpOpen(false);
    setAim(null);
  };

  viewport.addEventListener('pointerdown', (event) => {
    pointerDownAt = [event.clientX, event.clientY];
  });

  viewport.addEventListener('pointermove', (event) => {
    if (event.pointerType !== 'touch') setAim(view.aimAt(event.clientX, event.clientY));
  });

  viewport.addEventListener('pointerleave', () => setAim(null));

  viewport.addEventListener('click', (event) => {
    if (pointerDownAt) {
      const moved = Math.hypot(event.clientX - pointerDownAt[0], event.clientY - pointerDownAt[1]);
      pointerDownAt = null;
      if (moved > 5) return;
    }
    const point = view.aimAt(event.clientX, event.clientY);
    if (point) triggerDrop(...point);
  });

  window.addEventListener('keydown', (event) => {
    if (event.target.closest?.('.pingpong-nav')) return;
    if (event.metaKey || event.ctrlKey || event.altKey) return;
    if (event.key === 'Escape') {
      setHelpOpen(false);
      return;
    }
    if (event.key === '?' || (event.key === '/' && event.shiftKey)) {
      setHelpOpen(helpPopover.hidden);
      return;
    }
    if (event.key === 'r' || event.key === 'R') {
      if (!event.repeat) triggerReset();
      return;
    }
    if (event.key === 'v' || event.key === 'V') {
      if (!event.repeat) selectView('default');
      return;
    }
    if (event.key === 'Enter' || event.code === 'Space') {
      if (root.activeElement?.tagName === 'BUTTON' && root.activeElement !== dropBtn) return;
      event.preventDefault();
      if (!event.repeat) triggerDrop();
    }
  });

  dropBtn.addEventListener('click', () => triggerDrop());
  resetBtn.addEventListener('click', triggerReset);
  helpToggle.addEventListener('click', () => setHelpOpen(helpPopover.hidden));
  helpClose.addEventListener('click', () => setHelpOpen(false));
  for (const button of viewButtons) {
    button.addEventListener('click', () => selectView(button.dataset.view));
  }

  function frame(now) {
    remaining += Math.min(0.08, (now - (lastFrame ?? now)) / 1000);
    lastFrame = now;
    fpsFrames++;
    if (now - fpsStamp >= 500) {
      const rate = Math.round((fpsFrames * 1000) / (now - fpsStamp));
      fpsEl.textContent = `${rate} FPS`;
      fpsFrames = 0;
      fpsStamp = now;
    }

    const previousTime = simulation.data.time;
    while (remaining >= config.servoDt) {
      simulation.step();
      remaining -= config.servoDt;
    }
    const cameraMoved = view.stepCamera();
    updateDisplay();
    if (dirty || cameraMoved || previousTime !== simulation.data.time) {
      view.render();
      dirty = false;
    }
  }

  updateDisplay();
  startVisibleFrameLoop(viewport, frame, () => {
    lastFrame = undefined;
    remaining = 0;
    fpsFrames = 0;
    fpsStamp = performance.now();
  });
}

start().catch((failure) => {
  console.error('Bounce simulation initialization failed', failure);
  activePhase = 'error';
  status.dataset.phase = 'error';
  applyLanguage();
  bootBar.hidden = true;
  errorEl.hidden = false;
});
