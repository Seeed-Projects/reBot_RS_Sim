import { startVisibleFrameLoop } from './visible-frame-loop.js';
import { createSimulationClock } from '../simulation-clock.js';
import { createMobileControls } from '../mobile-controls.js';
import { t } from '../i18n.js';
import { loadPingpong } from './load-pingpong.js';

document.documentElement.dataset.modelVariant = 'pingpong';
document.body.innerHTML = '<main class="mobile-stage"><div id="bounce-view"></div><p class="mobile-load-status" role="status"></p></main>';
const status = document.querySelector('.mobile-load-status');
status.textContent = t('loading.title');
let simulation, view, clock;
let playing = false;

function start() {
  if (!simulation) return;
  if (!simulation.ball.visible) simulation.release();
  playing = true;
  clock.reset();
  controls.setState('running');
}
const controls = createMobileControls({
  metrics: [['hits', ''], ['apex', 'cm'], ['best', 'cm'], ['seconds', 's']],
  start,
  pause() { playing = false; clock.reset(); controls.setState('paused'); },
  reset() {
    playing = false;
    simulation.reset();
    controls.setState('idle');
    updateReadings();
    clock.reset();
    view.render();
  }
});

function updateReadings() {
  const { hits, apex, bestApex, seconds } = simulation.state;
  const cm = height => height == null ? null : Math.round(height * 100);
  controls.updateReadings({ hits, apex: cm(apex), best: cm(bestApex), seconds: seconds.toFixed(1) });
}

async function boot() {
  const scene = await loadPingpong();
  const { model, config, createView } = scene;
  simulation = scene.simulation;
  const viewport = document.querySelector('#bounce-view');
  view = createView(viewport, model, simulation, config);
  clock = createSimulationClock(config.servoDt, { maxFrameSeconds: .08 });
  status.hidden = true;
  start();
  let lastReading = -Infinity;
  function draw(now) {
    const steps = clock.steps(now, { paused: !playing });
    for (let i = 0; i < steps; i++) simulation.step();
    if (playing && simulation.state.phase === 'finished' && !simulation.ball.visible) {
      playing = false;
      controls.setState('idle');
    }
    if (steps && (now - lastReading >= 100 || !playing)) {
      updateReadings();
      lastReading = now;
    }
    if (view.stepCamera() || steps) view.render();
  }
  startVisibleFrameLoop(viewport, draw, () => clock.reset());
}
boot().catch(error => {
  status.textContent = t('status.fail', { error: error.message });
  controls.setState('error');
});
