import { loadMujocoModule, loadRsScene } from '../load-model.js';
import { fetchModelResource } from '../model-download.js';
import { createSimulation } from './upstream/simulation.js';
import config from './config.json';
import actorUrl from './actor.bin?url';

export async function loadPingpong() {
  const controller = new AbortController();
  const { signal } = controller;
  const cancel = () => controller.abort();
  window.addEventListener('pagehide', cancel, { once: true });
  try {
    const [scene, weights, { createView }] = await Promise.all([
      loadRsScene(loadMujocoModule(), undefined, { sceneXml: 'rs_pingpong_scene.xml', signal }),
      fetchModelResource(actorUrl, { signal }),
      import('./upstream/view.js')
    ]);
    const { mujoco, model, data } = scene;
    const simulation = createSimulation(mujoco, model, config, new Float32Array(weights.buffer), data);
    return { model, config, simulation, createView };
  } finally {
    cancel();
    window.removeEventListener('pagehide', cancel);
  }
}
