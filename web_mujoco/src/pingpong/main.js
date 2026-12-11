import { MODEL_VARIANTS } from '../model-variants.js';
import { mountSceneNavigation } from './navigation.js';

const frame = document.createElement('iframe');
frame.className = 'pingpong-sandbox';
frame.allowFullscreen = true;
const load = () => { frame.src = MODEL_VARIANTS.stack.embedUrl; };
mountSceneNavigation(frame, load);
load();
