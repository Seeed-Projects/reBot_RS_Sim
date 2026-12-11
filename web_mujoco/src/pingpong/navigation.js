import './style.css';
import { onLangChange, t } from '../i18n.js';
import { MODEL_VARIANTS, switchModelVariant } from '../model-variants.js';

export function mountSceneNavigation(content, onReset) {
  const variant = MODEL_VARIANTS[new URLSearchParams(location.search).get('variant')];
  const { labelKey, embedUrl } = variant;
  document.documentElement.dataset.modelVariant = variant.id;
  document.body.innerHTML = `<main class="pingpong-page">
    <nav class="pingpong-nav">
      <a href="?variant=arm" class="pingpong-brand">reBot</a>
      <select id="pingpong-variant"></select>
      <button type="button" id="pingpong-reset"></button>
      <a id="pingpong-original" target="_blank" rel="noopener noreferrer"></a>
    </nav>
  </main>`;

  const select = document.getElementById('pingpong-variant');
  const reset = document.getElementById('pingpong-reset');
  const original = document.getElementById('pingpong-original');
  document.querySelector('.pingpong-page').append(content);

  function translate() {
    if (content.tagName === 'IFRAME') content.title = t(labelKey);
    document.title = `reBot · ${t(labelKey)}`;
    select.setAttribute('aria-label', t('variant.aria'));
    select.replaceChildren(...Object.values(MODEL_VARIANTS).map(
      ({ labelKey, id }) => new Option(t(labelKey), id, false, id === variant.id)
    ));
    reset.textContent = t('btn.reset');
    original.textContent = t('pingpong.openOriginal');
  }
  translate();
  onLangChange(translate);
  select.addEventListener('change', () => switchModelVariant(select.value));
  reset.addEventListener('click', onReset);
  original.href = embedUrl;
}
