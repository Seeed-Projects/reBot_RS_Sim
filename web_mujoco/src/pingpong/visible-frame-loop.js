// The product page preloads this scene. Advance it only when the player is on screen.
export function startVisibleFrameLoop(element, draw, resetClock) {
  let visible = !('IntersectionObserver' in window);
  let frameId = null;

  function frame(now) {
    draw(now);
    frameId = requestAnimationFrame(frame);
  }

  function update() {
    if (visible && !document.hidden) {
      if (frameId === null) {
        resetClock();
        frameId = requestAnimationFrame(frame);
      }
    } else {
      cancelAnimationFrame(frameId);
      frameId = null;
    }
  }

  if (!visible) {
    const observer = new IntersectionObserver(entries => {
      visible = entries[entries.length - 1].isIntersecting;
      update();
    });
    observer.observe(element);
  }
  document.addEventListener('visibilitychange', update);
  update();
}
