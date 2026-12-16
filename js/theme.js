(() => {
  const root = document.documentElement;
  // Apply the saved choice before the stylesheet loads.
  try {
    root.classList.toggle('dark', localStorage.getItem('theme') === 'dark');
  } catch {
    // Storage may be unavailable in private browsing.
  }

  document.addEventListener('DOMContentLoaded', () => {
    const button = document.getElementById('theme');
    function swapTheme() {
      const dark = root.classList.toggle('dark');
      try {
        localStorage.setItem('theme', dark ? 'dark' : 'light');
      } catch {
        // The current page still switches themes.
      }
    }

    const reducedMotion = matchMedia('(prefers-reduced-motion: reduce)');
    button.addEventListener('click', () => {
      if (!document.startViewTransition || reducedMotion.matches) {
        swapTheme();
        return;
      }

      const rect = button.getBoundingClientRect();
      const x = rect.left + rect.width / 2;
      const y = rect.top + rect.height / 2;
      const radius = Math.hypot(Math.max(x, innerWidth - x), Math.max(y, innerHeight - y));
      root.style.setProperty('--theme-origin', `${x}px ${y}px`);
      root.style.setProperty('--theme-radius', `${Math.ceil(radius)}px`);
      document.startViewTransition(swapTheme);
    });
  });
})();
