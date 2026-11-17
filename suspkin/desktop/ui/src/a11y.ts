// Keyboard access for rows and faces that are not buttons (tree rows, finding rows, area rows, the view cube):
// Tab reaches them, Enter or Space activates them, the arrow keys move between rows of the same list.

/** Move the focus to the previous or next element matching ``selector`` inside the closest ``container``. */
export function moveFocus(e: KeyboardEvent, container: string, selector: string): boolean {
  if (e.key !== 'ArrowDown' && e.key !== 'ArrowUp') return false;
  const el = e.currentTarget as HTMLElement;
  const box = el.closest(container);
  if (!box) return false;
  const all = Array.from(box.querySelectorAll<HTMLElement>(selector));
  const i = all.indexOf(el);
  const next = all[i + (e.key === 'ArrowDown' ? 1 : -1)];
  e.preventDefault();
  next?.focus();
  return true;
}

/** Props that make an element focusable and activated by Enter or Space (``more`` handles other keys first). */
export function activates(fn: (() => void) | undefined, more?: (e: KeyboardEvent) => boolean) {
  return {
    tabIndex: 0,
    onKeyDown: (e: KeyboardEvent) => {
      if (e.target !== e.currentTarget) return;           // a button inside the row handles its own keys
      if (more?.(e)) return;
      if ((e.key === 'Enter' || e.key === ' ') && fn) { e.preventDefault(); fn(); }
    },
  };
}
