/**
 * Gestures on the 3D view. Two fingers: drag to pan, pinch to zoom. Mouse: right-drag to pan. The viewer pans only with shift+drag and zooms with the
 * wheel, so two fingers are turned into those events. One finger is left alone (it turns the camera).
 */
export function twoFinger(canvas: HTMLElement) {
  const fingers = new Map<number, { x: number; y: number }>();
  const sent = new WeakSet<Event>();
  /** Set from the second finger until all are lifted: the viewer then sees only our events. */
  let gesture: { id: number; x: number; y: number; span: number } | undefined;

  const emit = (event: Event) => {
    sent.add(event);
    canvas.dispatchEvent(event);
  };
  const pan = (type: string, pointerId: number, at: { x: number; y: number }) =>
    emit(new PointerEvent(type, {
      pointerId, pointerType: 'mouse', clientX: at.x, clientY: at.y, button: 0,
      buttons: type === 'pointerup' ? 0 : 1, shiftKey: true, bubbles: true,
    }));
  const between = () => {
    const [a, b] = [...fingers.values()];
    return { x: (a!.x + b!.x) / 2, y: (a!.y + b!.y) / 2, span: Math.hypot(a!.x - b!.x, a!.y - b!.y) };
  };

  const handle = (e: PointerEvent) => {
    if (sent.has(e)) return;
    // Right-drag (two-finger click and drag on a Mac trackpad) moves the view; the viewer would zoom with it.
    // Only the press needs changing: the viewer keeps the drag it started.
    if (e.type === 'pointerdown' && e.pointerType === 'mouse' && e.button === 2 && e.target === canvas) {
      e.stopImmediatePropagation();
      pan('pointerdown', e.pointerId, { x: e.clientX, y: e.clientY });
      return;
    }
    if (e.pointerType !== 'touch') return;
    const known = fingers.has(e.pointerId);
    if (e.type === 'pointerdown' ? e.target !== canvas : !known) return;
    const ends = e.type === 'pointerup' || e.type === 'pointercancel';
    if (!ends) fingers.set(e.pointerId, { x: e.clientX, y: e.clientY });

    if (e.type === 'pointerdown' && fingers.size === 2 && !gesture) {
      const id = fingers.keys().next().value!;
      pan('pointerup', id, fingers.get(id)!); // ends the one-finger turn
      gesture = { id, ...between() };
      pan('pointerdown', id, gesture);
    }
    if (gesture) {
      e.stopImmediatePropagation();
      if (e.type === 'pointermove' && fingers.size === 2) {
        const now = between();
        pan('pointermove', gesture.id, now);
        // The viewer's wheel zoom is exponential: 1000 px of wheel is a factor of e, as is this pinch ratio.
        if (now.span > 0 && gesture.span > 0) {
          emit(new WheelEvent('wheel', { clientX: now.x, clientY: now.y, deltaY: 1000 * Math.log(gesture.span / now.span), bubbles: true, cancelable: true }));
        }
        gesture = { id: gesture.id, ...now };
      } else if (ends && fingers.size === 2) {
        pan('pointerup', gesture.id, gesture);
      }
    }
    if (ends) {
      fingers.delete(e.pointerId);
      if (!fingers.size) gesture = undefined;
    }
  };
  // On the window, in the capture phase: this runs before the viewer's own listeners on the canvas.
  for (const type of ['pointerdown', 'pointermove', 'pointerup', 'pointercancel'] as const) addEventListener(type, handle, true);
}
