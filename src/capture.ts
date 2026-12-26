// Photos and videos of the camera panel. The browser makes the files; the robot stores nothing.

/** `kiwi_2026-12-26_14-05-09.jpg`, in local time. */
export function fileName(extension: string, at = new Date()) {
  const local = new Date(at.getTime() - at.getTimezoneOffset() * 60_000).toISOString();
  return `kiwi_${local.slice(0, 19).replace('T', '_').replaceAll(':', '-')}.${extension}`;
}

/** `onChange` runs when a recording starts or stops, so the camera stays subscribed for it. */
export function startCapture(canvas: HTMLCanvasElement, save: (blob: Blob, name: string) => void, onChange: () => void) {
  const snap = document.getElementById('snap') as HTMLButtonElement;
  const rec = document.getElementById('rec') as HTMLButtonElement;
  const badge = document.getElementById('recBadge')!;
  const flash = document.getElementById('flash')!;
  let recorder: MediaRecorder | undefined;

  snap.addEventListener('click', () => {
    const name = fileName('jpg');
    canvas.toBlob((blob) => blob && save(blob, name), 'image/jpeg', 0.95);
    flash.classList.remove('on');
    void flash.offsetWidth; // restarts the animation
    flash.classList.add('on');
  });

  function record() {
    // MP4 where the browser can write it; else WebM.
    const type = ['video/mp4', 'video/webm'].find((t) => MediaRecorder.isTypeSupported(t)) ?? '';
    const running = new MediaRecorder(canvas.captureStream(), { mimeType: type });
    const chunks: Blob[] = [];
    const started = Date.now();
    const tick = () => {
      const s = Math.floor((Date.now() - started) / 1000);
      badge.textContent = `REC ${Math.floor(s / 60)}:${String(s % 60).padStart(2, '0')}`;
    };
    const timer = setInterval(tick, 500);
    running.ondataavailable = (event) => event.data.size && chunks.push(event.data);
    running.onstop = () => {
      clearInterval(timer);
      if (chunks.length) save(new Blob(chunks, { type: running.mimeType }), fileName(running.mimeType.includes('mp4') ? 'mp4' : 'webm'));
    };
    running.start(1000);
    tick();
    return running;
  }

  rec.addEventListener('click', () => {
    if (recorder) {
      recorder.stop();
      recorder = undefined;
    } else recorder = record();
    badge.hidden = !recorder;
    rec.ariaPressed = String(!!recorder);
    rec.title = recorder ? 'Stop recording' : 'Record video';
    rec.ariaLabel = rec.title;
    onChange();
  });

  return {
    get recording() {
      return !!recorder;
    },
    /** A frame is on the canvas: there is something to capture. */
    ready() {
      snap.disabled = rec.disabled = false;
    },
  };
}
