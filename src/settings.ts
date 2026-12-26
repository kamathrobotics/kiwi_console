// The controls dialog: the Steam Deck's fixed mapping, and the keys, which the operator can change.
import { ACTIONS, GROUPS, actionFor, defaultKeys, keyName, loadKeys, type Action } from './keys.ts';

const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
const HELP = 'Tap a box, then press the new key';

export function createSettings() {
  const dialog = $<HTMLDialogElement>('settings');
  let keys = loadKeys(localStorage.getItem('keys'));
  // A box is what one row changes: one action, or a group whose keys are asked for one by one.
  type Box = { what: string; ids: readonly Action[] };
  const grouped = new Set(GROUPS.flatMap(([, , ids]) => ids));
  const boxes: Box[] = [
    ...GROUPS.map(([what, , ids]) => ({ what, ids })),
    ...ACTIONS.filter(([id]) => !grouped.has(id)).map(([id, what]) => ({ what, ids: [id] })),
  ];
  let pending: { box: Box; got: string[] } | undefined;

  const say = (text: string) => ($('bindNote').textContent = text);
  const ask = () => {
    const { box, got } = pending!;
    say(`Press a key${box.ids.length > 1 ? ` ${got.length + 1}/${box.ids.length}` : ''} for ${box.what} · Esc to cancel`);
  };
  const row = (name: string, what: string, box?: Box) => {
    const item = document.createElement(box ? 'button' : 'div');
    item.className = box && pending?.box === box ? 'row binding' : 'row';
    item.append(Object.assign(document.createElement('b'), { textContent: name }), what);
    if (box) item.addEventListener('click', () => ((pending = { box, got: [] }), ask(), draw()));
    return item;
  };
  function draw() {
    $('keyMap').replaceChildren(...boxes.map((box) => row(box.ids.map((id) => keyName(keys[id])).join('/'), box.what, box)));
    $('deckMap').replaceChildren(
      row('L1', 'Hold to drive'),
      ...GROUPS.map(([what, stick]) => row(stick, what)),
      ...ACTIONS.filter((a) => a[3]).map(([, what, , deck]) => row(deck, what)),
    );
  }
  const done = (text = HELP) => ((pending = undefined), say(text), draw());

  // In the capture phase, so the key that is being bound does nothing else.
  addEventListener('keydown', (event) => {
    if (!pending || !dialog.open) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    const { box, got } = pending;
    const key = event.key.toLowerCase();
    if (key === 'escape' && box.ids[0] !== 'stop') return void done();
    if (event.repeat || /^(control|meta|alt|shift|tab|enter|f\d+)$/.test(key)) return;
    const owner = actionFor(keys, key);
    if (owner && !box.ids.includes(owner)) return say(`${keyName(key)} is already used by ${ACTIONS.find((a) => a[0] === owner)![1]}`), undefined;
    if (got.includes(key)) return say(`${keyName(key)} is already used in this box`), undefined;
    got.push(key);
    if (got.length < box.ids.length) return ask();
    // Saved only when the box is complete, so a cancel never leaves two actions on one key.
    box.ids.forEach((id, i) => (keys[id] = got[i]!));
    localStorage.setItem('keys', JSON.stringify(keys));
    done();
  }, true);

  for (const tab of dialog.querySelectorAll<HTMLButtonElement>('[data-tab]')) {
    tab.addEventListener('click', () => {
      dialog.dataset.tab = tab.dataset.tab;
      for (const other of dialog.querySelectorAll<HTMLButtonElement>('[data-tab]')) other.ariaPressed = String(other === tab);
      done();
    });
  }
  $('resetKeys').addEventListener('click', () => {
    keys = defaultKeys();
    localStorage.removeItem('keys');
    done('Default keys restored');
  });
  dialog.addEventListener('close', () => done());
  $('controls').addEventListener('click', () => {
    // The list for the controls in hand: the Deck's (or a gamepad's), else the keyboard's.
    const tab = navigator.getGamepads().some(Boolean) ? 'deck' : 'keys';
    dialog.querySelector<HTMLButtonElement>(`button[data-tab="${tab}"]`)!.click();
    dialog.showModal();
  });

  return { keys: () => keys, open: () => dialog.open };
}
