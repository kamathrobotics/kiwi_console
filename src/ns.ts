// The robot's namespace, as `lekiwi.launch.py namespace:=robot1` applies it: every name moves under
// /robot1/, and every TF frame gets robot1/. `/tf` and `/tf_static` stay shared by all robots.

let ns = '';
export const namespace = () => ns;
export const setNamespace = (next: string) => void (ns = next);
export const topic = (name: string) => (ns ? `/${ns}${name}` : name);
export const frame = (name: string) => (ns ? `${ns}/${name}` : name);

/** The namespaces of the robots in the graph ('' for one without), each known by its e-stop service. */
export const robotsIn = (services: Iterable<string>): string[] =>
  [...services].flatMap((name) => /^(?:\/(.+))?\/emergency_stop$/.exec(name)?.slice(1).map((n) => n ?? '') ?? []).sort();

/** The robot to drive: the chosen one, else the only one. Several and no choice: none, so nothing moves by mistake. */
export const pick = (robots: string[], chosen: string | null): string =>
  chosen !== null && robots.includes(chosen) ? chosen : robots.length === 1 ? robots[0]! : (chosen ?? '');
