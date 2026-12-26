// The robot's namespace, as `lekiwi.launch.py namespace:=robot1` applies it: every name moves under
// /robot1/, and every TF frame gets robot1/. `/tf` and `/tf_static` stay shared by all robots.

let ns = '';
export const namespace = () => ns;
export const setNamespace = (next: string) => void (ns = next);
export const topic = (name: string) => (ns ? `/${ns}${name}` : name);
export const frame = (name: string) => (ns ? `${ns}/${name}` : name);

const namespacesOf = (services: string[], service: string): string[] =>
  services.flatMap((name) => new RegExp(`^(?:/(.+))?/${service}$`).exec(name)?.slice(1).map((n) => n ?? '') ?? []).sort();

/** The namespaces of the robots in the graph ('' for one without), each known by its e-stop service.
 * With the stack off there is no e-stop, so the launch managers say which robots there are. */
export const robotsIn = (services: Iterable<string>): string[] => {
  const all = [...services];
  const running = namespacesOf(all, 'emergency_stop');
  return running.length ? running : namespacesOf(all, 'launch_manager/stop');
};

/** The robot to drive: the chosen one, else the only one. Several and no choice: none, so nothing moves by mistake. */
export const pick = (robots: string[], chosen: string | null): string =>
  chosen !== null && robots.includes(chosen) ? chosen : robots.length === 1 ? robots[0]! : (chosen ?? '');
