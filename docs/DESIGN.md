# Kiwi Console: design

## Look
Always dark, simple, finger-friendly, after duckdeck.kamathrobotics.com. The 3D view fills the screen. Cards float on it.
Red is for the e-stop and faults.

## Layout (1280×800)
```
┌ KIWI ─────────────── router · Connect · battery · E-STOP · Controls · full screen ┐
│ ▾ View                              mode / fault headline            ▾ Image     │
│   Follow | Top view                                                              │
│   LiDAR ToF / Depth RGBD / Map Costmaps          3D view                         │
│ ▾ Nav Controls                                                                   │
│   goal, cancel, send, waypoints                                            │
│   map status, Save map, Switch mode, Clear map        speed                      │
└ Teleop | Navigate ─────────────────────────────────── velocities · logo ────┘
```
The page shows only what the running stack offers. A reading that does not exist is not shown, not even as a dash.
The Kamath Robotics logo stays at the bottom right. Key bindings are only in the **Controls** dialog, which opens
on the list for the controls in hand. The header uses the Kiwi Console pixel wordmark in amber and cream, with a coral shadow. Narrow screens use the stacked icon.
The speeds are one line in the bottom bar, right aligned, left of the logo. The battery percentage and voltage share one box in the top bar. Orange marks only what is selected. While linked, the address and Disconnect wait behind a pill that shows the address. The mode buttons show the drive and map modes. A tag beside Connect marks the simulation. On narrower screens nothing in a bar is hidden: each bar takes a second line, and the panels move to fit. STOP floats above the logo, outside the bottom bar. The collision monitor shows on the robot's footprint ring (grey without a reading, green when clear). The arcs that face LiDAR points within 0.3 m turn amber (0.4 m while the monitor acts) and red within 0.22 m or on a stop. The eye button hides the panels for a clear view; the bars and STOP stay. All card titles have one style, and controls are at least 40 px high.

## Controls
The Steam Deck mapping is the robot's own `base_teleop.yaml`. The page publishes `sensor_msgs/Joy`; it does not
act on buttons itself. The **Controls** dialog lists the mapping and the keys (`src/keys.ts`), and the keys can change.

Touch: one finger turns the view, two fingers drag to shift and pinch to zoom.

## Code
Vite + TypeScript, no UI framework. The library gives the viewer, the camera panel and the ROS layer.

| File | Job |
|------|-----|
| `src/drive.ts` | Pure: key input to a clamped twist |
| `src/state.ts` | Pure: toggle state from service events, headline, router URL |
| `src/stack.ts` | What the running stack offers; hides the rest |
| `src/robot.ts` | ROS session: subscriptions, publishers, services, actions |
| `src/joy.ts` | Gamepad to `sensor_msgs/Joy` |
| `src/keys.ts` | Key and Deck mapping |
| `src/touch.ts` | Two-finger and right-drag view gestures |
| `src/attach.ts`, `src/viewer-worker.ts` | 3D view extras |
| `src/main.ts` | Viewer, camera, DOM wiring |

Router URL: `?router=ws://host:7582`, else the saved value, else the page's host (`kiwi` for localhost).
