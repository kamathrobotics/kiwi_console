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
└ Teleop | Navigate ─────────────────────────────────── monitor · volts · logo ────┘
```
The page shows only what the running stack offers.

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
