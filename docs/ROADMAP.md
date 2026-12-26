# Kiwi Console: roadmap and plan

Each phase ends with a test. The next phase starts only when it passes.

| Phase | Content | Test |
|-------|---------|------|
| 0 | WebSocket router on Kiwi, bringup | Port answers over the tailnet |
| 1 | Connect; battery, speed, monitor, mode, e-stop state | Values match the robot |
| 2 | Map, robot model, scan, plan, camera | Screenshot at 1280×800 |
| 3 | Teleop, deadman, e-stop, mode switch | Unit tests; twist seen on a scratch topic, robot still |
| 4 | Goals, initial pose, waypoints, map save | Non-motion calls live; motion only with the owner present |
| 5 | Local review | Owner tries it on laptop and Steam Deck |
| 6 | Publish to Cloudflare (after review) | See below |

## Status (2026-12-24)
Phases 0 to 5 are built. The owner reviews on the laptop.

Not yet tested:
- On the robot: the mode switch with the forced slam_toolbox stop, Save map over the current map, Clear map,
  Reload map and the map status line.
- On the Steam Deck: L5, R5 and the touch gestures.
- The charger status with the charger unplugged.

## Phase 6: what Cloudflare needs
An HTTPS page cannot open `ws://`. Kiwi needs a TLS front for the router, for example:

```bash
sudo tailscale serve --bg --https=7583 http://127.0.0.1:7582
```

The page then uses `?router=wss://<Kiwi tailnet name>:7583`. Only devices on the tailnet can connect.
Do not put the tailnet name in the built files. Chrome may ask to allow local network access.

## Later
Run the router and page as systemd services; arm teleop; PWA install.

## Name ideas
The title stays **KIWI** for now. Nobody has checked if other projects use these names.

| Name | Idea |
|------|------|
| Kiwi Deck (suggested) | Matches Duck Deck and the Steam Deck; sets a "robot name + Deck" pattern |
| Kiwi Cockpit | Drive and watch from one seat |
| Kiwi Scope | Look at what the robot sees |
| Kiwi Pilot | Steer it and send goals |
| Kiwi Nest | The robot's home base |
| Kiwi Lens | A view into its sensors |
