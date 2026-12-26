# Racer app: UX audit and rework (2026-12-26)

Built with: Preact and TypeScript (`tools/racer_app/web`), a Tauri (Rust) Mac window
(`desktop`), and a FastAPI Python service on the Jetson (`agent`). Live data is a foxglove
websocket that only subscribes.

## Rules the app follows

1. **Warn, do not block (owner, 2026-12-26).** Checks never ask for a tick or a reason. Three
   classes: *block* (stack down, recorder down, disk too full to record: invariant 5), *caution*
   (everything else that is not green, shown next to an enabled button and written to the action
   log), *advisory* (optional checks). PX4 and QGroundControl separate warnings from errors the
   same way, and ArduPilot arms at any battery level unless a minimum is set.
2. **Truth from the car.** A click shows "Starting" or "Stopping" at once. "Running" and "Stopped"
   only come from the car's own report.
3. **One failure, one place.** The reason is written where the button was pressed. History is in
   System.
4. **Nothing moves under the finger.** Progress and warnings do not push buttons down the page.
5. **Colour means something.** Red is a fault or Stop. Normal is quiet. Starting up is not a fault.
6. **Every live value has an age.** Stale values are dimmed with their age.
7. **Stop is one press, always enabled**, says whether the car confirmed it, and names the radio
   kill when it did not. It is a software stop, not an e-stop.
8. Loading: nothing under 0.3 s, spinner in the button to 10 s, named steps with elapsed and usual
   time beyond that. Skeletons only for a first page load.

## Findings and work

| # | Found | Change |
|---|---|---|
| 1 | Low battery or any amber check needs a tick and a typed reason | Agent and app warn only; warnings logged with the run |
| 2 | Requests have no timeout: a hung Wi-Fi link never shows "offline" and STOP can spin forever | Timeouts on every call; STOP retries and says "Not confirmed" |
| 3 | Start car waits for every check to be green, so a low battery ends in a 2 min timeout and "failed" | Ready once it can drive and the sensors settled; "Ready, with warnings" |
| 4 | A normal start shows red "Safety down", red "Not recording" and a red 5 | Checks are quiet while the stack starts |
| 5 | One failure shows as a card, a toast, a tile badge and a counter, and none says why | The reason in place, once |
| 6 | Progress cards push the drive buttons down while they are being pressed | Fixed place for progress |
| 7 | On a phone the battery, link and recording state are hidden | Always visible |
| 8 | The whole app redraws 5 times a second on every tab | Only live parts tick |
| 9 | Drive shows no speed, laps or battery while driving, and three red stop buttons | Run panel with time, speed, laps, battery, Mark and one Stop driving |
| 10 | Six tabs by subsystem; other drive modes hidden in System | Drive, Live, Tune, Runs, System (health, services, logs) |
| 11 | Tune is one column of about 20 controls and long notes | Basics first, Advanced folded, switches, short notes, named setups |
| 12 | Live has no history | Speed and battery trend, lap table with difference to best |
| 13 | System shows a dead Start next to every Stop | One button per service that follows its state |
| 14 | No keyboard use; small targets; low contrast small text | Esc stops, Cmd or Ctrl 1 to 5 change tab, 44 px targets on touch, better contrast |

## Later (not in this change)

Run notes and outcome per bag; compare two runs; one-click copy of a bag to the Mac with a "copied"
mark before delete; battery calibration (the app read 0.4 V under the charger on 2026-12-03);
setups stored on the car instead of on each device.

## Sources

NN/g on [response times](https://www.nngroup.com/articles/response-times-3-important-limits/),
[confirmation dialogs](https://www.nngroup.com/articles/confirmation-dialog/) and
[skeletons](https://www.nngroup.com/articles/skeleton-screens/);
[QGroundControl toolbar](https://docs.qgroundcontrol.com/master/en/qgc-user-guide/fly_view/fly_view_toolbar.html);
[PX4 safety](https://docs.px4.io/main/en/config/safety);
[ArduPilot pre-arm checks](https://ardupilot.org/copter/docs/common-prearm-safety-checks.html);
[ISA high performance HMI](https://www.isa.org/web/acom/article/the-high-performance-hmi);
[Apple buttons](https://developer.apple.com/design/human-interface-guidelines/buttons);
[WCAG target size](https://www.w3.org/WAI/WCAG22/Understanding/target-size-minimum.html);
[INP](https://web.dev/articles/inp).
