# 05 · Live map

Drive the car and watch the rooms appear, on the phone or the PC. No flashing needed: the PC reads the LiDAR turns the car already sends.

**Use:** double-click `pc/live-map/start.bat`, switch the car on, open the printed address on the phone (same WiFi). The page has the drive buttons too. White = walls and furniture, dark blue = free floor, black = not seen yet; blue line = straight, gray = turning, red = could not be pulled straight.

**Without a car:** double-click `pc/live-map/demo.bat` (or `python live_map.py --demo --open`). A simulated car maps a made-up flat, then waits for taps. Only the car and the flat are simulated (`demo.py`); it sends the same messages as the real one.

**English or Chinese:** the page follows the browser's language; the button is under 怎么画的 / How it works.

**How it works** (`pc/live-map/slam.py`, numpy only, ~3 ms per LiDAR turn)

1. The car moves while the LiDAR spins once, so each turn is straightened with the gyro's turn rate and the last speed.
2. It is fitted onto the map drawn so far (Gauss-Newton on blurred walls), starting from the gyro heading.
3. Cells where a ray ends count as wall, cells it passed count as free. Each cell can change its mind later.
4. After a gap (LiDAR or car restarted) it searches around the last place, first nearby, then all the way round.

**Checked** with a recorded 8 min drive over the whole floor: 136 m, 5 restarts, one consistent map.

**Limits:** the LiDAR only sees its own height: table legs but not table tops, no glass or mirrors, nothing lower than itself and **no stairs going down**. Carrying the car by hand tilts it and draws walls twice: put it down first, then press 重新画.

## Driving by itself

自动跑 on the page sends the car round the floor alone (`pc/live-map/explore.py`): it drives to where the map ends, plans round walls and furniture (0.24 m clearance, so not between chair legs), then visits what it only saw from far away, and returns to the start. When it does not get anywhere it backs off, remembers the spot as blocked for 90 s and goes another way.

The PC only says which way to point (`nav <heading> <1 forward | 0 turn | -1 back> <speed>`, after `nav on`); the car turns and steers by gyro at 50 Hz (`hold.h`), so WiFi delays and the drift to the right do not matter.

**It stops when** any drive button on any page is pressed, no page is watching for 4 s, the car gets no order for 0.4 s, something is within 0.30 m in front (the car checks this itself, forward only), or it does not know where it is for 12 s. After a low-voltage restart it carries on; after a power loss or battery change it finds its place again and waits for the button.

When every way left looks blocked it waits 2.5 s twice (people move on), then tries narrower places (0.16 m) if more than a metre of unseen edge lies behind.

**First real run** (2026-12-21): 112 s and 48 m by itself, never closer than 0.63 m to the stairs line, never unsure where it was; cut short by two complete power losses. It cannot see cables or socks: clear small things away. Stairs: see below.

## Tap a place, the car drives there

去这里 / Go there, then tap the map. The way is planned like above and the car stays where it was sent (within 0.2 m). It asks once about the stairs, then every tap goes at once; any drive button stops it. Places it cannot reach are refused.

**Checked in simulation only** (2026-12-25, the board is in another project): 80 of 81 places reached on the recorded floor, 8-13 cm off; 30 taps beyond the stairs line, all refused, never closer than 0.45 m.

## Mapping from nothing, and filming it

从零扫描 starts with an empty map: what is drawn and where the car goes come only from what it sees now. The saved floor keeps running unseen in the background and only guards the stairs lines. The page counts down 3-2-1 and switches to a plain picture with a large clock, made to be filmed.

`python render_video.py recordings/<name>` turns the recording into a clean video of the map growing (default 1080x1920, 30 fps, real time, same clock; needs ffmpeg).

Checked in simulation with a person walking 1.2 m behind the car: 8 of 8 runs complete in 78–138 s, no contact, no legs left on the map, at least 0.47 m from the (unblocked) stairs.

## A planned route

With `maps/tour.json` (a list of `[x, y]` places on the saved floor, in order) 从零扫描 visits those places instead of looking for unseen ones. The way between them is planned on the saved floor, the map on screen is still drawn from nothing. Good for filming, and for keeping it out of places the LiDAR misjudges: to it, the space under a bed is free floor. Mark beds with the same lines as stairs.

After a power loss: leave the car where it is, switch it on, wait for the yellow car, 接着现在的图跑. It carries on with the next place.

**Real runs, 2026-12-22:** exploring by itself 98 s, 36 m, whole floor. Exploring with one more door open it drove under a bed and got stuck. Planned route 118 s, 43 m, all 25 places reached, never closer than 0.57 m to a line.

## The car must never wait for a phone

Until 2026-12-22 the car's main loop froze for 1-3 s, once about 8 s while driving, whenever a phone on its WebSocket took data slowly (screen off, page in the background): the library waits up to 10 s for each message. Meanwhile the wheels kept their last power and neither the stop button, the 0.4 s timeout nor the stairs line worked. Three connections that never read reproduced it: 10 s each time.

- The car only sends to clients that have room for a whole message, and drops one that takes nothing for 3 s. Same test afterwards: longest pause 21 ms.
- A separate timer switches the wheels off when the main loop has been stuck for 0.3 s. Tested by freezing it for 5 s on purpose.
- The phones talk to the PC only, also for driving. The car has one connection however many are looking.
- `stuck`, `worst` (ms), `skip`, `drop` in the car's status show whether it happens again.

## Stairs

To the LiDAR, stairs going down look like free floor: in simulation the car drove straight into them. So:

1. **Block the opening** with something the LiDAR sees and the car cannot push (box, suitcase). This is the real protection; everything below is a second line.
2. **Mark it on the map** (楼梯线: drag from one side of the opening to the other). Driving by itself keeps 0.48 m away and stops everything below 0.36 m; the drive buttons on this page refuse to drive onto the line. The car's own page (`lidarcar.local`) does not know the lines.
3. 自动跑 only starts after both are confirmed, and with lines only on the saved map.

**Saved floor** (`maps/home.npz`, stays on the PC): the program starts from it, and the car finds out by itself where it stands (stand still for ~3 s; three looks must agree). Places beyond a line are ruled out, and a car that was carried is looked for again. Scans are always fitted to the saved map, not to what was just drawn: before that, a slip while turning could redraw the map, agree with itself and end up 0.67 m off. Another floor: `start.bat --new`, drive round, draw the lines, 把现在的图存成家里的地图.

**Checked:** place found in 45 of 45 real scans, with a map from an earlier drive. 24 simulated runs with moved furniture, strong pulls and slow WiFi: never on the stairs, closest 0.33 m, position at most 0.20 m off.

**Private:** only addresses of the home network are answered. Recordings (`pc/live-map/recordings/`) and maps stay on the PC and are not in git. Play one again: `start.bat --replay recordings\<name> --speed 5`.
