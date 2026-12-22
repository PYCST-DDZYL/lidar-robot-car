# 05 · Live map

Drive the car and watch the rooms appear, on the phone or the PC. No flashing needed: the PC reads the LiDAR turns the car already sends.

**Use:** double-click `pc/live-map/start.bat`, switch the car on, open the printed address on the phone (same WiFi). The page has the drive buttons too. White = walls and furniture, dark blue = free floor, black = not seen yet; blue line = straight, gray = turning, red = could not be pulled straight.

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

**It stops when** any drive button on any page is pressed, no page is watching for 4 s, the car gets no order for 0.4 s, something is within 0.30 m in front (the car checks this itself, forward only), or it does not know where it is for 12 s. After a low-voltage restart it carries on; after a battery change it waits for the button.

**Tested in simulation only so far**, with the real `hold.h`, on the recorded floor: 4 runs, 100–150 s each, no contact, also with random pulls to the right and two obstacles the LiDAR cannot see. It cannot see stairs going down, cables or socks: do not use it on a floor with open stairs, and clear small things away.

**Private:** only addresses of the home network are answered. Recordings (`pc/live-map/recordings/`) and maps stay on the PC and are not in git. Play one again: `start.bat --replay recordings\<name> --speed 5`.
