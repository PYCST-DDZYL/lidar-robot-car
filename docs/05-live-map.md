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

**Private:** only addresses of the home network are answered. Recordings (`pc/live-map/recordings/`) and maps stay on the PC and are not in git. Play one again: `start.bat --replay recordings\<name> --speed 5`.
