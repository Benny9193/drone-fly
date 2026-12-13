# TelloControl

Fly a DJI Tello from a PC, live with the keyboard or with scripted missions. Python 3.8+, standard library only.
For smoother keyboard flight, run `pip install pynput`.

## Files
- `tello.py`: the SDK client (UDP commands, rc joystick, state/telemetry listener, keep-alive)
- `fly.py`: the program you run (keyboard mode and mission mode)
- `sim_tello.py`: a fake Tello on this PC for practice
- `missions/*.txt`: sample flight plans

## Practise on the simulator first
```
python sim_tello.py                          # terminal 1
python fly.py --sim keys                     # terminal 2
python fly.py --sim mission missions/square.txt
```

## Real drone
1. Charge the battery and turn the Tello on.
2. Connect the PC to the drone's `TELLO-XXXXXX` Wi-Fi network.
3. Allow Python through Windows Firewall on the private network. The drone's replies are inbound UDP.
4. Run `python fly.py keys` or `python fly.py mission missions/square.txt`.

## Live camera window
Add `--video` to any command. This needs OpenCV, which is already installed on this PC (`pip install opencv-python` elsewhere).
```
python fly.py --video keys
python fly.py --sim --video keys          # simulator: a drawn horizon/compass view
python fly.py --video mission missions/spin_and_look.txt
```
- The window shows the camera with battery, height and heading along the bottom. A LOW BATTERY warning flashes below 20%.
- **P** saves a photo and **V** starts or stops recording. Both are saved in `captures/` (PNG and MP4).
- Flight keys work whether the camera window or the console has focus.
- In mission mode, **Esc** in the window is the emergency stop and **G** stops the mission and lands.
- The picture takes about 5 s to appear and runs about 0.2-0.5 s behind real life. Allow UDP port 11111 through Windows Firewall.
- Set the environment variable `TELLO_VIDEO_DEBUG=1` to see the hidden FFmpeg decoder messages.

## Face follow (keyboard mode with --video)
1. Run `python fly.py --video keys`, take off with **T** and hover at about face height, 1-2 m from you.
2. Face the drone and press **O**. A green box means it has locked on. A yellow box means it's still acquiring.
3. Walk slowly. The drone turns to keep you centred, climbs or descends to stay at face height,
   and moves forward or back to keep the distance.
   - **[** brings it closer and **]** sends it farther. The white box shows the target face size.
   - Holding any movement key takes over manual control until you let go.
   - **O** again stops following and the drone hovers. **G** lands it.
4. **Search mode.** If it loses your face, it hovers for 1.5 s first, since most losses are brief.
   - Then it turns slowly on the spot towards the side where it last saw you. The window shows "SEARCHING" and how far it has turned.
   - As soon as it spots a face it stops turning, locks on and carries on following.
   - It doesn't move sideways, up or down while searching, only rotates.
   - After one full turn (360°) or 30 s it gives up and hovers. It still locks back on if you walk into its view.
   - Press **O** twice to search again. Holding a move key or pressing **G** overrides a search at any time.
   - The search settings are at the top of `tracker.py`: `SEARCH_DELAY`, `SEARCH_YAW` and `SEARCH_TIMEOUT`.

Limits:
- It uses OpenCV's built-in face detector, so it works best facing the camera in good light.
- Side-on faces are found less reliably, and from behind it can't see you at all.
- Following has its own speed limits (yaw 50, up/down 35, forward/back 30 out of 100). It switches off below 15% battery.
- The drone has no obstacle sensors. Only use follow in open space, never near people other than you, and keep a hand near **Esc**.

### Orbit mode
While following, **C** makes the drone circle you at the follow distance, always facing you.
- Press **C** once to orbit right, twice to orbit left, and a third time to go back to plain following.
- **Z** flies exactly one lap to the right, then goes back to following. Good for a 360° video: press **V** to record first.
- It turns on follow automatically and only moves once it has locked onto your face.
  - If your face drifts towards the edge of the frame, it pauses the sideways motion until it has turned back to face you.
  - If it loses you, it hovers and searches as usual, then carries on orbiting.
- One lap at the default distance takes about 35 s. The settings are at the top of `tracker.py`:
  - `ORBIT_SPEED`: how fast it circles.
  - `ORBIT_CM_S_PER_RC` and `ORBIT_DEG_S_PER_RC`: guesses for the real drone's speeds. Face tracking corrects errors in them.
- **The drone looks at you, not where it's going, and it has no obstacle sensors.** Orbit only where there are at least 2 m clear all the way round.
  - Stand still and keep your face towards the drone, turning on the spot as it circles.
  - **Esc** is the emergency stop, and **C** or **O** stops the orbit.

### Spiral shot
**U** starts a two-lap spiral orbit to the right. Press **V** first to record it.
- **Lap 1** rises and widens. The drone climbs about 1 m and backs out to about 2.2 m, looking down at you.
- **Lap 2** comes back down and in to where it started, then it carries on following.
- Press **U** again to cancel. **C**, **O**, **G** and **Esc** also work as usual.

The Tello's camera can't tilt, so the drone climbs by keeping your face progressively lower in the picture.
It backs away by keeping your face progressively smaller. You stay in shot the whole way.
- A full spiral takes about 80 s.
- It never climbs above `SHOT_MAX_H` (default 300 cm).
- To make it more dramatic, raise `SPIRAL_AIM_Y` (up to about 0.85) and `SPIRAL_DISTANCE` (for example 2.5). Both are at the top of `tracker.py`.
- When you're far away, your face is searched at full resolution, but only near where it was last seen. That keeps detection fast (about 6 ms).
- You need even more clear space than for a plain orbit: at least 3 m all round, and ceiling height.

### Dronie
**Y** flies the drone straight back and up away from you while keeping you in frame. It holds for 2 s at the far point, then comes back.
Press **V** first to record it.
- With the default settings it goes from about 1.3 m to about 2.5 m away and climbs about 1 m. The whole shot takes about 25 s.
- The shot only moves on while the drone is keeping up. A slow drone gets a slower shot, not a lost face.
- If it takes longer than 60 s, it cancels and goes back to normal following.
- **Y** again cancels it. **C**, **U**, **O**, **G** and **Esc** also stop it.
- It never climbs above `SHOT_MAX_H` (default 300 cm).
- The settings are at the top of `tracker.py`:
  - `DRONIE_DISTANCE` and `DRONIE_AIM_Y`: how far and how high it goes.
  - `DRONIE_OUT_S`, `DRONIE_HOLD_S` and `DRONIE_BACK_S`: the timing.
- It flies backwards without seeing what's behind it. Clear at least 4 m behind the drone, and keep the room's ceiling in mind.

### Showreel
**N** films the shots listed in `reels/default.txt` as one video: a dronie, an orbit lap and a spiral.
Take off, face the drone and press N.
- It turns on follow, starts recording once it has locked onto you, and stops recording at the end.
- The default takes about 2.5 minutes. It needs 40% battery to start and stops below 25%.
- **N** again cancels, as does any other flight key (move, flip, shot, G, Esc or X). The recording so far is saved.
  C, Z, U, Y and O only cancel; press again to use them.
- It also cancels if it can't find you after a search, or a shot takes too long.
- If you were already recording, it leaves your recording running and adds no titles.
- The default shots need at least 3 m all round, 4 m behind the drone for the dronie, and ceiling height.

#### Choosing the shots
Edit `reels/default.txt`, or make another file and start with `--reel reels/quick.txt`.
The file is re-read each time you press N. To check it without flying: `python fly.py check-reel reels/quick.txt`.

| Line | Meaning |
|---|---|
| `dronie` | fly back and up, hold, return |
| `orbit [right\|left] [laps]` | circle you (default right, 1 lap, up to 5) |
| `spiral [right\|left]` | one lap up and out, one lap back down |
| `wait N` | N extra seconds of steady footage at that point |
| `pause N` | seconds of steady footage between shots (default 3) |
| `title Text` / `end Text` | text at the start / end of the finished video |

#### Titles and fades
When a showreel finishes, ffmpeg makes `captures/video_..._titled.mp4` with a fade in, the titles and a fade out.
The plain recording is kept. It runs in the background (about 25 s for a full reel), and quitting waits for it.
A cancelled reel gets no titles. To add them to any video yourself:
```
python titles.py captures/video_20261213_090000.mp4 --title "My flight" --end "The end"
```
This needs `ffmpeg` on the PATH (already installed on this PC).

Simulator: `python sim_tello.py --walk` adds a person who walks a 1.5 m circle. Then run
`python fly.py --sim --video keys`, press T, then O. Without `--walk`, the person stands still 2.5 m ahead.

## Keys
Press **H** to show this list in the camera window (it is never recorded).

| Key | Action |
|---|---|
| T / G | take off / land |
| W S A D | forward / back / left / right |
| R / F | up / down |
| Q / E | rotate left / right |
| 1 2 3 | speed slow / medium / fast |
| I J K L | flip forward / left / back / right (needs >50% battery) |
| M | run the `--mission` file |
| B / H | battery / help |
| X | land and quit (Ctrl+C does the same) |
| **Esc** | **EMERGENCY: cuts the motors and the drone falls. Use it only if something is about to go wrong.** |

## Mission files
Write one Tello SDK command per line. `#` starts a comment, and `wait N` hovers for N seconds.
Distances are 20-500 cm and turns are 1-360 degrees. The file is checked for typos before the drone takes off.
If a step fails, the drone lands. Run `python fly.py mission FILE --dry-run` to check a file without flying.

Supported commands: `takeoff land up down left right forward back cw ccw flip go curve speed stop wait`.

## Safety
Fly indoors in open space or outdoors with no wind. Stay away from people.
Keep within visual line of sight and follow local drone rules.
The Tello lands by itself after about 15 s with no commands. The program sends keep-alives while it runs.
