# Restore prompt: the QR-code + entry-corridor version

On 2026-10-30 the plan changed: ArUco markers replaced the QR codes, and the forward (entry)
corridor was removed. The last commit **before** that change is:

```
c84efaa  Mission 2: rules-sized arena, range-sensor corridor flight, field ops guide
branch   mission2-search-qrfetch   (github.com/TheTempest76/SAE-AEROTHON-2026)
```

To get that version back, paste the prompt below into a new Claude Code session opened in this
workspace (`~/skyscan-aerothon`).

---

## Prompt to paste

> I want to bring back the QR-code version of the SkyScan Mission 2 workspace: the state at commit
> `c84efaa` on branch `mission2-search-qrfetch`, before ArUco markers replaced the QR codes and the
> entry corridor was removed. Read `notes/restore_qr_version.md` first; it describes what that
> version contained.
>
> Do this:
> 1. Show me `git log --oneline c84efaa..HEAD` and `git diff --stat c84efaa HEAD` so I can see what
>    changed since.
> 2. Ask me which of these I want:
>    a) a new branch at that commit (`git switch -c qr-version c84efaa`): nothing is lost, the ArUco
>       work stays on its branch;
>    b) bring back only parts of it (for example the QR detector, or the entry corridor) into the
>       current branch, keeping the ArUco work. Take files with `git show c84efaa:<path>` and merge
>       them by hand. The mission must then handle both marker types;
>    c) revert the ArUco change on the current branch with `git revert` (keeps history; never reset
>       or force-push).
> 3. After restoring, rebuild (`colcon build --symlink-install`), run the tests
>    (`python3 -m pytest -q src/skyscan_sim/test src/skyscan_mission/test`) and a headless sim run
>    (`ros2 launch skyscan_mission demo.launch.py headless:=true autopilot:=internal`, on its own
>    `ROS_DOMAIN_ID`). Report the result and kill every process you started.
> 4. On the Jetson: `git fetch && git switch <branch> && colcon build --symlink-install
>    --packages-select skyscan_mavlink skyscan_mission skyscan_phases`, and `pip install --user
>    pyzbar` (plus `sudo apt install libzbar0`) because the QR detector uses zbar.

---

## What that version contained (so a restore can be checked)

**Mission (7 steps, `demo_mission.py`):**
1. Lift off.
2. Read the **Target A QR** at `scan.target_A`. Its text is `SKYSCAN TARGET:T4`; the id after
   `TARGET:` names the delivery marker. If it can't be read, use `fallback_target`.
3. **Forward corridor**: find it by the **green cloth** across its entrance (`entry_corridor` in
   `mission.yaml`) and fly it from the range sensors.
4. **Search** the delivery-zone geofence with a lawn-mower at 6 m. Every QR's text (`SKYSCAN T1`…`T5`)
   is compared with Target A. The drone slows down when an undecoded QR candidate is near the image
   centre (`qr_slow_speed`, `qr_centre`, `qr_slow_hold`), and red zones are avoided.
5. **Deliver**: refine the QR position at 5 m, lower the payload on the winch, release on touchdown.
6. **Exit corridor**: blue cloth at its field-side mouth, flown from the range sensors.
7. Land at the pad.

**Perception:** `qr_detector` (pyzbar, or OpenCV `QRCodeDetector`) published
`/skyscan/perception/qr` (`data`, `pixel`, `corners`, `world`) and `/skyscan/perception/qr_candidates`.
`zone_detector` found red zones and the green and blue cloths.

**Sim (`arena.yaml`):** `type: qr` markers (Target A at (3.2, 0), 1.0 m; T1…T5 1.5 m with the data
above). Two corridors, `corridor_forward` (green cloth, y = +2.5) and `corridor_return` (blue cloth,
y = −2.5), both 22 ft × 11.5 ft × 8 ft, white walls, arch boards, 3 standee boards in the return
corridor. Red zone 10 × 10 ft at (42.9, 2.4).

**Phases:** `p3_qr_read`, `p3b_qr_fetch` (fly ahead until a QR decodes, publish its text on
`/skyscan/phase/qr_text`, fly back), `p4_qr_locate`. `phase.launch.py with_qr:=auto|true|false`.

**Bench console:** a "Camera, QR & zones" card, a "QR detector" launch option, and a "QR read by
the drone" pop-up.

**Jetson:** needed `pyzbar` and `libzbar0`.
