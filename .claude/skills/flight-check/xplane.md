# X-Plane runs

- **Reset before every run:** a `CMND` of `sim/operation/reset_flight` to UDP 49000 puts the
  aircraft back at its flight start, where scripts are anchored. A run left on its last
  landing has drained batteries and leftover state. Wait about 10 s after the reset:

  ```bash
  python3 -I -c "import socket; socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(b'CMND\x00sim/operation/reset_flight\x00', ('127.0.0.1', 49000))"
  ```

- **Load an aircraft and runway** (X-Plane 12.4+, about 10 s; replaces the open flight, so only on
  the maintainer's go). Send the weight too: after another aircraft, the Alia comes back without
  its payload, 2,574 kg for the 2,857 it's tuned at. Its saved split is in X-Plane's
  `Output/preferences/Freeflight.prf` (`_weight_and_balance`). Check
  `sim/flightmodel/weight/m_total` before flying. Not tried from the main menu.

  ```bash
  curl -s -X POST http://127.0.0.1:8086/api/v3/flight \
    -H 'Accept: application/json' -H 'Content-Type: application/json' -d '{
    "runway_start": {"airport_id": "L52", "runway": "11"},
    "aircraft": {"path": "Aircraft/Laminar Research/BETA Technologies Alia-250/ALIA-250.acf"},
    "weight": {"payload_weight_in_kilograms": [70.772, 70.772, 141.544],
               "fueltank_weight_in_kilograms": [0, 0, 0, 0, 0, 0, 0, 0, 0]}}'
  ```

- **Where is it:** `capture-state-xplane` reads position and attitude without taking control.
- **Fly plane legs over water:** `flights/alia_*.csv` start at Oceano (L52), runway 11, so
  plane legs fly offshore.
- **Off-altitude loiter:** a plane leg that passes its waypoint off altitude loiters on it
  until at its altitude, which can add minutes to a lap (the Alia's 136 m short climb waited
  193 s, #451): give `watch_run`'s timeout that margin. Alia laps and plane autotune:
  `--floor-m 100 --radius-m 9000 --timeout-s 1800`. A sinking one falls back to a hover
  below the Alia's `TRAN_FW_MIN_HGT` (20 m above arming).
- **Recorder altitude is MSL** (spawn reads about 4.6 m at L52): `watch_run` and `lap_stats`
  measure from the first row; anything else reading `altitude` offsets it.
- **Copter legs turn the nose along the leg** as they fly it (`GUID_YAW_SLEW`), so start a
  route with a climb over the spawn, which turns nothing on the ground.
- **Manual runs:** unbind the Extreme 3D's hat in X-Plane's joystick settings (bound to view
  panning, a pan-back Left asks for copter, #446). `joystick_events --raw` dumps what gilrs
  sees.
