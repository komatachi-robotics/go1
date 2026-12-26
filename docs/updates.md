# Updates

## Our controller

```bash
make arm
deploy/pi/start.sh update
deploy/pi/start.sh back
```

`deploy/pi/switch.py` does the work on the Pi, so a lost connection does not stop it halfway.

1. Every file must match its checksum.
2. The robot must lie. If it stands, nothing changes.
3. The new version runs without motor permission. For 3 s without a break the motor board must answer and the robot must be ready.
4. Only then `current` points to the new version, in one step. After a power cut the robot starts the old or the new version, never a mixture.
5. The new version starts in the mode of the old one and is checked again. If it fails, the old version comes back.

The Pi keeps the present version, the one before and two more. `sim/check_update.py` tests a good, a damaged and two
broken versions. Install and update run on the robot; the way back only in simulation.
