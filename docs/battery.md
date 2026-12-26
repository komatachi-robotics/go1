# Battery

## Read it from the motor board

`go1-watch` shows charge, volts, amps, watts, cell voltages, temperatures and energy used, once per
second. It also shows the handheld remote, the joints and the attitude. No Unitree program is needed.

```sh
go1-watch --robot 60          # on the robot, 60 seconds
go1-watch --robot --json      # one JSON object per line
```

It sends one constant packet with zero torque and zero gains, because the board answers only when it is
asked. It has no code that can move a joint. The motors are limp while it runs: the robot must lie on its
belly, with no other controller running. Tested on the robot on 2026-12-22:
57 %, 21.86 V, 2.52 A. The robot takes 55 W while it lies still with its four computers on.

The pack monitor has ten cell places. This pack uses 0, 1, 4, 5, 6 and 9; the others read 32 mV.
