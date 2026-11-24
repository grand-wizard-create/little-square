# Little square

Your iRobot Create 2 shows GO, plays a short tune, then drives a slow 40 cm square, turning left
on the spot at each corner, and plays another tune at the end. It drives at 0.1 m/s, a fifth of
its top speed.

It stops its wheels, shows OOPS and ends the moment:

- a bumper, a cliff sensor or a wheel drop trips,
- the robot drops out of Safe mode (its own safety stop),
- its sensor readings stop coming (the cable came loose, or the robot fell asleep),
- a side or a turn takes much longer than it should: a slipping wheel, or odometry that stopped
  counting.

## What it runs on

- iRobot Create 2.

## Before you run it

- Put the robot on the floor with about 70 cm of clear floor ahead of it and to its left.
- Keep it away from stairs and table edges. Its cliff sensors stop it at an edge, but don't rely
  on them alone.
- The square is measured by its wheels, so it ends close to where it started, not exactly there.

## Run it from Robot App Store

Find Little square in Discover, install it, choose your Create 2, and click Run.

## Run it from a terminal

```
monorobot pull grand-wizard-create/little-square
monorobot robot bind irobot_create2 --kwarg port=<port>
monorobot start little-square
```

Replace `<port>` with the cable's serial port, such as `/dev/ttyUSB0` on Linux.

## Stop it

In Robot App Store, press Space or Esc. In a terminal, press Ctrl+C. Either way the wheels stop.

## License

Apache License 2.0. See `LICENSE`.
