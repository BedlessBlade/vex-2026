This is my attempt to make an x-drive Vex robot with localization, path following, and auto alignment. It is written with PROS.


# TODO

## 1. Finish PointFollower

- [ ] Use the intended point-follower gains for X and Y and clamp translation and rotation to normalized drive limits.
- [ ] Validate targets and track whether a move is active. An update with no active target should issue no drive command.
- [ ] Add a move result that distinguishes running, reached target, timed out, cancelled, and sensor fault.
- [ ] Enforce `kPointTimeoutMs` for standalone moves. Stop the drivetrain and reset PID state when a move ends.

## 2. Finish PathFollower

- [ ] Give the waypoint list a clear lifetime. A static array works for the first autonomous route.
- [ ] Reject empty paths and waypoints with invalid coordinates or headings.
- [ ] Advance intermediate waypoints by position tolerance. Require both position and heading tolerance at the final waypoint.
- [ ] Enforce `kPathTimeoutMs` across the entire route, including waypoint changes.
- [ ] Propagate faults and cancellation to the caller, and stop the drivetrain when the route ends.

## 3. Wire up autonomous

- [ ] Add a starting pose and a short waypoint route in `autonomous()`.
- [ ] Reset odometry to the starting pose and begin the route only if the reset succeeds.
- [ ] In each loop, update odometry first and pass the measured elapsed time in seconds to the follower.
- [ ] Stop autonomous on a sensor fault, timeout, or mode change. Clear follower state so driver control starts cleanly.

## 4. Add driver auto-alignment

- [ ] Define an alignment target and map it to a hold-to-align button.
- [ ] Capture the target and reset the point follower once when the button is pressed.
- [ ] Give either the joystick or the follower control of the drivetrain on each loop.
- [ ] Cancel alignment on button release, joystick override, timeout, or invalid odometry. Return control to the driver after cancellation.

## 5. Add diagnostics

- [ ] Show the current pose, active waypoint, and move result on the Brain or in a debug log.
- [ ] Report sensor faults when they occur and clear the message after recovery. Update the display at a slower rate than the drive loop.


The todo list is ai slop so sorry if it has irrelevant things.
