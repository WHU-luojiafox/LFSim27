# Gazebo Fortress plugins

- `OmniDrive` (`rmoss::OmniDrive`): configurable wheel Jacobian and saturation, equivalent planar traction, command watchdog, body-frame velocity and world-aligned odometry. Collisions are physical; roller contacts are approximated.
- `ProjectileShooter`: retained resource plugin, not started by the navigation demo.
- `LightBarController`: retained resource plugin, not started by the navigation demo.

The default model uses OmniDrive. Imported legacy RMUA19/example SDFs still refer to the unavailable MecanumDrive2 plugin and are reference assets, not supported launch targets.
