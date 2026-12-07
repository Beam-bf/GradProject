
#!/usr/bin/env python3

import waypoint_navigation_v2 as controller

# Extended inspection route for the verified
# 5 x 5 m fallback simulation environment.

controller.WAYPOINTS = [
    (1.0, 1.6),
    (1.0, 2.8),
    (1.0, 4.25),
    (2.5, 4.25),

    # Explore the right side
    (4.60, 4.25),
    (4.60, 0.40),

    # Explore the bottom corridor
    (1.0, 0.40),

    # Return to starting position
    (1.0, 1.0)
]

if __name__ == "__main__":
    controller.main()
