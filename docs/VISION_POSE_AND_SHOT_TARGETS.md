# Field tags establish pose; the hub remains the scoring target

Mapped trench tags seen by either side camera are valid localization sources, subject to the
same observation quality, timestamp and agreement checks as other mapped field tags. The robot
does not need to see a hub tag specifically to calculate a hub shot from a qualified field pose.
Seeing a tag alone does not prove its pose estimate is usable.

`Numbers` configures `HubTagMode` with only the rear/shooter camera eligible for the optional
hub-only filter. Left and right always retain all 32 stock field tags. `UseHubTagMode` defaults
off, so the rear camera also normally retains all tags. Accepted observations feed the common
native pose estimator, Physics Core and the camera-qualified shooting path without a hub-tag
identity requirement. Multiple cameras supply observations to one pose estimate; they do not
take turns selecting different aiming targets.

For normal scoring, `NumbersAiming` chooses `BLUE_HUB` or `RED_HUB` from the alliance. It calculates
the shot and movement lead from the robot pose to that fixed hub center. A trench tag can help
locate the robot; its location never replaces the hub as the shot target. Y shuttle retains its
separate landing target. The autonomous return's documented wheel/gyro fallback is separate
from this camera policy and does not mean that a raw tag detection certifies a shot.
