# Numbers: SoCal Showdown performance and programming priorities

Research date: October 15, 2026. Public results and source review only; no robot access, code changes, dependency downloads, build, Git mutation, or deployment.

## Verified event and placement

This is **SoCal Showdown, October 9–11, 2026, El Segundo, 42 teams**. FIRST identifies it as **CAEL**; The Blue Alliance and Match13 use **2026cass**. It is an offseason event; do not substitute the spring Los Angeles district event or assume every regular-season rule was unchanged. [FIRST event](https://frc-events.firstinspires.org/2026/cael), [TBA event](https://www.thebluealliance.com/event/2026cass).

**5805 qualified 16th of 42**, with a 1.90 ranking score and a 5–5 qualification record. It was the **second pick of Alliance 7**, captained by 4141, with 1197 first pick and 5285 third pick. The two playoff losses produced a 5–7 total event record and elimination in Round 2. “Alliance 7” is confirmed; “7th of 42” is not the published qualification placement. [FIRST rankings](https://frc-events.firstinspires.org/2026/CAEL/rankings), [FIRST playoff/alliance records](https://frc-events.firstinspires.org/2026/CAEL/playoffs), [5805 TBA event history](https://www.thebluealliance.com/team/5805/2026#2026cass).

## Match13 access and what its numbers mean

The requested bare host `https://match13.com` initially failed through the research tool. **The www hostname works**; no substitute analytics service was used. Relevant verified pages:

- [Match13 SoCal event](https://www.match13.com/event/2026cass)
- [Match13 5805, 2026](https://www.match13.com/team/5805?year=2026)

The event row reports **xP 82.6, xAuto 17.7, xTele 65.4, xEnd −0.5**, rank 16, record 5–7, ranking score 1.9, Avg 190.4 and SOS 0.24. These x-components are **model estimates**, not observed Fuel counts or individually measured scoring. The default table's Rank column follows event qualification placement; its rows are not sorted by xP. Do not call “Avg 190.4” 5805's personal scoring average. The negative endgame estimate does not mean a physically negative climb score. [Match13 event table](https://www.match13.com/event/2026cass).

## Results for matches containing 5805

Scores below are **whole-alliance final scores**, oriented as 5805's alliance versus opponent. W/L describes the alliance result, not an isolated robot comparison.

| Match | 5805 color | Our alliance | Opponent | Result |
|---|---|---:|---:|---|
| Q7 | Red | 241 | 11 | W |
| Q14 | Red | 177 | 67 | W |
| Q19 | Blue | 112 | 330 | L |
| Q24 | Blue | 64 | 71 | L |
| Q29 | Blue | 151 | 454 | L |
| Q38 | Red | 222 | 302 | L |
| Q49 | Blue | 85 | 12 | W |
| Q56 | Red | 503 | 153 | W |
| Q61 | Red | 344 | 221 | W |
| Q66 | Blue | 115 | 493 | L |
| Playoff 3 | Blue | 255 | 460 | L |
| Playoff 6 | Red | 276 | 283 | L |

Qualification rows were cross-checked between [FIRST qualifications](https://frc-events.firstinspires.org/2026/CAEL/qualifications) and [TBA](https://www.thebluealliance.com/event/2026cass); playoff rows between [FIRST](https://frc-events.firstinspires.org/2026/CAEL/playoffs) and TBA. Match13's team page agrees on these final scores.

### Strongest strategic signal: the close elimination match

In **Playoff 6**, Alliance 7 scored **34 auto points versus 66**, then **242 teleop points versus 217**. Both alliances had zero tower and foul points. Thus the 32-point auto deficit was partly recovered by a 25-point teleop advantage, leaving a seven-point loss. This supports prioritizing **alliance auto reliability and coordination**; it does not prove which robot caused the deficit or that one specific code fix would have won. [Detailed Playoff 6 scorecard](https://www.thebluealliance.com/match/2026cass_sf6m1).

Q66 is a different type of match: auto 35–73, teleop Fuel 80–375 and 45 foul points credited to the opponent, producing 115–493. The public scorecard cannot assign those alliance totals, misses, penalties or downtime to 5805 alone. Treat it as a priority review target for synchronized logs/video, not evidence that all 378 points were a Numbers software problem. [Detailed Q66 scorecard](https://www.thebluealliance.com/match/2026cass_qm66).

## Priorities supported by this evidence

These are engineering recommendations, not conclusions that were observed on video.

1. **Make the auto's second collection and first scoring opportunity repeatable before raising speed.** The elimination auto deficit and Match13 xAuto estimate make auto worth improving. Measure successful crossings, time stopped at each gate, confirmed intake clearance, time to first actual feed and second-pass admission. Retain obstacle, pose, carriage and shooting protections. A faster request that increases failed crossings can reduce expected output.
2. **Separate waiting for position from waiting for mechanisms.** Record carriage position/current and stow reason alongside path progress; record requested/measured RPM and each readiness blocker alongside actual feeder state. This distinguishes a late carriage, poor tracking, pose loss and shooter recovery. Public match points cannot make that diagnosis. Keep prespin and safe collection overlapped with travel, with feeding closed until the normal shot guards pass.
3. **Coordinate with partners before choosing a route.** Alliance 7 included TorBots1197. Agree on intake lanes, traversal order, who owns central Fuel and who clears traffic. Benchmark a compatible conservative route against the two-pass route with realistic partner occupancy; compare expected completed scoring, not empty-field best time.
4. **Treat moving-shot accuracy as measured performance.** Establish standing loaded accuracy, then low-speed longitudinal and lateral motion, then yaw. Log real accepted camera capture times, measured chassis velocity, target heading, hood tracking, RPM loss and shot/readiness transitions. CANrange42 bulk occupancy is not a shot counter; a hopper-empty event cannot supply an individual made-shot total.
5. **Use a small match review sheet.** For each robot: completed auto tasks, accepted/failed crossings, cycles, estimated Fuel delivered with a stated observation method, dead time and cause, penalties attributable from video, and partner interference. Review P6 and Q24 first for close outcomes, Q66 for reliability, and Q56/Q61 for successful alliance configurations. Preserve the source/deployment SHA so today's candidate is not credited with last weekend's results.

## Primary-source odometry lessons, pinned to reviewed versions

No foreign implementation or dependency was copied into Catalyst or Numbers. These are original design recommendations informed by reading public team code. None of these references proves traction observability from drive wheels alone.

### 6328 Mechanical Advantage: RobotCode2026Public

Reviewed commit **5faa7595c81d8cf7bd28dec9aa9431c96ad9d86b**, September 30, 2026. [Pinned RobotState.java](https://github.com/Mechanical-Advantage/RobotCode2026Public/blob/5faa7595c81d8cf7bd28dec9aa9431c96ad9d86b/src/main/java/org/littletonrobotics/frc2026/RobotState.java#L132-L250).

The source builds translation twist from cumulative module positions, replaces twist rotation with available gyro delta, integrates with an SE(2) exponential, and buffers timestamped odometry. Vision is corrected at capture time and carried forward. Its pitch/roll-dependent translation scaling includes a tuned 25-degree heuristic; that is not a universal physical calibration.

**Lesson for our design:** retain coherent raw-gyro/wheel intervals and capture-time vision history; test curved travel and delayed fixes. Investigate an incline-aware displacement model against measured bump data rather than copying 6328's attenuation. Verify our Pigeon orientation and sensor offset first. An accelerometer cannot distinguish rest from established constant velocity, and wheel consensus cannot detect uniform wheelspin by itself.

### 254 The Cheesy Poofs: FRC-2025-Public

Reviewed commit **ae1aa582b1cadb8462e6cb90718880d11a8f42b1**, September 9, 2025. This is deliberately labeled a prior-season architecture reference, not claimed 2026 deployed code. [Pinned RobotState.java](https://github.com/Team254/FRC-2025-Public/blob/ae1aa582b1cadb8462e6cb90718880d11a8f42b1/src/main/java/com/team254/frc2025/RobotState.java#L125-L204).

The source keeps measured, desired and fused chassis velocities separate, maintains timestamped motion histories, and predicts a future pose using a measured-velocity twist. That separation matters when a robot is commanded to move but its wheels slip or it is blocked.

**Lesson for our design:** distinguish commanded velocity, instantaneous measured velocity, interval-average displacement velocity and independently validated ground motion. Do not compare an interval mean against an end-of-interval acceleration prediction. Add deterministic acceleration/reversal, wheelspin, curved-travel, collision and delayed-reacquisition tests. A predicted pose must never refresh the accepted-camera clock or independently authorize feeding.

### Bounded next programming step

After the current correctness fixes pass, evaluate velocity-aware lookahead and stopping envelopes using the same fresh shared motion snapshot. Benchmark actual gate dwell and path completion against the existing controller. Keep lane/footprint limits, existing maximum motor/current settings, elapsed auto deadlines and shot gates. Do not raise acceleration using an unmeasured friction coefficient or guessed center of mass. Promote any controller improvement only after both-alliance simulation and controlled carpet checks.

## Evidence limitations

The researched TBA pages for [Q7](https://www.thebluealliance.com/match/2026cass_qm7), [Q66](https://www.thebluealliance.com/match/2026cass_qm66) and [Playoff 6](https://www.thebluealliance.com/match/2026cass_sf6m1) report no linked match video. A public search did not identify a playable recording that was reviewed here. **No match footage was watched for this report.** Earlier desktop auto/practice clips and robot-specific log investigations must be labeled separately; they cannot silently stand in for all SoCal matches.

The public data verifies ranking, selection, alliance results and model estimates. It does not establish Numbers' personal Fuel counts, shot accuracy, defense quality, individual foul responsibility, which revision ran in every match, or the cause of each loss. Reconstructed scouting, synchronized match footage and exact robot logs are needed for those claims.
