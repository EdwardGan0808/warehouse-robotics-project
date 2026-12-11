# Experiment records and unresolved presentation differences

Sources: the owner-supplied `dorabot_minions-python3.zip` and the 21-slide “IP Meeting 3” presentation. Images in `docs/images/` are unmodified embedded images from slides 2, 5, 8, 16 and 21 respectively. No simulation was rerun for this documentation update.

## Paired coordination study — do not treat the two sources as reconciled

Archived run conditions: 30 robots, 45 × 20 map with 36 obstacles, 4 loading and 4 unloading ports, LayeredAStar + RVOPlanner, five simulated minutes, paired seeds 42–44.

| Seed | PPT OFF PPH | PPT ON PPH | Archived CSV OFF PPH | Archived CSV ON PPH |
|---:|---:|---:|---:|---:|
| 42 | 1800 | 1672 | 1800 | 672 |
| 43 | 1836 | 772 | 1836 | 72 |
| 44 | 1740 | 660 | 1740 | 660 |

The owner states that the PPT includes updated results. The corresponding updated run records are not yet available here. Slide 17 also prints an ON average of 1368; its three visible ON entries average approximately 1034.7. The archived CSV mean is 468. These figures remain unresolved; no consolidated throughput conclusion is claimed.

Slide 18 labels 4650/3266/4901 as low-progress-related values, while the archived CSV assigns those exact values to `robot_robot_contact_events` (OFF), with zero ON contacts. Its actual low-progress robot-seconds are OFF 542/536/580 and ON 3862/6674/4280. Clarify the updated experiment and metric definition before using the slide to claim reduced stagnation.

The slide 9 statement about retaining throughput is preliminary presentation wording, not a conclusion established by the archived paired runs.

## Data retained

- [Paired run metrics](paired_on_off_20261203_043542/run_results.csv)
- [Scaling run metrics](scaling_on_20261203_054429/run_results.csv)

These compact CSVs preserve metric values from the ZIP. Machine-specific command, log-directory and telemetry-directory columns were omitted. The full original archive remains the source for raw logs and isolated experiment snapshots.

The scaling study has one seed and no completed 70-robot run. Its original report marks consistency checks as false, so the plotted results should remain exploratory until those checks are investigated. Contact episodes, low-progress robot-seconds and stagnation seconds are different measures; low-progress is a diagnostic proxy, not formal deadlock proof.
