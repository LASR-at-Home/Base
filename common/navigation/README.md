# Navigation

Navigation helpers built on Nav2.

## Packages

- `lasr_person_following`: multi-person tracker (`person_tracker`) and Nav2-based follower
  (`follow_manager`) used by the `FollowPerson` skill, with simulation test scenarios. See its README.

Point-to-point navigation is done with the `GoToLocation`, `SafeGoToLocation`,
`ContinuousGoToLocation` and `Rotate` skills in `skills`. A simulated Nav2 setup is provided by
`simulation` (`nav.launch.py`).
