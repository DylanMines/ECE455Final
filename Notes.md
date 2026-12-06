# Scenarios from Proposal

- [x] S1: Fixed configuration, single sensor with 360 coverage, threat with 0 velocity.
- [x] S2: Fixed configuration, multiple sensors with limited coverage, threat with 0 velocity.
- [x] S3: S2 + multiple countermeasures, each with a dead zone where they are not permitted to engage. Select the correct countermeasure in addition to solving for the threat.
- [ ] S4: Fixed configuration, multiple sensors and countermeasures with limited coverage, threat with velocity that possibly crosses the field of view of multiple subsystems.
    - [ ] Do a shot across bow
    - [ ] Do a top attack
- [ ] S5: S2 with two vehicles. Threat spotted by vehicle Alpha and defeated by vehicle Bravo. Lock-out region to prevent crossfire.

---

- [ ] Run each sceanario multiple times with random tank config and threat spawn.
    Put a runs in a montage page for presentation

# Bonus

- [x] Controller logic to drive CM to aim at threat
- [ ] saturation attack

# Presentation
- [ ] What/why is APS (active protection)
    - hard vs soft kill
    - ground vehicles are multi frame -> target response is hard
- [ ] Our Robot tree
- [ ] CM controller
    - HW9 -> drive to desired Q instead of 0
        - Positive Kp
    - what happens if you remove the derivative term
- [ ] Scenarios
- [ ] gaps
    - moving tank
    - hitting a bullet with a bullet
    - multi type sensors; sensor error
        - sensor fusion to get resolve single threat
