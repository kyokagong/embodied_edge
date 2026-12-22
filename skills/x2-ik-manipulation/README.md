# x2-ik-manipulation

Self-contained Lingxi X2 Ultra 7-DOF dual-arm visual localization, Inverse Kinematics (14-DOF `arm_pos` + OmniPicker claw), and `control-core` execution skill following `unitree_robotskills` conventions.

## Usage

### Dry-Run (read-only sensing + IK solve, no hardware write)
```bash
python3 skills/x2-ik-manipulation/scripts/run_grasp.py --point-base 0.36 -0.22 0.20 --arm right --dry-run
```

### Offline Unit Tests
```bash
python3 -m unittest discover -s skills/x2-ik-manipulation/tests -v
```
