# MD-7 Board B — FOC Firmware

Field-oriented-control firmware for the MD-7 Board B motor stage: FOC current and velocity loops, MT6701 angle sensing, cascade position control, and the board-to-board UART protocol.

## ⚠️ Before you edit the FOC code

The FOC code in [main/motor_control_b.cpp](main/motor_control_b.cpp), [main/motor_control_b.h](main/motor_control_b.h), [main/motor_cascade.cpp](main/motor_cascade.cpp), and [main/motor_cascade.h](main/motor_cascade.h) is **already properly tested and optimized for this hardware**. Gains, limits, and loop timing were tuned against the MD-7 motor, encoder, and power stage, and the code has been validated on the real board.

**Only edit the FOC code if you know what you are doing.** If you do change it, treat the tuning as invalidated: re-check the current and velocity limits, and re-verify the loops on hardware before trusting the result.

> [!WARNING]
> **Passing invalid commands to the FOC code, or flashing non-professional and untested FOC changes, can permanently damage the hardware.** In the worst case, wrong FOC current limits, gains, or commutation settings will burn out the motor, driver, or power stage, and destroy the board.

> [!CAUTION]
> **Disclaimer:** modifying the FOC code is done entirely at your own risk. Damage caused by non-professional, unverified, or modified FOC code is not covered by any warranty, and **flashing modified FOC code voids the hardware warranty**.
