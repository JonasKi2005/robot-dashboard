# Requirements

## Tasks for Core
 - Connect to the STM via USB (20Hz baude rate)
 - Send commands defined in [Commands](#commands-to-send)
 - Receive data that is received from 
  [Commands](#commands-to-receive)
  - Rotate each joint of a certain angle
  - Move joints for a specific amount of steps
  - Set acceleration, speed, and IRUN, IHOLD
  - Change direction   

## Task for GUI
- Display the URDF model of the robot
- Control elements for each joint
- Information about each joint
- Show current FPS
- Small log window

## Commands to send
#### Structure

| SYNC | node | CMD | value | crc |
| :--- | :---: | :---: | :---: | ---: |
| 1 Byte | 1 Byte | 1 Byte | 2 Byte | 1 Byte |

SNYC: Sync byte (0xA5)

node: Joint that the command should reach

CMD: [CMD](#cmd)

value: value for the command

crc: crc byte (added by the usb lib)

#### CMD
- MV = 0x01  - relative move by value microsteps, sign from the direction bit 
- SP = 0x02  - soft stop
- DR = 0x03  - toggle the direction bit
- EN = 0x04  - energise
- DI = 0x05  - de-energise, motor freewheels
- CU = 0x06  - currents: value = IRUN | IHOLD << 8, GLOBALSCALER -> full scale
- VM = 0x07  - ramp speed: VMAX = value * 8
- AC = 0x08  - ramp acceleration: A1 = AMAX = D1 = DMAX = value

## Commands to receive
#### Structure

| SYNC | node | flag | xactual | drv_status | ramp_stat | crc |
| --- | --- | --- | --- | --- | --- | --- |
| 1 Byte | 1 Byte | 1 Byte | 4 Byte | 4 Byte | 4 Byte | 1 Byte |

SYNC: Sync byte (0x5A)

node: Index of Joint

flag: [Flag](#flag)

xactual: value

drv_status: Status of joint (see tmc2540 datasheet)

ramp_stat: Ramp status

crc: crc byte

#### Flag
- DIRECTION = 0x01
- STOPPING = 0x02
- VZERO = 0x04
- POSITION_REACHED = 0x08
- VELOCITY_REACHED = 0x10
- ENABLED = 0x20
- FAULT = 0x40
- COMM_OK = 0x80