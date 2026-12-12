# DIY mini drone – XIAO ESP32-S3

A personal project: a small quadcopter built from scratch, with my own flight firmware and an Android app as the remote control.

Version1: 

![Drone front](img/drone_front.jpg)
![Drone back](img/drone_back.jpg)


https://github.com/user-attachments/assets/704e980e-f666-42e4-bf41-4761753f6d29


## How it works
| Part | Role |
|---|---|
| **Seeed XIAO ESP32-S3** | Main controller: runs the flight firmware (500 Hz loop) and creates its own WiFi network |
| **MPU6500 (GY-521 module)** | Motion sensor for balance: measures tilt and rotation speed |
| **4 × N-channel MOSFET** | Switch the 4 motors on/off with PWM (20 kHz) to control their speed |
| **4 × 8520 coreless motor** | Brushed motors, 2 clockwise + 2 counter-clockwise |
| **1S LiPo 3.7 V** | Battery |
| **Android app** (Kotlin + Jetpack Compose) | Remote control: joysticks or phone gestures, sends commands to the XIAO over **UDP** |

```
Android app ──UDP 50×/s (commands)──▶ XIAO ESP32-S3 ──PWM──▶ MOSFET ──▶ motor (×4)
            ◀─UDP 10×/s (telemetry)──      ▲
                                           │ I2C
                                        MPU6500
```

The XIAO reads the MPU, combines the gyro and accelerometer (complementary filter), runs a 2-stage PID
(angle → rotation speed) and mixes the result into 4 motor powers.

Fail: battery 1s volt drop too low when 4 motor drain the power which cause the xiao to reset

Version2: 
![Drone v2 ](img/drone%20v2.jpg)

I think it because the board and battery too weak on C-rate, so volt drop when 4 motor run
Therefore i buy a cheap drone toy + battery that can fly. Then i remove their board and connect my xiao on top of it to test is it beause my board is the problem or the battery

video test case:


https://github.com/user-attachments/assets/a67a8306-4d1c-4b62-9bf0-e6bf257bf67a



Result: xiao still reset 


i think the main problem, is the chip in the board only use to control though controler not as xiao ( which can emit wifi, upd and other task) so it need a lot less power to runing, instead xiao need way more too -> so xiao still reset eventhough everything is correct.

////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

version3: 
so instead of solder alot of wire, i draw a pcb board with kidcad, also upgrade battery to 2s

the idea is : use battery 2s with 60c-rate, so when 4 motor drain alot of current from battery, it will not cause the shut down of xiao, also xiao only can handle 5v so mpbucket will sit in and reduce the current from 7.4v to 5v

```
battery 2s lihv ──▶mpbucket 5v ──▶ XIAO ESP32-S3 
        
```

![Pcb front](img/pcb_front.jpg)
![Pcb back](img/pcb_back.jpg)

result: the battery 2s + all part put a lot of weight on drone, drone 60g + 38.5g ( battey 2s) = 88.5g. Not idea for 4x 8520 motor( idea is 2:1 so 4x motor 8520 provide about 140 thrust ( if it a brand new one, not so sure from shoppe),so drone should be ~60g to able to fly best)

video result:



https://github.com/user-attachments/assets/ca81bc63-4f68-4d89-b638-15318a339b8d



