# Mini ADAS: Car Safety System with STM32

Buta Noris Ionuț

Automatic Emergency Braking (AEB) and Electronic Stability Program (ESP)

This project is a prototype of a driver assistance system (ADAS). A DC motor is the car. The system helps the driver automatically: it brakes when there is an obstacle in front, and it reduces the speed on a dangerous slope. I wrote the project in C++.

### Project video

[![Project video](https://img.youtube.com/vi/6T_DxWhUW28/hqdefault.jpg)](https://youtube.com/shorts/6T_DxWhUW28)

## How it works

**Gas pedal.** A potentiometer is the gas pedal. In normal conditions, the motor speed follows the pedal.

**Emergency brake (AEB).** The ultrasonic radar measures the distance in front all the time. If an obstacle is closer than 15 cm, the system ignores the pedal: it stops the motor and turns on a sound alarm (buzzer).

**Stability control (ESP).** The MPU6050 sensor measures the slope of the car. If the slope is more than 20 degrees, the system limits the motor to 30%, so the car does not lose control.

**Dashboard.** The OLED screen shows the speed, the distance and the state of AEB and ESP. A 74HC595 shift register controls 8 LEDs that show the speed.

## Components

- Nucleo-L476RG board (STM32L476RG microcontroller)
- HC-SR04 ultrasonic sensor: the front radar
- MPU6050 accelerometer: measures the slope (pitch)
- L293D motor driver and a DC motor: the car
- 50k potentiometer: the gas pedal
- SSD1306 OLED display, 128 x 64 pixels, I2C
- 74HC595 shift register and 8 LEDs: the speed bar
- Buzzer: the alarm for AEB

## Pins (set in STM32CubeMX)

- PA0 (A0 on the Nucleo): ADC1 channel 5, the middle pin of the potentiometer. The other two pins go to 3.3V and GND.
- PB3 (D3): PWM from TIM2 channel 2, to the EN pin of the L293D (motor speed)
- PB4 (D5) and PB5 (D4): the two direction inputs of the L293D
- PA10 (D2): Trig of the HC-SR04
- PB10 (D6): Echo of the HC-SR04
- PA8 (D7), PA9 (D8) and PC7 (D9): Data, Clock and Latch of the 74HC595
- PB6 (D10): PWM from TIM4 channel 1, to the buzzer
- PB8 (D15) and PB9 (D14): I2C1 SCL and SDA, for the MPU6050 and the OLED

The MPU6050 (address 0x68) and the OLED (address 0x3C) use the same I2C bus, at 400 kHz. The system clock of the STM32 is 80 MHz.

I also turned on the DWT unit of the CPU. It counts the clock cycles (80 cycles = 1 microsecond), so I can make the exact 10 microsecond pulse that the HC-SR04 needs and measure the echo time. HAL_Delay works only in milliseconds.

## Calculations

**Gas pedal.** The ADC has 12 bits, so the value is from 0 to 4095 (2^12 - 1 = 4095):

Pedal (%) = ADC / 4095 * 100

Example: ADC = 2048 gives 50.0%.

**Motor.** TIM2 makes the PWM signal for the motor:

PWM frequency = 80 MHz / (Prescaler + 1) / (ARR + 1) = 80 MHz / 80 / 1000 = 1 kHz

The speed in percent goes to the CCR register (from 0 to 999):

CCR = Speed (%) / 100 * 999

Example: 50% gives CCR = 499. With the ESP limit (30%) the CCR is 299.

**Radar.** The HC-SR04 keeps the Echo pin HIGH while the sound goes to the obstacle and comes back. I measure this time with the DWT (cycles / 80 = microseconds). From the datasheet:

Distance (cm) = Echo time (microseconds) / 58

Example: an echo of 1160 microseconds means 20 cm. I wait at most 30000 microseconds (30 ms), so the radar can see up to about 517 cm (30000 / 58). If there is no echo, the screen shows "----".

**Slope.** The MPU6050 gives the acceleration on the X and Z axes. At 1 g the value is 16384. I divide by 16384 to get g, and then I calculate the angle with atan2:

Angle (degrees) = atan2(X, Z) * 180 / pi

When the car is flat, X is 0 and Z is 1 g, so the angle is 0 degrees.

**LED bar.** There are 8 LEDs for 100%, so every LED means 12.5%:

Number of LEDs = Speed (%) / 12.5

Example: 50% gives 4 LEDs.

**Buzzer.** TIM4 makes the sound:

Sound frequency = 80 MHz / (0 + 1) / (65535 + 1) = about 1.2 kHz

For the sound I write 32767 in the CCR register, which is half of the period (50%). For silence I write 0.

## Safety rules

In every loop the program starts from the pedal value, then:

1. ESP: if the slope is more than 20 degrees, the speed is limited to 30%.
2. AEB: if an obstacle is closer than 15 cm, the speed is 0, the motor stops and the buzzer sounds.

AEB comes last, so it has the highest priority: when it is active, the motor stops, even if the pedal is pressed. When AEB was active in the last loop, ESP does nothing.

## OLED screen

The screen is updated every 100 ms and shows:

```
Mini_ADAS
Motor:  19.5%
Radar:  16.8 cm
AEB:OFF  ESP: ON
```

- line 1: the name of the project
- line 2: the speed of the motor in percent
- line 3: the distance from the radar ("----" when there is no echo)
- line 4: the state of AEB and ESP
- line 5: "!! BRAKE !!" when the emergency brake is active

Sometimes the I2C bus was blocked and the screen stopped changing. So before every update I check I2C. If it is not ready, I restart I2C and the OLED.

## How the code works

All my code is in `Core/Src/main.cpp`. Every part of the car is a C++ class:

- `Pedal`: reads the potentiometer in percent
- `Motor`: sets the speed (PWM) and the direction pins of the L293D
- `Radar`: measures the distance with the HC-SR04
- `TiltSensor`: reads the slope from the MPU6050
- `Buzzer`: turns the alarm on and off
- `Dashboard`: shows the speed on the 8 LEDs and the values on the OLED
- `Car`: the main class. It uses all the other classes and applies the safety rules.

After the start, the main loop calls `car.update()` and then waits 60 ms. In `update()` the car:

1. reads the pedal, the radar and the slope
2. applies ESP and AEB
3. sends the speed to the motor and to the LED bar
4. updates the OLED every 100 ms

For the OLED I used the [stm32-ssd1306](https://github.com/afiskon/stm32-ssd1306) library. Its settings are in `Core/Inc/ssd1306_conf.h`.

## Files

- `Core/Src/main.cpp`: my code (all the classes and the main loop)
- `Core/Src/ssd1306.c` and `Core/Src/ssd1306_fonts.c`: the OLED library
- `mini_radar.ioc`: the STM32CubeMX configuration
- `Drivers`: the HAL and CMSIS files from ST
