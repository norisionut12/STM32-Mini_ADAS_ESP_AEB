/**
  ******************************************************************************
  * @file    main.cpp
  * @brief   Mini ADAS: automatic emergency brake (AEB) and stability control (ESP)
  *          Nucleo-L476RG, HC-SR04 radar, MPU6050, L293D with a DC motor,
  *          potentiometer (gas pedal), 74HC595 with 8 LEDs, buzzer, SSD1306 OLED
  ******************************************************************************
  *
  * What the program does:
  *   The potentiometer is the gas pedal. The main loop does these steps again and again:
  *     1. read the sensors: pedal (ADC), distance (HC-SR04), slope (MPU6050)
  *     2. ESP: on a steep slope (more than 20 degrees) the speed is limited to 30 %
  *     3. AEB: if an obstacle is closer than 15 cm, the motor stops and the buzzer sounds
  *     4. send the speed to the motor and to the LED bar
  *     5. every 100 ms, show the values on the OLED
  *     6. wait 60 ms
  *
  ******************************************************************************
  */
#include "main.h"
#include <cmath>       /* atan2f and fabsf */
#include <stdio.h>     /* snprintf: makes the texts with numbers for the OLED */

/* The OLED library is written in C, so it is included with extern "C" */
extern "C" {
    #include "ssd1306.h"
    #include "ssd1306_fonts.h"
}

/* Handles of the peripherals, made by CubeMX */
ADC_HandleTypeDef hadc1;
I2C_HandleTypeDef hi2c1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim4;
UART_HandleTypeDef huart2;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);

/* ============================================================================
 *  Settings
 * ============================================================================ */

/* Gas pedal (potentiometer) */
#define ADC_MAX_VALUE        4095        /* the ADC has 12 bits: 0 to 4095 */
#define ADC_TIMEOUT_MS       10

/* Motor */
#define MOTOR_CCR_MAX        999         /* TIM2 counts from 0 to 999 */

/* HC-SR04 radar */
#define CPU_MHZ              80          /* the CPU makes 80 cycles in 1 microsecond */
#define RADAR_TIMEOUT_US     30000       /* wait at most 30000 microseconds (30 ms) */
#define RADAR_US_PER_CM      58.0f       /* datasheet: distance (cm) = echo time (us) / 58 */

/* MPU6050 accelerometer */
#define MPU6050_ADDR         (0x68 << 1) /* I2C address 0x68, moved 1 bit to the left for the HAL */
#define MPU6050_REG_PWR      0x6B        /* power register: 0 = wake up */
#define MPU6050_REG_ACCEL    0x3B        /* first acceleration register (X, Y, Z = 6 bytes) */
#define MPU6050_LSB_PER_G    16384.0f    /* range +-2 g: 1 g = 16384 */
#define I2C_TIMEOUT_MS       10

/* Buzzer */
#define BUZZER_DUTY_50PCT    32767       /* TIM4 counts to 65535, so 32767 is half (50 %) */

/* Safety systems */
#define AEB_DISTANCE_CM      15.0f       /* obstacle closer than this: emergency brake */
#define ESP_ANGLE_DEGREES    20.0f       /* slope steeper than this: limit the speed */
#define ESP_MAX_PERCENT      30.0f       /* speed limit on a steep slope */

/* Timing */
#define OLED_INTERVAL_MS     100         /* update the OLED every 100 ms */
#define LOOP_DELAY_MS        60          /* pause at the end of every loop */

/* ============================================================================
 *  Pedal: the gas pedal is a potentiometer on the ADC
 * ============================================================================ */
class Pedal {
private:
    ADC_HandleTypeDef* _hadc;

public:
    Pedal(ADC_HandleTypeDef* hadc) {
        _hadc = hadc;
    }

    /* Makes one ADC conversion and changes it to percent (0 to 100 %) */
    float readPercent() {
        HAL_ADC_Start(_hadc);

        if (HAL_ADC_PollForConversion(_hadc, ADC_TIMEOUT_MS) != HAL_OK) {
            HAL_ADC_Stop(_hadc);
            return 0.0f;    /* no reading: 0 %, so the car does not move */
        }

        uint16_t rawValue = HAL_ADC_GetValue(_hadc);
        HAL_ADC_Stop(_hadc);

        return ((float)rawValue / ADC_MAX_VALUE) * 100.0f;
    }
};

/* ============================================================================
 *  Motor: DC motor with the L293D
 *    the PWM signal sets the speed, two pins set the direction
 * ============================================================================ */
class Motor {
private:
    TIM_HandleTypeDef* _htim;
    uint32_t _channel;
    GPIO_TypeDef* _dirPort1;
    uint16_t _dirPin1;
    GPIO_TypeDef* _dirPort2;
    uint16_t _dirPin2;

public:
    Motor(TIM_HandleTypeDef* htim, uint32_t channel,
          GPIO_TypeDef* dirPort1, uint16_t dirPin1,
          GPIO_TypeDef* dirPort2, uint16_t dirPin2) {
        _htim = htim;
        _channel = channel;
        _dirPort1 = dirPort1;
        _dirPin1 = dirPin1;
        _dirPort2 = dirPort2;
        _dirPin2 = dirPin2;
    }

    /* Starts the PWM signal, with the motor stopped */
    void init() {
        HAL_TIM_PWM_Start(_htim, _channel);
        stop();
    }

    /* Sets the speed in percent (0 to 100 %). The motor always goes forward. */
    void setSpeed(float percent) {
        /* Keep the value between 0 and 100 */
        if (percent < 0.0f) {
            percent = 0.0f;
        }
        if (percent > 100.0f) {
            percent = 100.0f;
        }

        /* Percent to the CCR register: 100 % = 999, 50 % = 499 */
        uint32_t ccr = (uint32_t)((percent / 100.0f) * MOTOR_CCR_MAX);

        /* Direction: forward (first pin HIGH, second pin LOW) */
        HAL_GPIO_WritePin(_dirPort1, _dirPin1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(_dirPort2, _dirPin2, GPIO_PIN_RESET);

        __HAL_TIM_SET_COMPARE(_htim, _channel, ccr);
    }

    /* Stops the motor: PWM = 0 and both direction pins LOW */
    void stop() {
        __HAL_TIM_SET_COMPARE(_htim, _channel, 0);
        HAL_GPIO_WritePin(_dirPort1, _dirPin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(_dirPort2, _dirPin2, GPIO_PIN_RESET);
    }
};

/* ============================================================================
 *  Radar: HC-SR04 ultrasonic sensor
 *    a 10 microsecond pulse on Trig starts a measurement, then the sensor keeps
 *    Echo HIGH for a time that grows with the distance
 * ============================================================================ */
class Radar {
private:
    GPIO_TypeDef* _trigPort;
    uint16_t _trigPin;
    GPIO_TypeDef* _echoPort;
    uint16_t _echoPin;

public:
    Radar(GPIO_TypeDef* trigPort, uint16_t trigPin,
          GPIO_TypeDef* echoPort, uint16_t echoPin) {
        _trigPort = trigPort;
        _trigPin = trigPin;
        _echoPort = echoPort;
        _echoPin = echoPin;
    }

    /* The HC-SR04 needs a pulse of exactly 10 microseconds. HAL_Delay works only in
     * milliseconds, so I use the DWT unit of the CPU: it counts the clock cycles
     * (80 cycles = 1 microsecond). */
    void init() {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;    /* turn on the DWT unit */
        DWT->CYCCNT = 0;                                   /* cycle counter = 0 */
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;               /* start counting */

        HAL_GPIO_WritePin(_trigPort, _trigPin, GPIO_PIN_RESET);    /* Trig LOW at the start */
    }

    /* Measures the distance in centimeters. Returns -1 if there is no valid echo. */
    float measureDistanceCm() {
        /* Pulse of 10 microseconds on Trig: this starts the measurement */
        HAL_GPIO_WritePin(_trigPort, _trigPin, GPIO_PIN_RESET);
        delayMicroseconds(2);
        HAL_GPIO_WritePin(_trigPort, _trigPin, GPIO_PIN_SET);
        delayMicroseconds(10);
        HAL_GPIO_WritePin(_trigPort, _trigPin, GPIO_PIN_RESET);

        /* Wait for Echo to go HIGH (at most 30 ms) */
        uint32_t waitStart = DWT->CYCCNT;
        while (HAL_GPIO_ReadPin(_echoPort, _echoPin) == GPIO_PIN_RESET) {
            if ((DWT->CYCCNT - waitStart) / CPU_MHZ > RADAR_TIMEOUT_US) {
                return -1.0f;    /* no echo: no object */
            }
        }

        /* Measure how long Echo stays HIGH (at most 30 ms) */
        uint32_t echoStart = DWT->CYCCNT;
        while (HAL_GPIO_ReadPin(_echoPort, _echoPin) == GPIO_PIN_SET) {
            if ((DWT->CYCCNT - echoStart) / CPU_MHZ > RADAR_TIMEOUT_US) {
                return -1.0f;    /* echo too long: object too far or error */
            }
        }
        uint32_t echoStop = DWT->CYCCNT;

        /* Echo time in microseconds, then divided by 58 to get centimeters */
        float echoMicroseconds = (float)(echoStop - echoStart) / (float)CPU_MHZ;
        return echoMicroseconds / RADAR_US_PER_CM;
    }

private:
    /* Waits a few microseconds: counts the CPU cycles with the DWT */
    void delayMicroseconds(uint32_t us) {
        uint32_t start = DWT->CYCCNT;
        uint32_t cyclesNeeded = us * CPU_MHZ;
        while ((DWT->CYCCNT - start) < cyclesNeeded) {
        }
    }
};

/* ============================================================================
 *  Dashboard: 8 LEDs on a 74HC595 shift register (speed bar) and the OLED
 *    74HC595: PA8 = Data, PA9 = Clock, PC7 = Latch
 *    OLED SSD1306: I2C1 (PB8 = SCL, PB9 = SDA)
 * ============================================================================ */
class Dashboard {
private:
    GPIO_TypeDef* _dataPort;
    uint16_t _dataPin;
    GPIO_TypeDef* _clockPort;
    uint16_t _clockPin;
    GPIO_TypeDef* _latchPort;
    uint16_t _latchPin;
    I2C_HandleTypeDef* _hi2c;

public:
    Dashboard(GPIO_TypeDef* dataPort, uint16_t dataPin,
              GPIO_TypeDef* clockPort, uint16_t clockPin,
              GPIO_TypeDef* latchPort, uint16_t latchPin,
              I2C_HandleTypeDef* hi2c) {
        _dataPort = dataPort;
        _dataPin = dataPin;
        _clockPort = clockPort;
        _clockPin = clockPin;
        _latchPort = latchPort;
        _latchPin = latchPin;
        _hi2c = hi2c;
    }

    /* Starts the OLED with a black screen and turns off all the LEDs */
    void init() {
        ssd1306_Init();
        ssd1306_Fill(Black);
        ssd1306_UpdateScreen();
        updateLeds(0.0f);
    }

    /* LED bar: more speed = more LEDs ON */
    void updateLeds(float motorPercent) {
        uint8_t leds = percentToLeds(motorPercent);

        /* Latch LOW, send the 8 bits, then latch HIGH: the 74HC595 shows the new bits */
        HAL_GPIO_WritePin(_latchPort, _latchPin, GPIO_PIN_RESET);
        sendByte(leds);
        HAL_GPIO_WritePin(_latchPort, _latchPin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(_latchPort, _latchPin, GPIO_PIN_RESET);
    }

    /* Shows the main values on the OLED.
     * Sometimes the I2C bus was blocked and the screen stopped changing. So if I2C is not
     * ready, I restart I2C and the OLED, and this update is skipped. */
    void showOled(float speed, float distance, bool aebOn, bool espOn) {
        if (HAL_I2C_GetState(_hi2c) != HAL_I2C_STATE_READY) {
            HAL_I2C_DeInit(_hi2c);
            HAL_I2C_Init(_hi2c);
            ssd1306_Init();
            return;
        }

        char line[24];    /* snprintf writes every line here */

        ssd1306_Fill(Black);    /* clear the whole buffer */

        /* Line 1: name of the project */
        ssd1306_SetCursor(0, 0);
        snprintf(line, sizeof(line), "Mini_ADAS");
        ssd1306_WriteString(line, Font_7x10, White);

        /* Line 2: speed of the motor in percent */
        ssd1306_SetCursor(0, 14);
        snprintf(line, sizeof(line), "Motor: %5.1f%%", speed);
        ssd1306_WriteString(line, Font_7x10, White);

        /* Line 3: distance from the radar ("----" = no valid echo) */
        ssd1306_SetCursor(0, 28);
        if (distance < 0.0f) {
            snprintf(line, sizeof(line), "Radar: ----  cm");
        } else {
            snprintf(line, sizeof(line), "Radar: %5.1f cm", distance);
        }
        ssd1306_WriteString(line, Font_7x10, White);

        /* Line 4: state of AEB and ESP */
        ssd1306_SetCursor(0, 42);
        snprintf(line, sizeof(line), "AEB:%s  ESP:%s",
                 aebOn ? " ON" : "OFF",
                 espOn ? " ON" : "OFF");
        ssd1306_WriteString(line, Font_7x10, White);

        /* Line 5: a big warning when the emergency brake is ON */
        if (aebOn) {
            ssd1306_SetCursor(20, 54);
            snprintf(line, sizeof(line), "!! BRAKE !!");
            ssd1306_WriteString(line, Font_7x10, White);
        }

        ssd1306_UpdateScreen();    /* send the buffer to the OLED */
    }

private:
    /* Sends 8 bits to the 74HC595, the highest bit first.
     * For every bit: put the bit on Data, then make a pulse on Clock. */
    void sendByte(uint8_t data) {
        for (int i = 7; i >= 0; i--) {
            GPIO_PinState bit = ((data >> i) & 0x01) ? GPIO_PIN_SET : GPIO_PIN_RESET;
            HAL_GPIO_WritePin(_dataPort, _dataPin, bit);

            HAL_GPIO_WritePin(_clockPort, _clockPin, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(_clockPort, _clockPin, GPIO_PIN_SET);
            HAL_GPIO_WritePin(_clockPort, _clockPin, GPIO_PIN_RESET);
        }
    }

    /* How many LEDs are ON: one LED for every 12.5 %.
     * Example: 50 % gives 4 LEDs = 0b00001111 */
    uint8_t percentToLeds(float percent) {
        if (percent < 0.0f) {
            percent = 0.0f;
        }
        if (percent > 100.0f) {
            percent = 100.0f;
        }

        uint8_t ledCount = (uint8_t)(percent / 12.5f);
        if (ledCount > 8) {
            ledCount = 8;
        }

        if (ledCount == 0) {
            return 0x00;    /* all LEDs OFF */
        }
        if (ledCount == 8) {
            return 0xFF;    /* all LEDs ON */
        }

        /* (1 << n) - 1 gives n bits of 1, for example (1 << 4) - 1 = 0b00001111 */
        return (uint8_t)((1 << ledCount) - 1);
    }
};

/* ============================================================================
 *  TiltSensor: the MPU6050 accelerometer measures the slope of the car (pitch)
 * ============================================================================ */
class TiltSensor {
private:
    I2C_HandleTypeDef* _hi2c;
    int16_t _accelX;
    int16_t _accelZ;

public:
    TiltSensor(I2C_HandleTypeDef* hi2c) {
        _hi2c = hi2c;
        _accelX = 0;
        _accelZ = 0;
    }

    /* The MPU6050 starts in sleep mode: writing 0 in the power register wakes it up */
    void init() {
        uint8_t data[2] = { MPU6050_REG_PWR, 0x00 };
        HAL_I2C_Master_Transmit(_hi2c, MPU6050_ADDR, data, 2, I2C_TIMEOUT_MS);
        HAL_Delay(10);    /* a short wait, so the sensor can wake up */
    }

    /* Slope in degrees, from the X and Z axes. Returns 0 if the sensor does not answer. */
    float readPitchDegrees() {
        if (!readAcceleration()) {
            return 0.0f;
        }

        /* Raw values to g (1 g = the gravity of the Earth) */
        float ax = (float)_accelX / MPU6050_LSB_PER_G;
        float az = (float)_accelZ / MPU6050_LSB_PER_G;

        /* atan2 gives the angle in radians, then I change it to degrees */
        float angleRad = atan2f(ax, az);
        return angleRad * (180.0f / 3.14159265f);
    }

private:
    /* Reads the 6 bytes of acceleration: X, Y and Z, 2 bytes for every axis */
    bool readAcceleration() {
        uint8_t reg = MPU6050_REG_ACCEL;

        /* First send the address of the first register */
        if (HAL_I2C_Master_Transmit(_hi2c, MPU6050_ADDR, &reg, 1, I2C_TIMEOUT_MS) != HAL_OK) {
            return false;
        }

        /* Then read the 6 bytes */
        uint8_t buffer[6] = {0};
        if (HAL_I2C_Master_Receive(_hi2c, MPU6050_ADDR, buffer, 6, I2C_TIMEOUT_MS) != HAL_OK) {
            return false;
        }

        /* Two bytes make one value (the first byte is the high part). Y is not needed. */
        _accelX = (int16_t)((buffer[0] << 8) | buffer[1]);
        _accelZ = (int16_t)((buffer[4] << 8) | buffer[5]);
        return true;
    }
};

/* ============================================================================
 *  Buzzer: a PWM signal makes the sound (50 % duty = sound, 0 % = silent)
 * ============================================================================ */
class Buzzer {
private:
    TIM_HandleTypeDef* _htim;
    uint32_t _channel;
    bool _on;

public:
    Buzzer(TIM_HandleTypeDef* htim, uint32_t channel) {
        _htim = htim;
        _channel = channel;
        _on = false;
    }

    /* Starts the PWM signal, silent at the start */
    void init() {
        HAL_TIM_PWM_Start(_htim, _channel);
        __HAL_TIM_SET_COMPARE(_htim, _channel, 0);
    }

    void turnOn() {
        if (!_on) {
            __HAL_TIM_SET_COMPARE(_htim, _channel, BUZZER_DUTY_50PCT);
            _on = true;
        }
    }

    void turnOff() {
        if (_on) {
            __HAL_TIM_SET_COMPARE(_htim, _channel, 0);
            _on = false;
        }
    }
};

/* ============================================================================
 *  Car: uses all the parts above and decides what the motor does
 *    AEB (Automatic Emergency Braking): stops the motor if an obstacle is too close
 *    ESP (Electronic Stability Program): limits the speed on a steep slope
 * ============================================================================ */
class Car {
private:
    /* The parts of the car. The & means the car uses the same objects that are
     * made below (it does not make copies of them). */
    Pedal& _pedal;
    Motor& _motor;
    Radar& _radar;
    Dashboard& _dashboard;
    TiltSensor& _tiltSensor;
    Buzzer& _buzzer;

    /* The state of the car */
    bool _aebOn;
    bool _espOn;
    float _motorCommand;        /* speed sent to the motor, in percent */
    float _distanceCm;          /* last distance from the radar */
    float _angleDegrees;        /* last slope from the MPU6050 */
    uint32_t _lastOledUpdate;   /* time of the last OLED update, in ms */

public:
    Car(Pedal& pedal, Motor& motor, Radar& radar,
        Dashboard& dashboard, TiltSensor& tiltSensor, Buzzer& buzzer)
        : _pedal(pedal), _motor(motor), _radar(radar),
          _dashboard(dashboard), _tiltSensor(tiltSensor), _buzzer(buzzer)
    {
        _aebOn = false;
        _espOn = false;
        _motorCommand = 0.0f;
        _distanceCm = -1.0f;
        _angleDegrees = 0.0f;
        _lastOledUpdate = 0;
    }

    /* Starts all the parts */
    void init() {
        _radar.init();
        _tiltSensor.init();
        _motor.init();
        _buzzer.init();
        _dashboard.init();
    }

    /* One loop: read the sensors, apply the safety rules, command the motor */
    void update() {
        /* 1. Read the sensors */
        float pedalPercent = _pedal.readPercent();
        _distanceCm = _radar.measureDistanceCm();
        _angleDegrees = _tiltSensor.readPitchDegrees();

        /* 2. Start from what the driver asks with the pedal */
        float command = pedalPercent;

        /* 3. Safety rules: ESP first, then AEB. AEB is the most important,
         *    so it comes last and can set the command to 0. */
        checkEsp(_angleDegrees, command);
        checkAeb(_distanceCm, command);

        _motorCommand = command;

        /* 4. Command the motor */
        if (_aebOn) {
            _motor.stop();
        } else {
            _motor.setSpeed(_motorCommand);
        }

        /* 5. LED bar: in every loop, because it is fast */
        _dashboard.updateLeds(_motorCommand);

        /* 6. OLED: only every 100 ms, because it is slow */
        if ((HAL_GetTick() - _lastOledUpdate) >= OLED_INTERVAL_MS) {
            _dashboard.showOled(_motorCommand, _distanceCm, _aebOn, _espOn);
            _lastOledUpdate = HAL_GetTick();
        }
    }

private:
    /* ESP: slope steeper than 20 degrees: the command is limited to 30 %.
     * Here _aebOn still has the value from the last loop (AEB is checked after ESP).
     * If AEB was ON, ESP does nothing, because AEB has priority.
     * command has & , so this function can change it. */
    void checkEsp(float angle, float& command) {
        if (_aebOn) {
            _espOn = false;
            return;
        }

        if (fabsf(angle) > ESP_ANGLE_DEGREES) {
            _espOn = true;
            if (command > ESP_MAX_PERCENT) {
                command = ESP_MAX_PERCENT;
            }
        } else {
            _espOn = false;
        }
    }

    /* AEB: obstacle closer than 15 cm: the command is 0 and the buzzer sounds.
     * A distance of -1 means no valid echo, so it is not an obstacle. */
    void checkAeb(float distance, float& command) {
        bool obstacle = (distance > 0.0f) && (distance < AEB_DISTANCE_CM);

        if (obstacle) {
            _aebOn = true;
            command = 0.0f;    /* 0, even if the pedal is pressed */
            _buzzer.turnOn();
        } else {
            _aebOn = false;
            _buzzer.turnOff();
        }
    }
};

/* ============================================================================
 *  The parts of the car (the pins are set in mini_radar.ioc)
 * ============================================================================ */

/* Gas pedal: potentiometer on ADC1 (PA0, channel 5) */
Pedal pedal(&hadc1);

/* Motor: PWM on TIM2 channel 2 (PB3), direction on PB4 and PB5 */
Motor motor(&htim2, TIM_CHANNEL_2, GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_5);

/* HC-SR04 radar: Trig on PA10, Echo on PB10 */
Radar radar(GPIOA, GPIO_PIN_10, GPIOB, GPIO_PIN_10);

/* Dashboard: 74HC595 (Data PA8, Clock PA9, Latch PC7) and the OLED on I2C1 */
Dashboard dashboard(GPIOA, GPIO_PIN_8, GPIOA, GPIO_PIN_9, GPIOC, GPIO_PIN_7, &hi2c1);

/* MPU6050 on I2C1 */
TiltSensor tiltSensor(&hi2c1);

/* Buzzer: PWM on TIM4 channel 1 (PB6) */
Buzzer buzzer(&htim4, TIM_CHANNEL_1);

/* The car gets all the parts above */
Car car(pedal, motor, radar, dashboard, tiltSensor, buzzer);

/* ============================================================================
 *  main
 * ============================================================================ */
int main(void)
{
  /* CubeMX code: HAL, system clock (80 MHz) and the peripherals */
  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();

  /* Start all the parts of the car */
  car.init();

  while (1)
  {
    car.update();                /* sensors, ESP and AEB, motor, LEDs, OLED */
    HAL_Delay(LOOP_DELAY_MS);    /* wait 60 ms */
  }
}

/* ============================================================================
 *  CubeMX initialization code (made from mini_radar.ioc)
 * ============================================================================ */

/* System clock: the HSI oscillator (16 MHz) goes to the PLL:
 * 16 MHz / 1 * 10 / 2 = 80 MHz. The timers and I2C1 use this 80 MHz clock. */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ADC1 reads the pedal (potentiometer) on PA0, channel 5, with 12 bits (0 to 4095).
 * One conversion every time HAL_ADC_Start() is called (see Pedal::readPercent). */
static void MX_ADC1_Init(void)
{

  ADC_MultiModeTypeDef multimode = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_2CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

}

/* I2C1 is used for the MPU6050 (address 0x68) and for the OLED (address 0x3C):
 * PB8 = SCL, PB9 = SDA, fast mode (400 kHz). */
static void MX_I2C1_Init(void)
{

  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00F12981;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }

}

/* TIM2 channel 2 makes the PWM signal for the motor on PB3:
 *   frequency = 80 MHz / (Prescaler + 1) / (Period + 1) = 80 MHz / 80 / 1000 = 1 kHz
 *   CCR2 from 0 to 999 sets the speed (see Motor::setSpeed) */
static void MX_TIM2_Init(void)
{

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 79;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(&htim2);

}

/* TIM4 channel 1 makes the sound of the buzzer on PB6:
 *   frequency = 80 MHz / (Prescaler + 1) / (Period + 1) = 80 MHz / 65536 = about 1.2 kHz
 *   CCR1 = 32767 is half of the period (50 %): the buzzer sounds (see Buzzer) */
static void MX_TIM4_Init(void)
{
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  HAL_TIM_MspPostInit(&htim4);

}

/* USART2 is the virtual COM port of the Nucleo (it uses the ST-LINK USB cable).
 * CubeMX adds it by default. This project does not use it. */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }

}

/* GPIO pins (all start LOW):
 *   PA8, PA9, PC7: Data, Clock and Latch of the 74HC595
 *   PA10: Trig of the HC-SR04 (output), PB10: Echo of the HC-SR04 (input)
 *   PB4, PB5: direction of the motor (L293D)
 *   PA5 (green LED LD2) and PC13 (blue button B1) are added by CubeMX for the
 *   Nucleo board. They are not used in this project. */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  HAL_GPIO_WritePin(GPIOA, LD2_Pin|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4|GPIO_PIN_5, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = LD2_Pin|GPIO_PIN_8|GPIO_PIN_9|GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

}

/* Runs when a CubeMX init function fails: the interrupts are stopped
 * and the program stays here */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }

}
#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{

}
#endif
