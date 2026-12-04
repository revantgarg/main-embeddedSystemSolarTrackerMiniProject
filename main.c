// solar_mppt_tracker.c
// Solar MPPT charge controller with single-axis light tracker
// Board : EK-TM4C123GXL LaunchPad (TM4C123GH6PM), 80 MHz
// Team  : Lokesh Kumar Yarrani, Revant Garg (MTech ESE)
//
// What it does
//   1. Synchronous buck converter (IR2104 + 2 x IRFZ44N), 50 kHz PWM
//   2. MPPT by Perturb and Observe (0.5 % duty step every 20 ms)
//   3. 12 V lead-acid charging: BULK (MPPT) -> ABSORB 14.6 V for 2 h -> FLOAT 13.7 V
//      (values from the battery label, at 27 C), corrected for battery temperature
//   4. Protection: battery over-voltage, over-current, panel-side over-voltage, battery too hot,
//      no battery, night shutdown (each fault prints its cause)
//   5. Tracker: 2 LDRs (east / west, shading vane between them) + servo turn the panel
//      (demo: a dummy panel) toward the brighter side.
//      SERVO_360 = 1: 360-degree MG996R (turn east / west / stop, soft turning limit)
//      SERVO_360 = 0: normal 180-degree servo such as the SG90 (angle 30-150 degrees)
//   6. UART log every 0.5 s on the USB virtual COM port (115200 8N1)
//   7. P-V curve: send 's' on the terminal. The converter sweeps the duty down from 92 % in 0.5 % steps,
//      prints "V,I,P,D" for each point between CURVE_START and CURVE_END, then
//      continues MPPT from the best point. Send 'm' to toggle MPPT / FIXED (same as SW1).
//      plot_mppt.py on the PC draws the curve and the live operating point.
//   8. DS18B20 probe on the battery: temperature in the log, charging voltage corrected
//      by -18 mV per degree C, charging stops above 50 C. Works without the probe too.
//
// Pins
//   PB6  M0PWM0   -> IR2104 IN  (pin 2)   buck PWM, 50 kHz
//   PB7  GPIO     -> IR2104 SD  (pin 3)   1 = driver on, 0 = both MOSFETs off
//   PC4  WT0CCP0  -> servo signal (orange wire), 50 Hz
//   PE3  AIN0     <- panel voltage divider   (22k top, 3.3k bottom)
//   PE2  AIN1     <- ACS712 OUT (panel current), through 1k
//   PE1  AIN2     <- battery voltage divider (22k top, 3.3k bottom)
//   PE5  AIN8     <- LDR east  (LDR to 3.3 V, 10k to GND)
//   PE4  AIN9     <- LDR west  (LDR to 3.3 V, 10k to GND)
//   PD2  GPIO     <-> DS18B20 data (yellow), 4.7k pull-up to 3.3 V
//   PF4  SW1      press: toggle MPPT / FIXED duty (for the comparison demo)
//   PF1 red, PF2 blue, PF3 green: status LEDs
//   PA0, PA1      UART0 (USB)
//
// Power (parts the team has)
//   12 V rail  = the battery, through its 2 A fuse: feeds IR2104 VCC
//   USB 5 V    = LaunchPad VBUS: feeds the ACS712 and the servo
//   (LM2596 set to 5.0 V from the battery rail: optional supply for a bigger servo)
//   LaunchPad  = USB from the laptop (also carries the log)
//
// LEDs
//   green       = charging, MPPT, bulk stage
//   blue        = charging, absorb or float stage
//   red + green = charging in FIXED duty mode
//   red         = fault: over-voltage, over-current or battery too hot (stops for 10 s, then tries again)
//   all off     = waiting (night, no battery or panel too low)
//
// CCS setup: put Timer1A_Handler in the Timer 1A slot (IRQ 21) of the startup file
// (and declare "extern void Timer1A_Handler(void);" at the top of that file).
//
// The UART functions are written directly here. If you must use the lab UART
// driver, replace the UART section with it; nothing else depends on it.

#include <stdint.h>
#include "inc/tm4c123gh6pm.h"

// ---------------- test switches (normal use: both 0) ----------------
#define GATE_TEST        0    // 1 = driver at fixed 50 % with no checks (battery ON for the driver, panel OFF, J11 out)
#define BENCH_LOAD_TEST  0    // 1 = output goes to a resistor load instead of a battery

// ---------------- converter settings ----------------
#define PWM_LOAD       800    // 40 MHz / 800 = 50 kHz
#define DUTY_MIN       240    // 30 %
#define DUTY_MAX       736    // 92 % (the bootstrap capacitor needs some off-time)
#define DUTY_STEP        4    // 0.5 % per perturbation

// ---------------- calibration (check with a multimeter, see guide step T3) ----------------
#define VDIV_PV     7.667f    // (22k + 3.3k) / 3.3k, panel side
#define VDIV_BAT    7.667f    // (22k + 3.3k) / 3.3k, battery side
#define I_SENS      0.185f    // ACS712-5A: 185 mV per amp

// ---------------- battery (12 V sealed lead-acid, 7.5 Ah) ----------------
#define V_ABSORB    14.6f     // bulk ends and absorb holds here (label: cyclic 14.6-14.8 V)
#define V_FLOAT     13.7f     // float holds here (label: float 13.6-13.8 V)
#define V_REBULK    12.6f     // below this, start a new charge
#define V_BAT_MAX   15.0f     // above this: fault
#define V_BAT_MIN   10.5f     // below this: battery missing or dead, do not charge
#define I_MAX        3.0f     // panel current above this: fault
#define VPV_MAX     25.0f     // panel side above this: fault (the converter is pushing energy backwards)
#define ABSORB_TICKS 360000   // 2 hours of 20 ms ticks

// ---------------- battery temperature (DS18B20 on PD2) ----------------
#define T_REF       27.0f     // temperature the label voltages are given for
#define T_COMP      0.018f    // volts per degree C for 6 cells (3 mV per cell)
#define T_HOT       50.0f     // battery hotter than this: stop charging

// ---------------- tracker ----------------
#define SERVO_MIN     30      // degrees, panel tilted fully east
#define SERVO_MAX    150      // degrees, panel tilted fully west
#define SERVO_PARK    30      // night position (faces east for sunrise)
#define LDR_DEADBAND  60      // ADC counts; smaller difference = do not move
#define LDR_DARK     300      // east + west below this = dark
#define PARK_DELAY   300      // dark for this many 100 ms steps (30 s) before parking
                              // use 6000 (10 min) outdoors so a cloud does not park it
#define TRACK_DIR      1      // set to -1 if the panel turns AWAY from the light
#define W_REF          0      // 1 = west LDR missing: use the east reading at reset as the west value
#define SERVO_360      1      // 1 = 360-degree (continuous) servo: the LDRs only choose turn east / west / stop
#define STOP_US     1500      // 360 servo: pulse that makes it stand still (try 1480-1520 if it creeps)
#define SPIN_US      150      // 360 servo: how far from STOP_US when turning (bigger = faster)
#define SPIN_LIMIT     5      // 360 servo: max turning time each way from the start position, in 100 ms steps

// ---------------- states ----------------
#define ST_WAIT    0
#define ST_BULK    1
#define ST_ABSORB  2
#define ST_FLOAT   3
#define ST_FAULT   4

// ---------------- globals ----------------
volatile uint32_t tick = 0;   // set every 20 ms by Timer1A
uint32_t Izero = 2048;        // ADC count at zero current (measured at startup)
int32_t  duty = DUTY_MIN;
int32_t  dir = 1;
int      mode = 0;            // 0 = MPPT, 1 = FIXED duty
int      state = ST_WAIT;     // what the converter is doing now
int      stage = ST_BULK;     // charging stage to use when it runs
int32_t  angle = 90;          // servo angle, 90 = panel flat

// P-V curve sweep (started by sending 's' on the terminal)
int      sweep = 0;           // 1 while a sweep is running
int      sweep_done = 0;      // set for one tick when a sweep ends
uint32_t sw_zero = 0;         // points in a row with no current (panel at open circuit)
uint32_t sw_wait = 0;         // ticks since the last duty step
float    best_p, best_v, best_i;
int32_t  best_d;

// battery temperature
float    tbat = T_REF;        // last good reading, degrees C
int      t_ok = 0;            // 1 if the DS18B20 answered correctly

// ---------------- clock: 80 MHz ----------------
void PLL_Init(void){
  SYSCTL_RCC2_R |= 0x80000000;                  // use RCC2
  SYSCTL_RCC2_R |= 0x00000800;                  // bypass PLL while setting up
  SYSCTL_RCC_R = (SYSCTL_RCC_R & ~0x000007C0) + 0x00000540;   // 16 MHz crystal
  SYSCTL_RCC2_R &= ~0x00000070;                 // main oscillator
  SYSCTL_RCC2_R &= ~0x00002000;                 // power up PLL
  SYSCTL_RCC2_R |= 0x40000000;                  // use 400 MHz PLL
  SYSCTL_RCC2_R = (SYSCTL_RCC2_R & ~0x1FC00000) + (4 << 22);  // 400/5 = 80 MHz
  while((SYSCTL_RIS_R & 0x00000040) == 0){}     // wait for PLL lock
  SYSCTL_RCC2_R &= ~0x00000800;                 // use PLL
}

// ---------------- UART0 (PA0 = RX, PA1 = TX) ----------------
void UART_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCUART_R |= 0x01;
  SYSCTL_RCGCGPIO_R |= 0x01;
  delay = SYSCTL_RCGCGPIO_R;
  while((SYSCTL_PRUART_R & 0x01) == 0){}        // wait until UART0 is ready
  while((SYSCTL_PRGPIO_R & 0x01) == 0){}        // wait until port A is ready
  UART0_CTL_R &= ~0x01;
  UART0_IBRD_R = 43;                            // 80 MHz / (16 * 115200) = 43.40
  UART0_FBRD_R = 26;
  UART0_LCRH_R = 0x70;                          // 8 bit, FIFO on
  UART0_CTL_R |= 0x301;
  GPIO_PORTA_AFSEL_R |= 0x03;
  GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & 0xFFFFFF00) + 0x00000011;
  GPIO_PORTA_DEN_R |= 0x03;
  GPIO_PORTA_AMSEL_R &= ~0x03;
}

void UART_OutChar(char c){
  while((UART0_FR_R & 0x20) != 0){}             // wait while TX FIFO full
  UART0_DR_R = c;
}

void UART_OutString(char *s){
  while(*s){
    UART_OutChar(*s);
    s++;
  }
}

void UART_OutUDec(uint32_t n){
  if(n >= 10){
    UART_OutUDec(n / 10);
  }
  UART_OutChar('0' + (n % 10));
}

// prints x / 1000 with 3 decimals, e.g. 17234 -> 17.234
void UART_OutFix(int32_t x){
  if(x < 0){
    UART_OutChar('-');
    x = -x;
  }
  UART_OutUDec(x / 1000);
  UART_OutChar('.');
  UART_OutChar('0' + (x % 1000) / 100);
  UART_OutChar('0' + (x % 100) / 10);
  UART_OutChar('0' + (x % 10));
}

// returns the received character, or 0 if nothing came in (does not wait)
char UART_InChar(void){
  if((UART0_FR_R & 0x10) == 0){                 // RX FIFO not empty
    return (char)(UART0_DR_R & 0xFF);
  }
  return 0;
}

// ---------------- ADC0, sequencer 0: AIN0, AIN1, AIN2, AIN8, AIN9 ----------------
void ADC_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCGPIO_R |= 0x10;                    // port E
  delay = SYSCTL_RCGCGPIO_R;
  while((SYSCTL_PRGPIO_R & 0x10) == 0){}        // wait until port E is ready
  GPIO_PORTE_DIR_R &= ~0x3E;                    // PE1-PE5 inputs
  GPIO_PORTE_AFSEL_R |= 0x3E;                   // alternate function
  GPIO_PORTE_DEN_R &= ~0x3E;                    // digital off
  GPIO_PORTE_AMSEL_R |= 0x3E;                   // analog on
  SYSCTL_RCGCADC_R |= 0x01;
  delay = SYSCTL_RCGCADC_R;
  while((SYSCTL_PRADC_R & 0x01) == 0){}         // wait until ADC0 is ready
  ADC0_ACTSS_R &= ~0x01;                        // disable SS0 while setting up
  ADC0_EMUX_R &= ~0x000F;                       // SS0 software trigger
  ADC0_SSMUX0_R = 0x00098210;                   // samples: AIN0, AIN1, AIN2, AIN8, AIN9
  ADC0_SSCTL0_R = 0x00060000;                   // sample 4 is last, sets the flag
  ADC0_SAC_R = 0x06;                            // 64x hardware averaging (less noise)
  ADC0_ACTSS_R |= 0x01;
}

// reads all 5 inputs, each 0..4095
void ADC_ReadAll(uint32_t *vpv, uint32_t *ipv, uint32_t *vbat, uint32_t *east, uint32_t *west){
  uint32_t wait = 0;
  ADC0_PSSI_R = 0x01;
  while(((ADC0_RIS_R & 0x01) == 0) && (wait < 200000)){   // normally done in about 70 us
    wait++;
  }
  *vpv  = ADC0_SSFIFO0_R & 0xFFF;
  *ipv  = ADC0_SSFIFO0_R & 0xFFF;
  *vbat = ADC0_SSFIFO0_R & 0xFFF;
  *east = ADC0_SSFIFO0_R & 0xFFF;
  *west = ADC0_SSFIFO0_R & 0xFFF;
  ADC0_ISC_R = 0x01;
}

// measure the current sensor at zero current (converter is still off)
void Calibrate_Izero(void){
  uint32_t a, b, c, d, e, k, sum = 0;
  for(k = 0; k < 32; k++){
    ADC_ReadAll(&a, &b, &c, &d, &e);
    sum += b;
  }
  Izero = sum / 32;
}

// ---------------- buck PWM: M0PWM0 on PB6, driver enable on PB7 ----------------
void PWM_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCPWM_R |= 0x01;                     // PWM module 0
  SYSCTL_RCGCGPIO_R |= 0x02;                    // port B
  delay = SYSCTL_RCGCGPIO_R;
  while((SYSCTL_PRGPIO_R & 0x02) == 0){}        // wait until port B is ready
  while((SYSCTL_PRPWM_R & 0x01) == 0){}         // wait until PWM0 is ready
  GPIO_PORTB_DIR_R |= 0x80;                     // PB7 output (IR2104 SD)
  GPIO_PORTB_DATA_R &= ~0x80;                   // driver off
  GPIO_PORTB_AFSEL_R &= ~0x80;
  GPIO_PORTB_AFSEL_R |= 0x40;                   // PB6 alternate function
  GPIO_PORTB_PCTL_R = (GPIO_PORTB_PCTL_R & 0xF0FFFFFF) + 0x04000000;
  GPIO_PORTB_AMSEL_R &= ~0xC0;
  GPIO_PORTB_DEN_R |= 0xC0;
  SYSCTL_RCC_R |= 0x00100000;                   // use PWM divider
  SYSCTL_RCC_R &= ~0x000E0000;                  // divide by 2 -> 40 MHz PWM clock
  delay = SYSCTL_RCGCPWM_R;
  PWM0_0_CTL_R = 0;                             // count down mode
  PWM0_0_GENA_R = 0xC8;                         // low at reload, high at compare match
  PWM0_0_LOAD_R = PWM_LOAD - 1;
  PWM0_0_CMPA_R = duty - 1;
  PWM0_0_CTL_R |= 0x01;
  PWM0_ENABLE_R &= ~0x01;                       // output stays off for now
}

void Set_Duty(int32_t d){
  PWM0_0_CMPA_R = d - 1;
}

void Converter_On(void){
  Set_Duty(duty);
  PWM0_ENABLE_R |= 0x01;                        // PWM out on PB6
  GPIO_PORTB_DATA_R |= 0x80;                    // IR2104 SD high: driver on
}

void Converter_Off(void){
  GPIO_PORTB_DATA_R &= ~0x80;                   // IR2104 SD low: both MOSFETs off
  PWM0_ENABLE_R &= ~0x01;
}

// ---------------- servo: WTIMER0A PWM on PC4, 50 Hz ----------------
// pulse 0.5 ms = 0 deg, 2.5 ms = 180 deg
void Servo_Pulse(uint32_t us){
  WTIMER0_TAMATCHR_R = 1600000 - 1 - us * 80;   // high time = load - match (80 counts per us)
}
void Servo_Set(int32_t deg){
  if(SERVO_360){
    Servo_Pulse(STOP_US);                       // a 360 servo has no angle: just stand still
  } else {
    Servo_Pulse(500 + (deg * 2000) / 180);
  }
}

void Servo_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCWTIMER_R |= 0x01;                  // wide timer 0
  SYSCTL_RCGCGPIO_R |= 0x04;                    // port C
  delay = SYSCTL_RCGCGPIO_R;
  delay = SYSCTL_RCGCWTIMER_R;
  while((SYSCTL_PRGPIO_R & 0x04) == 0){}        // wait until port C is ready
  while((SYSCTL_PRWTIMER_R & 0x01) == 0){}      // wait until wide timer 0 is ready
  GPIO_PORTC_AFSEL_R |= 0x10;                   // PC4 alternate function (PC0-PC3 are JTAG, not touched)
  GPIO_PORTC_PCTL_R = (GPIO_PORTC_PCTL_R & 0xFFF0FFFF) + 0x00070000;   // WT0CCP0
  GPIO_PORTC_AMSEL_R &= ~0x10;
  GPIO_PORTC_DEN_R |= 0x10;
  WTIMER0_CTL_R &= ~0x01;                       // timer A off while setting up
  WTIMER0_CFG_R = 0x04;                         // 32-bit timer A
  WTIMER0_TAMR_R = 0x0A;                        // PWM mode, periodic
  WTIMER0_TAILR_R = 1600000 - 1;                // 80 MHz * 20 ms
  Servo_Set(angle);
  WTIMER0_CTL_R |= 0x01;
}

// ---------------- Timer1A: 20 ms tick ----------------
void Timer1_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCTIMER_R |= 0x02;
  delay = SYSCTL_RCGCTIMER_R;
  while((SYSCTL_PRTIMER_R & 0x02) == 0){}       // wait until timer 1 is ready
  TIMER1_CTL_R = 0;
  TIMER1_CFG_R = 0;
  TIMER1_TAMR_R = 0x02;                         // periodic
  TIMER1_TAILR_R = 1600000 - 1;                 // 80 MHz * 20 ms
  TIMER1_TAPR_R = 0;
  TIMER1_ICR_R = 0x01;
  TIMER1_IMR_R |= 0x01;
  NVIC_PRI5_R = (NVIC_PRI5_R & 0xFFFF00FF) | 0x00004000;   // priority 2
  NVIC_EN0_R = 1 << 21;                         // IRQ 21 = Timer 1A
  TIMER1_CTL_R |= 0x01;
}

void Timer1A_Handler(void){
  TIMER1_ICR_R = 0x01;
  tick = 1;
}

// ---------------- switch SW1 and LEDs (port F) ----------------
void PortF_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCGPIO_R |= 0x20;
  delay = SYSCTL_RCGCGPIO_R;
  while((SYSCTL_PRGPIO_R & 0x20) == 0){}        // wait until port F is ready
  GPIO_PORTF_DIR_R &= ~0x10;                    // PF4 input (SW1)
  GPIO_PORTF_DIR_R |= 0x0E;                     // PF1, PF2, PF3 outputs (LEDs)
  GPIO_PORTF_PUR_R |= 0x10;                     // pull-up on SW1
  GPIO_PORTF_DEN_R |= 0x1E;
  GPIO_PORTF_DATA_R &= ~0x0E;                   // LEDs off
}

// called every 20 ms, so this also debounces
void Check_Switch(void){
  static int last = 1;
  int now = (GPIO_PORTF_DATA_R & 0x10) ? 1 : 0;
  if(last == 1 && now == 0){
    mode = 1 - mode;
  }
  last = now;
}

void Show_LED(void){
  uint32_t led = 0;
  if(state == ST_FAULT){
    led = 0x02;                                 // red
  } else if(state != ST_WAIT){
    if(mode == 1){
      led = 0x0A;                               // red + green = fixed duty
    } else if(state == ST_BULK){
      led = 0x08;                               // green
    } else {
      led = 0x04;                               // blue
    }
  }
  GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~0x0E) | led;
}

// ---------------- tracker, called every 100 ms ----------------
void Track(uint32_t east, uint32_t west){
  static uint32_t dark = 0;
  int32_t diff;
  static uint32_t wref = 0;
  if(W_REF){
    if(wref == 0){
      wref = east + 1;                          // first call after reset: remember the room light
    }
    west = wref;                                // torch on east = turn east, cover east = turn west
  }
  if(SERVO_360){
    // continuous servo: turn toward the brighter side, stop when balanced or dark.
    // pos counts how long it has turned each way (100 ms steps), so it cannot wind up the wires
    static int32_t pos = 0;                     // 0 = where it was at reset
    diff = (int32_t)east - (int32_t)west;
    if(east + west >= LDR_DARK && diff > LDR_DEADBAND && pos > -SPIN_LIMIT){
      Servo_Pulse(STOP_US - TRACK_DIR * SPIN_US);
      pos--;
      angle = 60;                               // log shows 60 = turning east
    } else if(east + west >= LDR_DARK && diff < -LDR_DEADBAND && pos < SPIN_LIMIT){
      Servo_Pulse(STOP_US + TRACK_DIR * SPIN_US);
      pos++;
      angle = 120;                              // log shows 120 = turning west
    } else {
      Servo_Pulse(STOP_US);
      angle = 90;                               // log shows 90 = stopped (balanced, dark or at the limit)
    }
    return;
  }
  if(east + west < LDR_DARK){
    if(dark < PARK_DELAY){
      dark++;
    } else {                                    // dark long enough: go to the park angle slowly
      if(angle > SERVO_PARK){
        angle--;
      }
      if(angle < SERVO_PARK){
        angle++;
      }
    }
  } else {
    dark = 0;
    diff = (int32_t)east - (int32_t)west;
    if(diff > LDR_DEADBAND){
      angle = angle - TRACK_DIR * ((diff > 500) ? 3 : 1);    // east brighter: turn east (faster if much brighter)
    }
    if(diff < -LDR_DEADBAND){
      angle = angle + TRACK_DIR * ((diff < -500) ? 3 : 1);   // west brighter: turn west
    }
  }
  if(angle < SERVO_MIN){
    angle = SERVO_MIN;
  }
  if(angle > SERVO_MAX){
    angle = SERVO_MAX;
  }
  Servo_Set(angle);
}

// ---------------- DS18B20 temperature probe on PD2 (1-Wire) ----------------
// SysTick is used only as a microsecond stopwatch here (no interrupt)
void Delay_us(uint32_t us){
  NVIC_ST_CTRL_R = 0;
  NVIC_ST_RELOAD_R = us * 80 - 1;               // 80 clocks per microsecond
  NVIC_ST_CURRENT_R = 0;
  NVIC_ST_CTRL_R = 0x05;                        // on, core clock, no interrupt
  while((NVIC_ST_CTRL_R & 0x00010000) == 0){}   // wait for COUNT flag
  NVIC_ST_CTRL_R = 0;
}

void OW_Init(void){
  volatile uint32_t delay;
  SYSCTL_RCGCGPIO_R |= 0x08;                    // port D (PD0, PD1 are not touched)
  delay = SYSCTL_RCGCGPIO_R;
  while((SYSCTL_PRGPIO_R & 0x08) == 0){}        // wait until port D is ready
  GPIO_PORTD_AFSEL_R &= ~0x04;
  GPIO_PORTD_AMSEL_R &= ~0x04;
  GPIO_PORTD_DEN_R |= 0x04;
  GPIO_PORTD_DIR_R &= ~0x04;                    // input = line released (4.7k pulls it high)
  GPIO_PORTD_DATA_R &= ~0x04;                   // when made an output, PD2 drives low
}

void OW_Low(void){
  GPIO_PORTD_DIR_R |= 0x04;                     // output, low
}

void OW_Release(void){
  GPIO_PORTD_DIR_R &= ~0x04;                    // input, pull-up makes it high
}

// returns 1 if a sensor answered
int OW_Reset(void){
  int present;
  OW_Low();
  Delay_us(480);
  OW_Release();
  Delay_us(70);
  present = ((GPIO_PORTD_DATA_R & 0x04) == 0);  // sensor pulls low = present
  Delay_us(410);
  return present;
}

void OW_WriteByte(uint8_t b){
  int k;
  for(k = 0; k < 8; k++){
    if(b & 0x01){
      OW_Low();
      Delay_us(6);
      OW_Release();
      Delay_us(64);
    } else {
      OW_Low();
      Delay_us(60);
      OW_Release();
      Delay_us(10);
    }
    b = b >> 1;
  }
}

uint8_t OW_ReadByte(void){
  uint8_t b = 0;
  int k;
  for(k = 0; k < 8; k++){
    OW_Low();
    Delay_us(3);
    OW_Release();
    Delay_us(10);
    if(GPIO_PORTD_DATA_R & 0x04){
      b = b | (1 << k);
    }
    Delay_us(53);
  }
  return b;
}

// Dallas/Maxim CRC-8 check of the 9 scratchpad bytes
uint8_t OW_CRC8(uint8_t *d, int n){
  uint8_t crc = 0, x;
  int i, k;
  for(i = 0; i < n; i++){
    x = d[i];
    for(k = 0; k < 8; k++){
      if((crc ^ x) & 0x01){
        crc = (crc >> 1) ^ 0x8C;
      } else {
        crc = crc >> 1;
      }
      x = x >> 1;
    }
  }
  return crc;
}

// called once a second: reads the result of the last conversion, then starts the next one
// (a conversion takes 750 ms, so the program never waits for it)
void DS18B20_Update(void){
  uint8_t s[9];
  int k, good = 0;
  int16_t raw;
  if(OW_Reset()){
    OW_WriteByte(0xCC);                         // skip ROM: only one sensor on the wire
    OW_WriteByte(0xBE);                         // read scratchpad
    for(k = 0; k < 9; k++){
      s[k] = OW_ReadByte();
    }
    raw = (int16_t)((s[1] << 8) | s[0]);
    if(OW_CRC8(s, 8) == s[8] && (s[4] & 0x1F) == 0x1F && raw != 0x0550){   // 0x0550 = 85 C power-up value
      tbat = raw / 16.0f;
      good = 1;
    }
  }
  t_ok = good;
  if(OW_Reset()){
    OW_WriteByte(0xCC);
    OW_WriteByte(0x44);                         // start the next conversion
  }
}

int Battery_OK(float vbat){
  if(BENCH_LOAD_TEST){
    return (vbat < V_BAT_MAX);                  // resistor load: only the upper limit matters
  }
  return (vbat > V_BAT_MIN && vbat < V_BAT_MAX);
}

// ---------------- main ----------------
int main(void){
  uint32_t a, b, c, east, west;
  uint32_t n = 0, tn = 0;
  uint32_t okcount = 0, lowcount = 0, faultcount = 0, overcount = 0;
  uint32_t absorb = 0;
  int weak;
  int32_t dfloor;
  char key;
  float vpv, ipv, p, vbat, vset;
  float comp, vabs, vflt;                       // temperature-corrected charging voltages
  uint32_t dsn = 12;                            // DS18B20 timer (offset so it never lands on a log tick)
  float Pprev = 0.0f;
  float energy = 0.0f;                          // watt-hours delivered by the panel

  NVIC_CPAC_R |= 0x00F00000;                    // turn on the FPU
  PLL_Init();
  UART_Init();
  UART_OutString("\r\nSolar MPPT + tracker start\r\n");
  UART_OutString("init: ");                     // each word prints after that part is set up
  PortF_Init();
  UART_OutString("LEDs ");
  ADC_Init();
  UART_OutString("ADC ");
  PWM_Init();                                   // converter stays off here
  UART_OutString("PWM ");
  Calibrate_Izero();                            // so the panel current is 0 now
  UART_OutString("Izero ");
  Servo_Init();
  UART_OutString("servo ");
  OW_Init();
  DS18B20_Update();                             // starts the first temperature conversion
  UART_OutString("DS18B20 ");
  Timer1_Init();
  UART_OutString("timer - all OK\r\n");

  if(GATE_TEST){
    duty = PWM_LOAD / 2;                        // 50 %
    Converter_On();
    state = ST_BULK;
    UART_OutString("GATE TEST: 50 % duty, no checks. Battery on, panel OFF. LO (f13) should read about 6 V.\r\n");
  }

  while(1){
    while(tick == 0){}                          // wait for the 20 ms tick
    tick = 0;

    Check_Switch();

    ADC_ReadAll(&a, &b, &c, &east, &west);
    vpv  = (a * 3.3f / 4095.0f) * VDIV_PV;
    ipv  = ((int32_t)b - (int32_t)Izero) * (3.3f / 4095.0f) / I_SENS;
    if(ipv < 0.0f){
      ipv = 0.0f;
    }
    vbat = (c * 3.3f / 4095.0f) * VDIV_BAT;
    p = vpv * ipv;

    // re-measure the current sensor's zero whenever the converter is off
    // (no current can flow then), so slow drift does not show up as current
    if(state == ST_WAIT || state == ST_FAULT){
      Izero = (Izero * 15 + b) / 16;
    }

    // charging voltages corrected for battery temperature (no probe: no correction)
    if(t_ok){
      comp = (T_REF - tbat) * T_COMP;
    } else {
      comp = 0.0f;
    }
    if(comp > 0.3f){
      comp = 0.3f;
    }
    if(comp < -0.3f){
      comp = -0.3f;
    }
    vabs = V_ABSORB + comp;
    vflt = V_FLOAT + comp;

    // ---------- terminal commands: 's' = sweep the P-V curve, 'm' = MPPT / FIXED ----------
    key = UART_InChar();
    if(key == 'm' || key == 'M'){
      mode = 1 - mode;
    }
    if((key == 's' || key == 'S') && sweep == 0 && GATE_TEST == 0){
      if(state == ST_BULK || state == ST_ABSORB || state == ST_FLOAT){
        sweep = 1;
        sw_wait = 0;
        sw_zero = 0;
        best_p = 0.0f;
        best_v = 0.0f;
        best_i = 0.0f;
        best_d = duty;
        duty = DUTY_MAX;                        // start at the lowest panel voltage
        Set_Duty(duty);
        UART_OutString("CURVE_START\r\nV,I,P,D\r\n");
      } else {
        UART_OutString("CURVE: converter is not running (needs light and a battery or load)\r\n");
      }
    }

    // ---------- converter control ----------
    if(GATE_TEST){
      // fixed 50 % duty; the panel is not connected, so the panel side must stay near 0 V
      if(state != ST_FAULT && vpv > 5.0f){
        Converter_Off();
        state = ST_FAULT;
        UART_OutString("GATE TEST STOPPED: voltage on the panel side. Remove J11, check D3 (band toward J11) and the IR2104 pins.\r\n");
      }
    } else if(state == ST_FAULT){
      faultcount++;
      if(faultcount >= 500){                    // 10 s, then try again
        state = ST_WAIT;
        okcount = 0;
      }
    } else if(ipv > I_MAX || vbat > V_BAT_MAX || vpv > VPV_MAX || (t_ok && tbat > T_HOT)){
      overcount++;                              // must last 3 ticks (60 ms): ignores one noisy reading
      if(overcount >= 3){
        Converter_Off();                        // protection first
        state = ST_FAULT;
        faultcount = 0;
        overcount = 0;
        UART_OutString("FAULT: ");              // say why, so it can be fixed
        if(ipv > I_MAX){
          UART_OutString("panel current too high ");
        }
        if(vbat > V_BAT_MAX){
          UART_OutString("battery voltage too high ");
        }
        if(vpv > VPV_MAX){
          UART_OutString("panel side voltage too high ");
        }
        if(t_ok && tbat > T_HOT){
          UART_OutString("battery too hot ");
        }
        UART_OutString("- off for 10 s\r\n");
      }
    } else if(state == ST_WAIT){
      overcount = 0;
      // converter off: wait until the battery is fine and the panel is above it
      if(Battery_OK(vbat) && vpv > vbat + 2.0f){
        okcount++;
      } else {
        okcount = 0;
      }
      if(okcount >= 250){                       // 5 s of good conditions
        // start with the duty that just matches the battery: no current surge
        duty = (int32_t)((vbat + 0.5f) / vpv * PWM_LOAD) - 8;
        if(duty < DUTY_MIN){
          duty = DUTY_MIN;
        }
        if(duty > DUTY_MAX){
          duty = DUTY_MAX;
        }
        dir = 1;
        Pprev = 0.0f;
        lowcount = 0;
        if(vbat < V_REBULK){
          stage = ST_BULK;
        }
        state = stage;
        Converter_On();
      }
    } else {
      // running: BULK, ABSORB or FLOAT
      overcount = 0;
      if(BENCH_LOAD_TEST){
        weak = (vpv < 1.0f);                    // resistor load: only stop if the input is gone
      } else {
        weak = (vpv < vbat + 0.5f);             // panel too weak (night, heavy cloud)
      }
      if(weak){
        lowcount++;
      } else {
        lowcount = 0;
      }
      if(lowcount >= 50 || !Battery_OK(vbat)){  // 1 s weak, or battery removed
        Converter_Off();
        state = ST_WAIT;
        okcount = 0;
        sweep = 0;
      } else if(sweep){
        // ---- P-V curve sweep: duty 92 % down to 30 % in 0.5 % steps (panel voltage goes up) ----
        sw_wait++;
        if(sw_wait >= 3){                       // 2 ticks to settle, measure on the 3rd (60 ms per point)
          sw_wait = 0;
          UART_OutFix((int32_t)(vpv * 1000.0f));
          UART_OutChar(',');
          UART_OutFix((int32_t)(ipv * 1000.0f));
          UART_OutChar(',');
          UART_OutFix((int32_t)(p * 1000.0f));
          UART_OutChar(',');
          UART_OutUDec(duty * 100 / PWM_LOAD);
          UART_OutString("\r\n");
          if(p > best_p){
            best_p = p;
            best_v = vpv;
            best_i = ipv;
            best_d = duty;
          }
          if(ipv < 0.01f){
            sw_zero++;                          // no current: panel is at open circuit
          } else {
            sw_zero = 0;
          }
          duty = duty - DUTY_STEP;              // 0.5 % step
          if(duty < DUTY_MIN || sw_zero >= 3 || vbat > vabs + 0.3f){
            UART_OutString("CURVE_END Pmax=");
            UART_OutFix((int32_t)(best_p * 1000.0f));
            UART_OutString(" Vmp=");
            UART_OutFix((int32_t)(best_v * 1000.0f));
            UART_OutString(" Imp=");
            UART_OutFix((int32_t)(best_i * 1000.0f));
            UART_OutString(" D=");
            UART_OutUDec(best_d * 100 / PWM_LOAD);
            UART_OutString("%\r\n");
            duty = best_d;                      // continue MPPT from the best point found
            dir = 1;
            sweep_done = 1;
            sweep = 0;
          }
          Set_Duty(duty);
        }
      } else {
        // charging stage changes
        if(state == ST_BULK && vbat >= vabs){
          state = ST_ABSORB;
          absorb = 0;
        }
        if(state == ST_ABSORB){
          if(vbat >= vabs - 0.1f){
            absorb++;
          }
          if(absorb >= ABSORB_TICKS){
            state = ST_FLOAT;
          }
        }
        if(state == ST_FLOAT && vbat < V_REBULK){
          state = ST_BULK;
        }
        stage = state;

        if(state == ST_FLOAT){
          vset = vflt;
        } else {
          vset = vabs;
        }

        if(vbat > vset + 0.3f){
          duty = duty - 4 * DUTY_STEP;          // well above the limit: back off fast
        } else if(vbat > vset){
          duty = duty - DUTY_STEP;              // battery voltage limit comes first
        } else if(mode == 0){
          // Perturb and Observe: if power dropped, reverse the direction
          if(p < Pprev){
            dir = -dir;
          }
          duty = duty + dir * DUTY_STEP;
        } else {
          duty = duty + DUTY_STEP;              // FIXED mode: go to max duty, like a simple PWM charger
        }
        if(duty > DUTY_MAX){
          duty = DUTY_MAX;
          dir = -1;
        }
        if(duty < DUTY_MIN){
          duty = DUTY_MIN;
          dir = 1;
        }
        // below this duty the output is lower than the battery and no current can flow:
        // never let P&O wander down there
        if(vpv > 1.0f){
          dfloor = (int32_t)(vbat / vpv * PWM_LOAD);
          if(duty < dfloor){
            duty = dfloor;
            dir = 1;
          }
        }
        Set_Duty(duty);
      }
    }
    Pprev = p;
    if(sweep_done){
      Pprev = best_p;                           // P&O carries on from the peak of the sweep
      sweep_done = 0;
    }

    if(state != ST_WAIT && state != ST_FAULT){
      energy = energy + p * 0.02f / 3600.0f;    // P * 20 ms, in Wh
    }

    Show_LED();

    // ---------- tracker every 100 ms ----------
    tn++;
    if(tn >= 5){
      tn = 0;
      Track(east, west);
    }

    // ---------- battery temperature once a second ----------
    dsn++;
    if(dsn >= 50){
      dsn = 0;
      DS18B20_Update();                         // about 9 ms
    }

    // ---------- log every 0.5 s ----------
    n++;
    if(n >= 25 && sweep == 0){
      n = 0;
      if(state == ST_WAIT){
        UART_OutString("WAIT  ");
      } else if(state == ST_BULK){
        UART_OutString("BULK  ");
      } else if(state == ST_ABSORB){
        UART_OutString("ABSRB ");
      } else if(state == ST_FLOAT){
        UART_OutString("FLOAT ");
      } else {
        UART_OutString("FAULT ");
      }
      if(mode == 0){
        UART_OutString("MPPT  Vpv=");
      } else {
        UART_OutString("FIXED Vpv=");
      }
      UART_OutFix((int32_t)(vpv * 1000.0f));
      UART_OutString(" Ipv=");
      UART_OutFix((int32_t)(ipv * 1000.0f));
      UART_OutString(" P=");
      UART_OutFix((int32_t)(p * 1000.0f));
      UART_OutString(" Vbat=");
      UART_OutFix((int32_t)(vbat * 1000.0f));
      UART_OutString(" D=");
      UART_OutUDec(duty * 100 / PWM_LOAD);
      UART_OutString("% E=");
      UART_OutFix((int32_t)(energy * 1000.0f));
      UART_OutString("Wh Servo=");
      UART_OutUDec(angle);
      UART_OutString(" LDR E/W=");
      UART_OutUDec(east);
      UART_OutChar('/');
      UART_OutUDec(west);
      if(t_ok){
        UART_OutString(" T=");
        UART_OutFix((int32_t)(tbat * 1000.0f));
        UART_OutString("C");
      } else {
        UART_OutString(" T=--");
      }
      UART_OutString("\r\n");
    }
  }
}
