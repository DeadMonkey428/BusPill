#include "tools.h"
#include "usbd_cdc_if.h"

// Baud rate and format follow the PC. Below 1200 baud (use 300) the port is a command prompt,
// see tools.h. A bridge started there ends with Ctrl+X or on closing the port.
static const uint32_t MIN_BAUD = 1200;

static const int SWD_WAIT = 2;  // loops per half clock; raise it for long wires
static const int SPI_WAIT = 4;  // the same for SPI

// Core bug: with the USB receive queue full, the core re-arms the endpoint with a
// null buffer, and the next packet crashes the chip. Doing nothing leaves the endpoint
// in NAK, so the PC waits; the next Serial.read()/readBytes() re-arms it properly.
extern "C" uint8_t __wrap_USBD_CDC_ClearBuffer(void *) { return 0; }

// Auto-reset outputs, open drain so they never feed an unpowered target. Same logic as
// the two transistors on ESP32 boards: both lines set (a terminal is open) = no reset.
static const uint8_t EN_PIN = PB8, IO0_PIN = PB9;
static volatile uint8_t hostLines;  // bit 0 = DTR, bit 1 = RTS
static int8_t (*coreControl)(uint8_t, uint8_t *, uint16_t);

static int8_t onControl(uint8_t cmd, uint8_t *buf, uint16_t len) {
  if (cmd == CDC_SET_CONTROL_LINE_STATE) hostLines = ((USBD_SetupReqTypedef *)buf)->wValue & 3;
  return coreControl(cmd, buf, len);
}

static void driveReset() {
  static uint32_t lastLow;
  uint8_t l = hostLines;
  digitalWrite(IO0_PIN, l == 1 ? LOW : HIGH);
  if (l == 2) { digitalWrite(EN_PIN, LOW); lastLow = millis(); }
  // The PC changes DTR and RTS one after the other: let IO0 settle before EN rises.
  else if (millis() - lastLow > 20) digitalWrite(EN_PIN, HIGH);
}

static bool commandMode;

// USART1 on registers: the core's driver costs 3K of flash, and its interrupt per byte
// loses data from 460800 baud on. DMA channel 5 receives into a ring, channel 4 sends.
static uint8_t rxRing[1024], txBlock[64];
static size_t rxPos;
enum { PARITY_NONE = 0, PARITY_EVEN = USART_CR1_M | USART_CR1_PCE, PARITY_ODD = PARITY_EVEN | USART_CR1_PS, TWO_STOP = 1 };

static bool txBusy() { return DMA1_Channel4->CNDTR; }
static void txFlush() {
  if (!(USART1->CR1 & USART_CR1_UE)) return;
  while (txBusy() || !(USART1->SR & USART_SR_TC)) {}
}
static void txStart(size_t n) {  // sends txBlock; only when not txBusy()
  if (!n) return;
  DMA1_Channel4->CCR = 0;
  DMA1_Channel4->CPAR = (uint32_t)&USART1->DR;
  DMA1_Channel4->CMAR = (uint32_t)txBlock;
  DMA1_Channel4->CNDTR = n;
  USART1->SR = ~USART_SR_TC;
  DMA1_Channel4->CCR = DMA_CCR_MINC | DMA_CCR_DIR | DMA_CCR_EN;
}

static void uartEnd() {
  if (RCC->APB2ENR & RCC_APB2ENR_USART1EN) txFlush();
  pinMode(PA9, INPUT);
  pinMode(PA10, INPUT);
  DMA1_Channel5->CCR = 0;
  if (RCC->APB2ENR & RCC_APB2ENR_USART1EN) USART1->CR1 = 0;
}

static void uartSetup(uint32_t baud, uint32_t config) {
  __HAL_RCC_USART1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();
  txFlush();
  USART1->CR1 = 0;
  USART1->BRR = (HAL_RCC_GetPCLK2Freq() + baud / 2) / baud;
  USART1->CR2 = config & TWO_STOP ? USART_CR2_STOP_1 : 0;
  USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
  DMA1_Channel5->CCR = 0;
  DMA1_Channel5->CPAR = (uint32_t)&USART1->DR;
  DMA1_Channel5->CMAR = (uint32_t)rxRing;
  DMA1_Channel5->CNDTR = sizeof rxRing;
  rxPos = 0;
  DMA1_Channel5->CCR = DMA_CCR_PL | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_EN;
  pinMode(PA10, INPUT_PULLUP);
  USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | (config & ~TWO_STOP);
  // PA9 as alternate output, after the USART drives it high: no glitch on TX.
  GPIOA->CRH = (GPIOA->CRH & ~0xF0u) | 0xB0u;
}
static void uartBegin(uint32_t baud) { uartSetup(baud, PARITY_NONE); }

static int readRx(uint8_t *buf, int max) {
  size_t head = (sizeof rxRing - DMA1_Channel5->CNDTR) % sizeof rxRing;
  int n = 0;
  while (n < max && rxPos != head) {
    buf[n++] = rxRing[rxPos];
    rxPos = (rxPos + 1) % sizeof rxRing;
  }
  return n;
}
static int uartGet() { uint8_t b; return readRx(&b, 1) ? b : -1; }
static void uartPut(uint8_t b) {
  while (txBusy()) {}
  txBlock[0] = b;
  txStart(1);
}

// 48 MHz from the crystal, which frequencies are measured against; from the less exact internal clock if it does not start.
// On registers: the HAL needs more than 1K for it.
extern "C" void SystemClock_Config(void) {
  RCC->CR |= RCC_CR_HSEON;
  for (uint32_t t = millis(); !(RCC->CR & RCC_CR_HSERDY) && millis() - t < 100;) {}
  bool crystal = RCC->CR & RCC_CR_HSERDY;
  FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_LATENCY_1;
  RCC->CFGR = (crystal ? RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL6 : RCC_CFGR_PLLMULL12) | RCC_CFGR_PPRE1_DIV2 | RCC_CFGR_USBPRE;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {}
  RCC->CFGR |= RCC_CFGR_SW_PLL;
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {}
  SystemCoreClock = 48000000;
  HAL_InitTick(TICK_INT_PRIORITY);
}

static uint32_t adcMillivolts(int channel) {  // ponytail: assumes VDDA = 3300 mV, use VREFINT if accuracy matters
  __HAL_RCC_ADC1_CLK_ENABLE();
  MODIFY_REG(RCC->CFGR, RCC_CFGR_ADCPRE, RCC_CFGR_ADCPRE_DIV6);
  GPIOA->CRL &= ~(0xFu << (4 * channel));  // analog input
  ADC1->CR1 = 0;
  ADC1->CR2 = ADC_CR2_ADON;
  delayMicroseconds(5);
  ADC1->CR2 |= ADC_CR2_CAL;
  while (ADC1->CR2 & ADC_CR2_CAL) {}
  ADC1->SMPR2 = 0x3F;  // longest sampling time for channels 0 and 1
  ADC1->SQR1 = 0;
  ADC1->SQR3 = channel;
  uint32_t sum = 0;
  for (int i = 0; i < 16; i++) {
    ADC1->CR2 |= ADC_CR2_ADON;  // starts one conversion
    while (!(ADC1->SR & ADC_SR_EOC)) {}
    sum += ADC1->DR;
  }
  ADC1->CR2 = 0;
  pinMode(channel ? PA1 : PA0, INPUT);
  return sum * 3300 / (16 * 4095);
}

static void waveStop() {
  __HAL_RCC_TIM3_CLK_ENABLE();
  TIM3->CR1 = 0;
  DMA1_Channel3->CCR = 0;
}
static void pwmStart(uint32_t prescaler, uint32_t period, uint32_t high) {  // TIM2 channel 1
  waveStop();
  __HAL_RCC_TIM2_CLK_ENABLE();
  TIM2->CR1 = 0;
  TIM2->PSC = prescaler - 1;
  TIM2->ARR = period - 1;
  TIM2->CCR1 = high;
  TIM2->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE;  // PWM mode 1, no cut pulses
  TIM2->CCER = TIM_CCER_CC1E;
  TIM2->EGR = TIM_EGR_UG;
  TIM2->CR1 = TIM_CR1_CEN;
  GPIOA->CRL = (GPIOA->CRL & ~0xFu) | 0xBu;  // PA0 as alternate output
}
static void owLine(bool high, bool pullup) {
  GPIOB->BSRR = high ? 1u << 9 : 1u << 25;
  // input with pull-up (8) or open drain output (7)
  GPIOB->CRH = (GPIOB->CRH & ~0xF0u) | (high && pullup ? 0x80u : 0x70u);
}
static uint8_t spiByte(uint8_t out) {  // SCK PB3, MISO PB4, MOSI PB5; digitalWrite() is too slow for whole flash chips
  uint32_t v = out;
  for (int i = 0; i < 8; i++) {
    GPIOB->BSRR = 1u << 19 | (v & 0x80 ? 1u << 5 : 1u << 21);
    for (int k = 0; k < SPI_WAIT; k++) __NOP();
    GPIOB->BSRR = 1u << 3;
    for (int k = 0; k < SPI_WAIT; k++) __NOP();
    v = v << 1 | (GPIOB->IDR >> 4 & 1);
  }
  GPIOB->BSRR = 1u << 19;
  return v;
}
// SWD: both sides change the line while the clock is low or falling and read it before it rises.
static void swdClock() {
  GPIOB->BRR = 1u << 3;
  for (int i = 0; i < SWD_WAIT; i++) __NOP();
}
static void swdRise() {
  GPIOB->BSRR = 1u << 3;
  for (int i = 0; i < SWD_WAIT; i++) __NOP();
}
static void swdDrive(bool on) {  // PB4: output 50 MHz or input with pull-up
  GPIOB->BSRR = 1u << 4;
  GPIOB->CRL = (GPIOB->CRL & ~0xF0000u) | (on ? 0x30000u : 0x80000u);
}
static void swdOut(uint32_t v, int bits) {
  for (; bits--; v >>= 1) {
    GPIOB->BSRR = v & 1 ? 1u << 4 : 1u << 20;
    swdClock();
    swdRise();
  }
}
static uint32_t swdIn(int bits) {
  uint32_t v = 0;
  for (int i = 0; i < bits; i++) {
    swdClock();
    if (GPIOB->IDR & 1u << 4) v |= 1u << i % 32;
    swdRise();
  }
  return v;
}

static void waveStart(uint32_t prescaler, uint32_t period, const uint8_t *table, uint32_t steps) {
  pwmStart(1, 256, table[0]);
  // Each overflow of TIM3 lets DMA channel 3 copy the next table entry into TIM2's pulse width.
  DMA1_Channel3->CPAR = (uint32_t)&TIM2->CCR1;
  DMA1_Channel3->CMAR = (uint32_t)table;
  DMA1_Channel3->CNDTR = steps;
  DMA1_Channel3->CCR = DMA_CCR_PSIZE_0 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_DIR | DMA_CCR_EN;
  TIM3->PSC = prescaler - 1;
  TIM3->ARR = period - 1;
  TIM3->EGR = TIM_EGR_UG;
  TIM3->DIER = TIM_DIER_UDE;
  TIM3->CR1 = TIM_CR1_CEN;
}
static void pwmStop() {
  waveStop();
  __HAL_RCC_TIM2_CLK_ENABLE();
  if (!(TIM2->CR1 & TIM_CR1_CEN)) return;
  pinMode(PA0, INPUT);
  TIM2->CR1 = 0;
}

// Timer 1 notes the time of every rising edge at PA10 (channel 3) and falling edge (channel 4). DMA channel 6
// copies the rising ones, so its counter tells how many there were. The timer has 16 bits only: the CPU's cycle
// counter runs at the same speed and supplies the rest.
static volatile uint16_t riseAt;
struct Edge { uint32_t left, cycles; uint16_t stamp; };
static uint32_t between(const Edge &a, uint32_t cycles, uint16_t stamp) {
  uint32_t rough = cycles - a.cycles;  // right within half a turn of the timer
  return rough + (int16_t)((uint16_t)(stamp - a.stamp) - (uint16_t)rough);
}
static bool nextRise(Edge &e) {
  uint32_t was = DMA1_Channel6->CNDTR;
  for (uint32_t t = millis(); DMA1_Channel6->CNDTR == was;) if (millis() - t > 2000 || stopped()) return false;
  for (int i = 0; i < 4; i++) {  // again if an edge came in between; if they are that fast, one more does not matter
    e.left = DMA1_Channel6->CNDTR;
    e.cycles = DWT->CYCCNT;
    e.stamp = riseAt;
    if (e.left == DMA1_Channel6->CNDTR) break;
  }
  return true;
}
static bool measure(uint32_t *periods, uint32_t *ticks, uint32_t *high) {
  static const uint32_t ALL = 65535, GATE = SystemCoreClock / 100;
  __HAL_RCC_TIM1_CLK_ENABLE();
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  if (mode != UART) pinMode(PA10, INPUT_PULLUP);  // fans and the like only pull low
  bool ok;
  for (uint32_t each = 1;; each = 8) {  // above 1 MHz only every 8th edge
    DMA1_Channel6->CCR = 0;
    DMA1_Channel6->CPAR = (uint32_t)&TIM1->CCR3;
    DMA1_Channel6->CMAR = (uint32_t)&riseAt;
    DMA1_Channel6->CNDTR = ALL;
    DMA1_Channel6->CCR = DMA_CCR_PL | DMA_CCR_PSIZE_0 | DMA_CCR_MSIZE_0 | DMA_CCR_CIRC | DMA_CCR_EN;
    TIM1->CR1 = 0;
    TIM1->CCER = 0;
    TIM1->PSC = 0;
    TIM1->ARR = 0xFFFF;
    TIM1->CCMR2 = TIM_CCMR2_CC3S_0 | TIM_CCMR2_CC4S_1 | (each > 1 ? TIM_CCMR2_IC3PSC : 0);
    TIM1->DIER = TIM_DIER_CC3DE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CCER = TIM_CCER_CC3E | TIM_CCER_CC4E | TIM_CCER_CC4P;
    TIM1->CR1 = TIM_CR1_CEN;
    Edge first, last;
    ok = nextRise(first);
    while (ok && DWT->CYCCNT - first.cycles < GATE) {}
    ok = ok && nextRise(last);
    if (!ok) break;
    uint32_t n = (first.left + ALL - last.left) % ALL;
    if (each == 1 && n > 10000) continue;
    *periods = n * each;
    *ticks = between(first, last.cycles, last.stamp);
    TIM1->SR = ~TIM_SR_CC4IF;
    uint32_t t = millis();
    while (!(TIM1->SR & TIM_SR_CC4IF) && ok) ok = millis() - t < 2000;
    uint32_t now = DWT->CYCCNT;
    *high = between(last, now, TIM1->CCR4);
    break;
  }
  TIM1->CR1 = 0;
  DMA1_Channel6->CCR = 0;
  if (mode != UART) pinMode(PA10, INPUT);
  return ok;
}

static uint32_t lineConfig() {
  uint32_t c = Serial.stopbits() == USBSerial::TWO_STOP_BITS ? TWO_STOP : 0;
  switch (Serial.paritytype()) {
    case USBSerial::EVEN_PARITY: return c | PARITY_EVEN;
    case USBSerial::ODD_PARITY: return c | PARITY_ODD;
    default: return c;
  }
}

static void resetPins() {  // EN and IO0 belong to the bridge only
  for (uint8_t p : {EN_PIN, IO0_PIN}) {
    pinMode(p, INPUT);  // the core ignores digitalWrite() before the first pinMode()
    digitalWrite(p, HIGH);
    pinMode(p, OUTPUT_OPEN_DRAIN);
  }
}

static void followHost() {
  static uint32_t baud, config;
  static bool wasOpen;
  uint32_t b = Serial.baud(), c = lineConfig();
  bool open = hostLines & 1, menu = b < MIN_BAUD;
  if (!menu || !open) menuBaud = 0;
  static uint32_t menuDue;  // delayed: PC programs flush their input right after opening
  if (menu && open && !wasOpen) menuDue = millis() + 150;
  if (!menu || !open) menuDue = 0;
  if (menuDue && (int32_t)(millis() - menuDue) >= 0) { menuDue = 0; showMenu(); }
  if (commandMode && wasOpen && !open) toolsRelease();  // nobody is watching: all pins off
  wasOpen = open;
  if (menuBaud) { b = menuBaud; c = PARITY_NONE; }
  if (b == baud && c == config) return;
  baud = b;
  config = c;
  bool wasCommand = commandMode;
  commandMode = b < MIN_BAUD;
  if (commandMode) {
    // Ctrl+X comes back to UART mode, everything else starts with all pins off.
    if (menu && open && mode == UART) { setMode(UART); newline(); prompt(); }
    else { toolsRelease(); if (open && !menuDue) menuDue = millis() + 150; }
    return;
  }
  if (wasCommand || !(USART1->CR1 & USART_CR1_UE)) resetPins();
  if (!menuBaud) mode = HIZ;
  uartSetup(b, c);
}

void setup() {
  Serial.begin(115200);  // USB CDC; the core reports 115200 until the PC sets a rate
  Serial.dtr(false);  // send to the PC even without DTR: esptool clears it after a reset
  coreControl = USBD_CDC_fops.Control;
  USBD_CDC_fops.Control = onControl;
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  pinMode(PC13, OUTPUT);
  digitalWrite(PC13, LOW);  // on-board LED on = bridge running
  followHost();
}

void loop() {
  static uint32_t last;  // last transfer in either direction
  followHost();
  if (commandMode) return toolsPoll();
  driveReset();
  int n = Serial.available();
  if (n > 0 && !txBusy()) {
    n = Serial.readBytes(txBlock, min(n, (int)sizeof txBlock));
    uint8_t *esc = menuBaud ? (uint8_t *)memchr(txBlock, 0x18, n) : nullptr;  // Ctrl+X
    if (esc) { menuBaud = 0; n = esc - txBlock; }
    txStart(n);
    last = millis();
  }
  uint8_t buf[64];
  n = readRx(buf, sizeof buf);
  if (n > 0) { Serial.write(buf, n); last = millis(); }
  // LED (active low): steady on = idle, blinking = data moving
  uint32_t now = millis();
  digitalWrite(PC13, last && now - last < 100 && (now / 50) % 2 ? HIGH : LOW);
}
