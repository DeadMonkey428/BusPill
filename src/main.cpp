#include "tools.h"
#include "usbd_cdc_if.h"

// Baud rate and format follow the PC. Below 1200 baud (use 300) the port is a command prompt,
// see tools.h. A bridge started there ends with Ctrl+X or on closing the port.
static const uint32_t MIN_BAUD = 1200;

static const int SWD_WAIT = 2;  // loops per half clock; raise it for long wires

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
