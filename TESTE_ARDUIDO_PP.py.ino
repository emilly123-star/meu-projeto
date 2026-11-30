#include "ssd1306h.h"
#include "MAX30102.h"
#include "Pulse.h"
#include <avr/pgmspace.h>
#include <EEPROM.h>
#include <avr/sleep.h>
#include <stdbool.h>

#ifndef cbi
#define cbi(sfr, bit) (_SFR_BYTE(sfr) &= ~_BV(bit))
#endif
#ifndef sbi
#define sbi(sfr, bit) (_SFR_BYTE(sfr) |= _BV(bit))
#endif

#define LED LED_BUILTIN
#define BUTTON 3
#define OPTIONS 7
#define MAXWAVE 72
#define TAM_HISTORICO 8  // Quantidade de medições para a média

/* Objetos das bibliotecas externas */
SSD1306 oled;
MAX30102 sensor;
Pulse pulseIR;
Pulse pulseRed;
MAFilter bpm;

/* Estrutura de dados para a onda PPG */
typedef struct {
  uint8_t waveform[MAXWAVE];
  uint8_t disp_wave[MAXWAVE];
  uint8_t wavep;
} Waveform;

Waveform wave;

/* Protótipos das funções */
int getVCC(void);
void print_digit(int x, int y, long val, char c, uint8_t field, int BIG);
void wave_init(Waveform *w);
void wave_record(Waveform *w, int waveval);
void wave_scale(Waveform *w);
void wave_draw(const Waveform *w, uint8_t X);
void registrar_medicao(int bpm_val, int spo2_val);
void calcular_medias(int *media_bpm, int *media_spo2);
void button(void);
void checkbutton(void);
void Display_5(void);
void go_sleep(void);
void desenhar_acentos_tela2(void);
void draw_oled(int msg);
void setup(void);
void loop(void);


const uint8_t spo2_table[184] PROGMEM = {
  95, 95, 95, 96, 96, 96, 97, 97, 97, 97, 97, 98, 98, 98, 98, 98, 99, 99, 99, 99,
  99, 99, 99, 99, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100,
  100, 100, 100, 100, 99, 99, 99, 99, 99, 99, 99, 99, 98, 98, 98, 98, 98, 98, 97, 97,
  97, 97, 96, 96, 96, 96, 95, 95, 95, 94, 94, 94, 93, 93, 93, 92, 92, 92, 91, 91,
  90, 90, 89, 89, 89, 88, 88, 87, 87, 86, 86, 85, 85, 84, 84, 83, 82, 82, 81, 81,
  80, 80, 79, 78, 78, 77, 76, 76, 75, 74, 74, 73, 72, 72, 71, 70, 69, 69, 68, 67,
  66, 66, 65, 64, 63, 62, 62, 61, 60, 59, 58, 57, 56, 56, 55, 54, 53, 52, 51, 50,
  49, 48, 47, 46, 45, 44, 43, 42, 41, 40, 39, 38, 37, 36, 35, 34, 33, 31, 30, 29,
  28, 27, 26, 25, 23, 22, 21, 20, 19, 17, 16, 15, 14, 12, 11, 10, 9, 7, 6, 5,
  3, 2, 1
};

int beatAvg;
int SPO2, SPO2f;
int voltage;
bool filter_for_graph = false;
bool draw_Red = false;
volatile uint8_t pcflag = 0;  // 'volatile' obrigatório para variáveis usadas em interrupção
uint8_t istate = 0;
uint8_t sleep_counter = 0;

/* Buffer circular para armazenar as últimas 8 medições */
int hist_bpm[TAM_HISTORICO];
int hist_spo2[TAM_HISTORICO];
uint8_t hist_indice = 0;  // Próxima posição a ser gravada (0 a 7)
uint8_t hist_total = 0;   // Total de medições armazenadas até o momento (máx. 8)

/* Controle não-bloqueante da tela de média (Tela 5) */
bool mostrando_tela5 = false;
unsigned long tempo_tela5 = 0;
bool alerta_remoto = false;

int getVCC(void) {
#if defined(__AVR_ATmega1284P__)
  ADMUX = _BV(REFS0) | _BV(MUX4) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
#else
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
#endif
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  uint8_t low = ADCL;
  unsigned int val = (ADCH << 8) | low;
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));
  low = ADCL;
  val = (ADCH << 8) | low;

  return (((long)1024 * 1100) / val) / 100;
}

void print_digit(int x, int y, long val, char c, uint8_t field, int BIG) {
  uint8_t ff = field;
  do {
    char ch = (val != 0) ? val % 10 + '0' : c;
    oled.drawChar(x + BIG * (ff - 1) * 6, y, ch, BIG);
    val = val / 10;
    --ff;
  } while (ff > 0);
}

/* Funções de manipulação da struct Waveform */
void wave_init(Waveform *w) {
  w->wavep = 0;
}

void wave_record(Waveform *w, int waveval) {
  waveval = waveval / 8;
  waveval += 128;
  waveval = waveval < 0 ? 0 : waveval;
  w->waveform[w->wavep] = (uint8_t)((waveval > 255) ? 255 : waveval);
  w->wavep = (w->wavep + 1) % MAXWAVE;
}

void wave_scale(Waveform *w) {
  uint8_t maxw = 0;
  uint8_t minw = 255;
  for (int i = 0; i < MAXWAVE; i++) {
    maxw = w->waveform[i] > maxw ? w->waveform[i] : maxw;
    minw = w->waveform[i] < minw ? w->waveform[i] : minw;
  }
  uint8_t scale8 = (maxw - minw) / 4 + 1;
  uint8_t index = w->wavep;
  for (int i = 0; i < MAXWAVE; i++) {
    w->disp_wave[i] = 31 - ((uint16_t)(w->waveform[index] - minw) * 8) / scale8;
    index = (index + 1) % MAXWAVE;
  }
}

void wave_draw(const Waveform *w, uint8_t X) {
  for (int i = 0; i < MAXWAVE; i++) {
    uint8_t y = w->disp_wave[i];
    oled.drawPixel(X + i, y);
    if (i < MAXWAVE - 1) {
      uint8_t nexty = w->disp_wave[i + 1];
      if (nexty > y) {
        for (uint8_t iy = y + 1; iy < nexty; ++iy)
          oled.drawPixel(X + i, iy);
      }
      else if (nexty < y) {
        for (uint8_t iy = nexty + 1; iy < y; ++iy)
          oled.drawPixel(X + i, iy);
      }
    }
  }
}

/* Salva uma medição válida no buffer circular de 8 posições */
void registrar_medicao(int bpm_val, int spo2_val) {
  if (bpm_val <= 0 || spo2_val <= 0 || spo2_val > 100) return;

  hist_bpm[hist_indice] = bpm_val;
  hist_spo2[hist_indice] = spo2_val;

  hist_indice = (hist_indice + 1) % TAM_HISTORICO;
  if (hist_total < TAM_HISTORICO) {
    hist_total++;
  }
}

/* Calcula a média das medições armazenadas (até 8) */
void calcular_medias(int *media_bpm, int *media_spo2) {
  if (hist_total == 0) {
    *media_bpm = 0;
    *media_spo2 = 0;
    return;
  }

  long soma_bpm = 0;
  long soma_spo2 = 0;
  for (uint8_t i = 0; i < hist_total; i++) {
    soma_bpm += hist_bpm[i];
    soma_spo2 += hist_spo2[i];
  }

  *media_bpm = soma_bpm / hist_total;
  *media_spo2 = soma_spo2 / hist_total;
}

void button(void) {
  pcflag = 1;
}

void checkbutton(void) {
  if (pcflag && !digitalRead(BUTTON)) {
    istate = (istate + 1) % 4;
    filter_for_graph = istate & 0x01;
    draw_Red = istate & 0x02;
    EEPROM.write(OPTIONS, filter_for_graph);
    EEPROM.write(OPTIONS + 1, draw_Red);
  }
  pcflag = 0;
}

void Display_5(void) {
  if (pcflag) {
    pcflag = 0;
    if (!digitalRead(BUTTON)) {
      mostrando_tela5 = true;
      tempo_tela5 = millis();
      draw_oled(5);
    }
  }

  // Mantém a tela 5 visível por 2 segundos sem travar a leitura do sensor
  if (mostrando_tela5 && (millis() - tempo_tela5 >= 2000)) {
    mostrando_tela5 = false;
  }
}

void go_sleep(void) {
  oled.fill(0);
  oled.off();
  delay(10);
  sensor.off();
  delay(10);
  cbi(ADCSRA, ADEN);
  delay(10);
  pinMode(0, INPUT);
  pinMode(2, INPUT);
  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_mode();
  setup();
}

void desenhar_acentos_tela2(void) {
  // Cedilha embaixo do 'C' de OXIGENACAO
  oled.drawPixel(44, 27);
  oled.drawPixel(43, 28);

  // Til (~) em cima do 'A' de OXIGENACAO
  oled.drawPixel(49, 18);
  oled.drawPixel(50, 18);
  oled.drawPixel(51, 17);
}

void draw_oled(int msg) {
  oled.firstPage();
  do {
    switch (msg) {
      case 0:
        oled.drawStr(10, 0, F("ERRO NO DISPOSITIVO"), 1);
        break;
      case 1:
        oled.drawStr(0, 0, F("POSICIONE"), 2);
        oled.drawStr(25, 18, F("SEU DEDO"), 2);
        break;
      case 2:
        print_digit(86, 0, beatAvg, ' ', 3, 2);
        oled.drawStr(0, 3, F("BATIMENTOS"), 1);
        oled.drawStr(0, 20, F("OXIGENACAO"), 1);
        desenhar_acentos_tela2();
        print_digit(73, 16, SPO2f, ' ', 3, 2);
        oled.drawChar(116, 16, '%', 2);
        break;
      case 3:
        oled.drawStr(16, 3, F("Oximetro"), 2);
        oled.drawStr(16, 17, F("de Pulso"), 2);
        oled.drawPixel(46, 0);
        oled.drawPixel(45, 1);
        break;
      case 4:
        oled.drawStr(10, 12, F("DESLIGA EM"), 1);
        oled.drawChar(76, 12, 10 - sleep_counter / 10 + '0');
        oled.drawChar(82, 12, 's');
        break;
      case 5: {
        int mediaBPM = 0, mediaSPO2 = 0;
        calcular_medias(&mediaBPM, &mediaSPO2);

        oled.drawStr(0, 3, F("Pulso Med."), 1);
        oled.drawStr(0, 20, F("Oxig. Med."), 1);

        if (hist_total == 0) {
          oled.drawStr(75, 0, F("---"), 2);
          oled.drawStr(73, 16, F("---"), 2);
        } else {
          print_digit(75, 0, mediaBPM, ' ', 3, 2);
          print_digit(73, 16, mediaSPO2, ' ', 3, 2);
        }
        oled.drawChar(116, 16, '%', 2);
        break;
      }
    }
  } while (oled.nextPage());
}

void setup(void) {
  Serial.begin(9600);
  pinMode(LED, OUTPUT);
  pinMode(BUTTON, INPUT_PULLUP);
  wave_init(&wave);
  filter_for_graph = EEPROM.read(OPTIONS);
  draw_Red = EEPROM.read(OPTIONS + 1);
  oled.init();
  oled.fill(0x00);
  draw_oled(3);
  delay(3000);
  if (!sensor.begin()) {
    draw_oled(0);
    while (1);
  }
  sensor.setup();
  attachInterrupt(digitalPinToInterrupt(BUTTON), button, FALLING);
  pcflag = 0;
}

long lastBeat = 0;
long displaytime = 0;
bool led_on = false;

void loop(void) {
  sensor.check();
  long now = millis();
  if (!sensor.available()) return;
  uint32_t irValue = sensor.getIR();
  uint32_t redValue = sensor.getRed();
  sensor.nextSample();

  if (irValue < 5000) {
    mostrando_tela5 = false;
    voltage = getVCC();
    checkbutton();
    draw_oled(sleep_counter <= 50 ? 1 : 4);
    delay(200);
    ++sleep_counter;
    if (sleep_counter > 100) {
      go_sleep();
      sleep_counter = 0;
    }
  } else {
    sleep_counter = 0;
    int16_t IR_signal, Red_signal;
    bool beatRed, beatIR;

    if (!filter_for_graph) {
      IR_signal = pulseIR.dc_filter(irValue);
      Red_signal = pulseRed.dc_filter(redValue);
      beatRed = pulseRed.isBeat(pulseRed.ma_filter(Red_signal));
      beatIR = pulseIR.isBeat(pulseIR.ma_filter(IR_signal));
    } else {
      IR_signal = pulseIR.ma_filter(pulseIR.dc_filter(irValue));
      Red_signal = pulseRed.ma_filter(pulseRed.dc_filter(redValue));
      beatRed = pulseRed.isBeat(Red_signal);
      beatIR = pulseIR.isBeat(IR_signal);
    }

    wave_record(&wave, draw_Red ? -Red_signal : -IR_signal);

    if (draw_Red ? beatRed : beatIR) {
      long btpm = 60000 / (now - lastBeat);
      bool batimento_valido = false;

      if (btpm > 0 && btpm < 200) {
        beatAvg = bpm.filter((int16_t)btpm);
        batimento_valido = true;
      }

      lastBeat = now;
      digitalWrite(LED, HIGH);
      led_on = true;

      long numerator = (pulseIR.avgAC() * pulseRed.avgDC()) / 256;
      long denominator = (pulseIR.avgDC() * pulseRed.avgAC()) / 256;
      int RX100 = (denominator > 0) ? (numerator * 100) / denominator : 999;

      SPO2f = (10400 - RX100 * 17 + 50) / 100;
      if (SPO2f > 100) SPO2f = 100;
      if (SPO2f < 0) SPO2f = 0;

      if ((RX100 >= 0) && (RX100 < 184))
        SPO2 = pgm_read_byte_near(&spo2_table[RX100]);

      // Salva no histórico de 8 medições sempre que um batimento válido ocorre
      if (batimento_valido) {
        registrar_medicao(beatAvg, SPO2f);
        Serial.print(beatAvg);
        Serial.print(",");
        Serial.println(SPO2f);
      }
    }

    // Atualiza a tela principal apenas se a tela de média não estiver ativa
    if (!mostrando_tela5 && (now - displaytime > 50)) {
      displaytime = now;
      wave_scale(&wave);
      draw_oled(2);
    }

    Display_5();
  }
  if (Serial.available() > 0) {
  char cmd = Serial.read();
  if (cmd == '1') {
    alerta_remoto = true;
    digitalWrite(LED, HIGH);
  } else if (cmd == '0') {
    alerta_remoto = false;
    digitalWrite(LED, LOW);
  }
 }

// Mantém o piscar normal do pulso apenas quando o alerta remoto estiver desligado
  if (!alerta_remoto && led_on && (now - lastBeat) > 25) {
    digitalWrite(LED, LOW);
    led_on = false;
  }
  
}