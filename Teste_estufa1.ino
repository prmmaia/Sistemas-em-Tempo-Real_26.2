
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"

#if configTICK_RATE_HZ != 1000
#error "O tick do FreeRTOS precisa ser 1000 Hz."
#endif


#define NUM_ESTUFAS 1                      
const int PIN_SENSOR[NUM_ESTUFAS] = { 4 };  
const int PIN_LED[NUM_ESTUFAS]    = { 15 }; 
const int PIN_BOTAO = 6;                   
const int NUCLEO = 1;


const int CAL_ESCURO[NUM_ESTUFAS] = { 2460 };   
const int CAL_CLARO[NUM_ESTUFAS]  = { 4095 };

const int ESCALA_MAX = 1000;


struct ConfigPID {
  uint32_t periodoMs;
  UBaseType_t prioridade;
  float kp, ki;
};
const ConfigPID CFG_PID[NUM_ESTUFAS] = {
  { 50, 5, 0.5f, 4.0f },                    
};

const uint32_t T1_PERIODO_MS = 20;
const uint32_t T4_PERIODO_MS = 100;
const uint32_t T6_DEADLINE_US = 1000;
const uint32_t DEBOUNCE_MS = 100;
const UBaseType_t PRIO_T1 = 6, PRIO_T4 = 2, PRIO_T6 = 7;
const TickType_t TIMEOUT_MUTEX = pdMS_TO_TICKS(5);   

#define TAM_BUFFER 16


struct EstadoEstufa {
  int luz;            
  uint32_t tMs;       
  int setpoint;       
  int pwm;            
};
EstadoEstufa estado[NUM_ESTUFAS];
SemaphoreHandle_t mutexEstado[NUM_ESTUFAS];

volatile bool emergencia = false;

struct Amostra {
  int estufa;
  int luz;
  uint32_t tMs;
};
Amostra buffer[TAM_BUFFER];
int idxEscrita = 0, idxLeitura = 0;
SemaphoreHandle_t semVagasLivres, semVagasOcupadas, mutexBuffer;

//Botão
SemaphoreHandle_t semBotao;
volatile int64_t tBotaoUs = 0;
volatile TickType_t ultimoBotaoTick = 0;

enum { IDX_T1, IDX_T4, IDX_T6, IDX_PID };   
volatile uint32_t perdidos[IDX_PID + NUM_ESTUFAS];


uint32_t totalPerdidos() {
  uint32_t t = 0;
  for (int k = 0; k < IDX_PID + NUM_ESTUFAS; k++) t += perdidos[k];
  return t;
}


int64_t inicioJob(int64_t &liberacaoUs) {
  const int64_t agora = esp_timer_get_time();
  if (agora < liberacaoUs) liberacaoUs = agora;
  return agora;
}

void fimJob(int idx, int64_t liberacaoUs, uint32_t deadlineMs) {
  if (esp_timer_get_time() - liberacaoUs > (int64_t)deadlineMs * 1000) {
    perdidos[idx] = perdidos[idx] + 1;
  }
}

uint8_t checksum(const char *s) {
  uint8_t cs = 0;
  while (*s) cs ^= (uint8_t)*s++;
  return cs;
}

void enviar(const char *payload) {
  char quadro[128];
  const int n = snprintf(quadro, sizeof quadro, "$%s*%02X\n", payload, checksum(payload));
  if (n > 0 && n < (int)sizeof quadro) Serial.write((const uint8_t *)quadro, n);
}

int lerLuz(int i) {
  int soma = 0;
  for (int k = 0; k < 32; k++) soma += analogRead(PIN_SENSOR[i]);
  const long luz = (long)(soma / 32 - CAL_ESCURO[i]) * ESCALA_MAX / (CAL_CLARO[i] - CAL_ESCURO[i]);
  return constrain((int)luz, 0, ESCALA_MAX);
}


int escreverPwm(int i, int pwm) {
  if (emergencia) pwm = 0;
  analogWrite(PIN_LED[i], pwm * 255 / ESCALA_MAX);
  if (emergencia) {
    analogWrite(PIN_LED[i], 0);
    pwm = 0;
  }
  return pwm;
}


void IRAM_ATTR isrBotao() {
  const TickType_t agora = xTaskGetTickCountFromISR();
  if ((TickType_t)(agora - ultimoBotaoTick) < pdMS_TO_TICKS(DEBOUNCE_MS)) return;
  ultimoBotaoTick = agora;
  tBotaoUs = esp_timer_get_time();
  BaseType_t acordou = pdFALSE;
  xSemaphoreGiveFromISR(semBotao, &acordou);
  if (acordou == pdTRUE) portYIELD_FROM_ISR();
}


void tarefaAquisicao(void *) {
  TickType_t ultimoDespertar = xTaskGetTickCount();
  int64_t liberacaoUs = esp_timer_get_time();

  for (;;) {
    const int64_t inicioUs = inicioJob(liberacaoUs);
    const uint32_t tMs = (uint32_t)(inicioUs / 1000);

    for (int i = 0; i < NUM_ESTUFAS; i++) {
      const int luz = lerLuz(i);

      
      if (xSemaphoreTake(mutexEstado[i], TIMEOUT_MUTEX) == pdTRUE) {
        estado[i].luz = luz;
        estado[i].tMs = tMs;
        xSemaphoreGive(mutexEstado[i]);
      }

      
      if (xSemaphoreTake(semVagasLivres, 0) == pdTRUE) {
        if (xSemaphoreTake(mutexBuffer, TIMEOUT_MUTEX) == pdTRUE) {
          buffer[idxEscrita] = { i, luz, tMs };
          idxEscrita = (idxEscrita + 1) % TAM_BUFFER;
          xSemaphoreGive(mutexBuffer);
          xSemaphoreGive(semVagasOcupadas);
        } else {
          xSemaphoreGive(semVagasLivres);   
        }
      }
    }

    fimJob(IDX_T1, liberacaoUs, T1_PERIODO_MS);
    vTaskDelayUntil(&ultimoDespertar, pdMS_TO_TICKS(T1_PERIODO_MS));
    liberacaoUs += (int64_t)T1_PERIODO_MS * 1000;
  }
}


void tarefaControle(void *param) {
  const int i = (int)(intptr_t)param;
  const ConfigPID &cfg = CFG_PID[i];
  const float dt = cfg.periodoMs / 1000.0f;
  float integral = 0.0f;                    

  TickType_t ultimoDespertar = xTaskGetTickCount();
  int64_t liberacaoUs = esp_timer_get_time();

  for (;;) {
    inicioJob(liberacaoUs);

    
    int luz = 0, sp = 0;
    bool copiou = false;
    if (xSemaphoreTake(mutexEstado[i], TIMEOUT_MUTEX) == pdTRUE) {
      luz = estado[i].luz;
      sp = estado[i].setpoint;
      xSemaphoreGive(mutexEstado[i]);
      copiou = true;
    }

    if (copiou) {                           
      
      int saida = 0;
      if (emergencia) {
        integral = 0.0f;
      } else {
        const float erro = (float)(sp - luz);
        integral = constrain(integral + cfg.ki * erro * dt, 0.0f, (float)ESCALA_MAX);
        saida = constrain((int)lroundf(cfg.kp * erro + integral), 0, ESCALA_MAX);
      }

      const int aplicado = escreverPwm(i, saida);
      if (xSemaphoreTake(mutexEstado[i], TIMEOUT_MUTEX) == pdTRUE) {
        estado[i].pwm = aplicado;
        xSemaphoreGive(mutexEstado[i]);
      }
    }

    fimJob(IDX_PID + i, liberacaoUs, cfg.periodoMs);
    vTaskDelayUntil(&ultimoDespertar, pdMS_TO_TICKS(cfg.periodoMs));
    liberacaoUs += (int64_t)cfg.periodoMs * 1000;
  }
}


void processarComando(char *linha) {
  char *ini = strchr(linha, '$');
  char *ast = ini ? strrchr(ini, '*') : nullptr;
  if (!ast) return;
  *ast = '\0';
  char *payload = ini + 1;
  if (strtoul(ast + 1, nullptr, 16) != checksum(payload)) return;

  char resposta[32];
  int z = 0, sp = 0;
  if (strcmp(payload, "R") == 0) {
    emergencia = false;                     
    enviar("K,R,0,ok");
  } else if (sscanf(payload, "S,%d,%d", &z, &sp) == 2) {
    bool ok = (z >= 1 && z <= NUM_ESTUFAS && sp >= 0 && sp <= ESCALA_MAX);
    if (ok) {
      ok = (xSemaphoreTake(mutexEstado[z - 1], TIMEOUT_MUTEX) == pdTRUE);
      if (ok) {
        estado[z - 1].setpoint = sp;
        xSemaphoreGive(mutexEstado[z - 1]);
      }
    }
    snprintf(resposta, sizeof resposta, "K,S,%d,%s", z, ok ? "ok" : "erro");
    enviar(resposta);
  }
}

void tarefaTelemetria(void *) {
  uint32_t seq[NUM_ESTUFAS] = {};
  int luz[NUM_ESTUFAS] = {};
  uint32_t tMs[NUM_ESTUFAS] = {};
  char linha[64];
  size_t len = 0;

  TickType_t ultimoDespertar = xTaskGetTickCount();
  int64_t liberacaoUs = esp_timer_get_time();

  for (;;) {
    inicioJob(liberacaoUs);

    while (Serial.available() > 0) {
      const char c = (char)Serial.read();
      if (c == '\n') {
        linha[len] = '\0';
        processarComando(linha);
        len = 0;
      } else if (c != '\r' && len < sizeof(linha) - 1) {
        linha[len++] = c;
      }
    }

    while (xSemaphoreTake(semVagasOcupadas, 0) == pdTRUE) {
      if (xSemaphoreTake(mutexBuffer, TIMEOUT_MUTEX) != pdTRUE) {
        xSemaphoreGive(semVagasOcupadas);   // devolve; tenta no próximo ciclo
        break;
      }
      const Amostra a = buffer[idxLeitura];
      idxLeitura = (idxLeitura + 1) % TAM_BUFFER;
      xSemaphoreGive(mutexBuffer);
      xSemaphoreGive(semVagasLivres);
      luz[a.estufa] = a.luz;
      tMs[a.estufa] = a.tMs;
    }

    const uint32_t dl = totalPerdidos();
    const bool emg = emergencia;
    const unsigned alarmes = (emg ? 0x1 : 0) | (dl > 0 ? 0x4 : 0);   
    for (int i = 0; i < NUM_ESTUFAS; i++) {
      int sp = 0, pwm = 0;
      if (xSemaphoreTake(mutexEstado[i], TIMEOUT_MUTEX) == pdTRUE) {
        sp = estado[i].setpoint;
        pwm = estado[i].pwm;
        xSemaphoreGive(mutexEstado[i]);
      }
      char payload[96];
      snprintf(payload, sizeof payload, "T,%d,%lu,%lu,%d,%d,%d,%c,%X,%lu", i + 1,
               (unsigned long)seq[i]++, (unsigned long)tMs[i], luz[i], sp, pwm,
               emg ? 'E' : 'A', alarmes, (unsigned long)dl);
      enviar(payload);
    }

    fimJob(IDX_T4, liberacaoUs, T4_PERIODO_MS);
    vTaskDelayUntil(&ultimoDespertar, pdMS_TO_TICKS(T4_PERIODO_MS));
    liberacaoUs += (int64_t)T4_PERIODO_MS * 1000;
  }
}


void tarefaEmergencia(void *) {
  for (;;) {
    if (xSemaphoreTake(semBotao, portMAX_DELAY) != pdTRUE) continue;
    const int64_t tBotao = tBotaoUs;

    emergencia = true;
    for (int i = 0; i < NUM_ESTUFAS; i++) analogWrite(PIN_LED[i], 0);

    if (esp_timer_get_time() - tBotao > T6_DEADLINE_US) perdidos[IDX_T6] = perdidos[IDX_T6] + 1;

    for (int i = 0; i < NUM_ESTUFAS; i++) {
      if (xSemaphoreTake(mutexEstado[i], TIMEOUT_MUTEX) == pdTRUE) {
        estado[i].pwm = 0;
        xSemaphoreGive(mutexEstado[i]);
      }
    }
  }
}


void setup() {
  Serial.begin(115200);
  analogReadResolution(12);

  for (int i = 0; i < NUM_ESTUFAS; i++) {
    estado[i] = { 0, 0, 0, 0 };
    mutexEstado[i] = xSemaphoreCreateMutex();
    analogWrite(PIN_LED[i], 0);
  }
  mutexBuffer      = xSemaphoreCreateMutex();
  semVagasLivres   = xSemaphoreCreateCounting(TAM_BUFFER, TAM_BUFFER);
  semVagasOcupadas = xSemaphoreCreateCounting(TAM_BUFFER, 0);
  semBotao         = xSemaphoreCreateBinary();

  pinMode(PIN_BOTAO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BOTAO), isrBotao, FALLING);

  
  xTaskCreatePinnedToCore(tarefaEmergencia, "T6_Emergencia", 4096, nullptr, PRIO_T6, nullptr, NUCLEO);
  xTaskCreatePinnedToCore(tarefaAquisicao,  "T1_Aquisicao",  4096, nullptr, PRIO_T1, nullptr, NUCLEO);
  for (int i = 0; i < NUM_ESTUFAS; i++) {
    xTaskCreatePinnedToCore(tarefaControle, "T2_PID", 4096, (void *)(intptr_t)i,
                            CFG_PID[i].prioridade, nullptr, NUCLEO);
  }
  xTaskCreatePinnedToCore(tarefaTelemetria, "T4_Telemetria", 6144, nullptr, PRIO_T4, nullptr, NUCLEO);
}

void loop() {
  vTaskDelay(portMAX_DELAY);   
}