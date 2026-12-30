/**
  ******************************************************************************
  * @file    power.c
  * @brief   Силовая часть: TIM1 (ШИМ MCU buck), ADC1 (обратная связь),
  *          TIM3 (уставка LM25116), защиты.
  *
  *  Как устроен быстрый контур MCU buck (каждый такт ШИМ, 100 кГц = 10 мкс):
  *
  *   TIM1 CNT  0 ..................... CCR4 ............ CCR1 ......... 999
  *   PA8 (HO)  ‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾|_______________
  *   OC4REF    _______________________|‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾  (PWM2)
  *                                    ^ фронт OC4REF -> TRGO -> injected-преобразование
  *                                      ADC1_IN0 (Vout), 28 тактов выборки
  *                                      -> JEOC -> ADC_IRQHandler()
  *
  *  CCR4 ставится в середину самого длинного из интервалов "ключ открыт" /
  *  "ключ закрыт", подальше от фронтов переключения (там звон и помехи).
  *  CCR1/CCR4 с предзагрузкой: новое значение применяется со следующего периода.
  *
  *  Защиты:
  *   - OVP по каждому отсчёту АЦП (2 отсчёта подряд выше порога -> авария);
  *   - насыщение АЦП (выход > ~14.2 В, МК его уже не видит) -> авария;
  *   - ограничение скважности duty_max (бутстреп IR2127 должен успевать зарядиться);
  *   - плавное нарастание скважности (duty_slew);
  *   - главный цикл следит, что прерывание АЦП живо (иначе -> авария);
  *   - IWDG ~250 мс: завис главный цикл -> сброс МК -> ключ выключен;
  *   - при остановке отладчиком TIM1 останавливается и его выход принудительно
  *     уходит в 0 (DBG_TIM1_STOP + OSSI), IWDG тоже замораживается;
  *   - выключение ключа через MOE: выход PA8 активно держится в 0.
  ******************************************************************************
  */
#pragma GCC optimize ("O2")   /* быстрый ISR даже в Debug-сборке с -O0 */

#include "power.h"
#include "main.h"

/* ---- Отладочная нога: TE7 = PB2. Высокий уровень = время работы ISR -------*/
#define DBG_PIN_PORT   GPIOB
#define DBG_PIN        2U
#define DBG_PIN_HIGH() (DBG_PIN_PORT->BSRR = (1UL << DBG_PIN))
#define DBG_PIN_LOW()  (DBG_PIN_PORT->BSRR = (1UL << (DBG_PIN + 16U)))

/* ---- Параметры АЦП --------------------------------------------------------*/
/* ADCCLK = PCLK2/4 = 25 МГц. Делитель 33k||10k = 7.7 кОм: 3 такта мало,
 * 28 тактов (1.12 мкс) с запасом. Полное преобразование 28+12 = 40 тактов = 1.6 мкс */
#define ADC_SMP_28     2U
#define ADC_SMP_84     4U
#define ADC_SAT_RAW    4085U

#define OVP_COUNT      2U        /* сколько отсчётов подряд выше порога до аварии */
#define CCR4_GUARD     60U       /* не ближе 0.6 мкс к краям периода               */
#define ADC_SAMPLE_LEAD 56U      /* старт выборки за ~0.56 мкс до середины интервала */

/* ---- Глобальные структуры (видны в CubeMonitor) --------------------------*/
Buck_t buck =
{
  /* ТЕСТ: сразу после старта замкнутый контур, уставка 5 В.
   * Для штатной работы вернуть BUCK_MODE_OFF */
  .mode_request   = BUCK_MODE_CLOSED_LOOP,
  .duty_target    = 0.10f,             /* только для OPEN_LOOP                */
  .duty_slew      = 0.00005f,          /* 0 -> 0.6 примерно за 120 мс       */
  .duty_max       = 0.90f,
  .ovp_level      = 13.0f,
  .cmd_clear_fault = 0,
  .auto_restart   = 1,                 /* после аварии через 1 с пробует снова */
  .restart_delay_ms = 1000,
  .mode           = BUCK_MODE_OFF,
  .fault          = BUCK_FAULT_NONE,
  .vout_gain      = ADC_VREF / ADC_FULL_SCALE / VDIV_K,

  /*
   * ПИД рассчитан на модели (L = 47 мкГн, C = 330 + 20 мкФ, резонанс ~1.2 кГц):
   *   два нуля регулятора на 1.1 кГц (компенсируют двойной полюс LC),
   *   частота среза ~2 кГц, фильтр производной 5 кГц.
   *   Ki = 2*pi*fc, Kp = 2*Ki/wz, Kd = Ki/wz^2
   * Проверено симуляцией с переключениями: ESR 30..300 мОм, нагрузка
   * 10 -> 5 Ом при 12 В: провал ~0.15..0.35 В, без раскачки.
   */
  .v_set          = 5.0f,
  .vref_slew      = 600.0f,            /* 0 -> 12 В за 20 мс                   */
  .vin            = 20.0f,
  .kp             = 3.64f,
  .ki             = 12566.0f,
  .kd             = 2.63e-4f,
  .d_filter_hz    = 5000.0f,           /* было 15 кГц: шум и пульсации через D дёргали скважность */

  /*
   * Набор для прерывистого тока (лёгкая нагрузка). В DCM резонанса LC нет,
   * силовая часть ведёт себя как звено 1-го порядка с медленным полюсом
   * (~2/(R*C), единицы Гц) и большим усилением. Нужен ПИ с нулём ниже среза
   * и без D. Подобрано симуляцией на 120 Ом / 5 В: скачки скважности от
   * периода к периоду примерно вдвое меньше, чем с набором CCM.
   */
  .sched_enable   = 1,
  .kp_dcm         = 5.0f,
  .ki_dcm         = 2000.0f,
  .kd_dcm         = 0.0f,
  .sched_r_hi     = 0.85f,
  .sched_r_lo     = 0.60f,
  /* Быстрый выход из режима лёгкой нагрузки при подключении нагрузки:
   * без него переключатель ждёт фильтр ~0.5 мс, и всё это время отвечает
   * медленный ПИ с интегратором около -3 В. Модель (5 В, 0 -> 1 А):
   * провал 0.72 В -> 0.17 В. Порог 0.05 В уже срабатывает от шума. */
  .sched_fast_err = 0.10f,
  /* Без этого условия срабатывало и без нагрузки: выход медленно спадал на
   * 0.1 В, контур рывком давал полную скважность -> пила ~150 Гц, 0.5 В.
   * Подключение 1 А: ~145 мВ за 50 мкс; спад без нагрузки: ~3 мВ. */
  .sched_fast_drop = 0.03f,           /* между средними по 4 отсчёта (~40 мкс) */
};

/* Коэффициенты для ISR, пересчитываются в главном цикле из kp/ki/kd/... */
static volatile float c_d_a;     /* Tf / (Tf + Ts)                */
static volatile float c_d_inv;   /* 1 / (Tf + Ts)                 */
static volatile float c_slew;    /* шаг уставки за такт, В        */
static volatile float c_inv_vin; /* 1 / Vin                       */
static float y_prev;             /* предыдущее измерение (для D)  */
#define VHIST_LEN 8U             /* 8 отсчётов = 80 мкс           */
static float    vhist[VHIST_LEN];/* история Vout для оценки скорости падения */
static uint32_t vhist_idx;       /* куда пишется следующий отсчёт */
static uint32_t fast_persist;    /* сколько отсчётов подряд выполнено условие */

#define BUCK_TS   (1.0f / (float)BUCK_PWM_FREQ_HZ)

/*
 * Модель LM25116 с подмешиванием в FB (LM358 повторитель, R18 = 2.2k в узел FB):
 *   Vout = Vfb*(1 + R13/R16) + (R13/R18)*(Vfb - Vop)
 *   R13 = 10k (верх), R16 = 1k (низ), R18 = 2.2k, Vfb = 1.215 В
 *   Vout = 18.89 - 4.545 * Vop
 * Vop = 0 -> 18.9 В (на практике меньше: LM358 плохо тянет ток вниз у нуля),
 * Vop = 3.3 В -> 3.9 В. R30 подтягивает PA6 вверх -> при сбросе МК выход минимален.
 */
LmBuck_t lm =
{
  .v_set     = 5.0f,
  .trim_enable = 1,
  .v_at_op0  = 1.215f * (1.0f + 10.0f / 1.0f) + (10.0f / 2.2f) * 1.215f,
  .dv_dvop   = 10.0f / 2.2f,
  .vout_gain = ADC_VREF / ADC_FULL_SCALE / VDIV_K,
};

#define LM_V_MIN   4.0f
#define LM_V_MAX   16.0f

/* ---- Измерение загрузки ядра ---- */
volatile float cpu_load_pct;
volatile float cpu_isr_pct;
static volatile uint32_t isr_cyc_acc;   /* накопленные такты в ISR (растёт всегда) */
static uint32_t task_cyc_acc;           /* такты задач главного цикла за окно      */
/* вход в прерывание + выход + сохранение FPU-контекста: не попадают в замер dt */
#define ISR_OVERHEAD_CYCLES  30U
#define CPU_LOAD_WINDOW_MS   100U

static uint32_t ovp_cnt;
static uint32_t noreg_cnt;          /* такты подряд: скважность в упоре, выход не растёт */
#define NOREG_TRIP_CYCLES  2000U  /* 20 мс */
static void Buck_UpdateCoeffs(void);

/* ===========================================================================*/
/*  Низкоуровневые операции с выходом                                        */
/* ===========================================================================*/
static inline void Buck_OutputOff(void)
{
  TIM1->BDTR &= ~TIM_BDTR_MOE;   /* выход сразу уходит в OIS1 = 0 (OSSI = 1) */
  TIM1->CCR1  = 0;
}

static inline void Buck_OutputOn(void)
{
  TIM1->BDTR |= TIM_BDTR_MOE;
}

void Power_EmergencyOff(void)
{
  Buck_OutputOff();
}

static void Buck_Trip(BuckFault_t reason)
{
  Buck_OutputOff();
  buck.duty  = 0.0f;
  if (buck.mode != BUCK_MODE_FAULT)
  {
    buck.fault_count++;
  }
  buck.mode  = BUCK_MODE_FAULT;
  if (buck.fault == BUCK_FAULT_NONE)
  {
    buck.fault      = reason;       /* запоминаем первую причину */
    buck.last_fault = reason;
  }
}

/* ===========================================================================*/
/*  Инициализация                                                            */
/* ===========================================================================*/
static void DebugPin_Init(void)
{
  /* PB2 (TE7): выход push-pull, высокая скорость. Тактирование GPIOB включил Куб */
  DBG_PIN_PORT->MODER   = (DBG_PIN_PORT->MODER & ~(3UL << (DBG_PIN * 2U))) | (1UL << (DBG_PIN * 2U));
  DBG_PIN_PORT->OSPEEDR |= (3UL << (DBG_PIN * 2U));
  DBG_PIN_LOW();
}

static void CycleCounter_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static void Tim1_Init(void)
{
  TIM1->CR1  = 0;                                     /* стоп */
  TIM1->BDTR = TIM_BDTR_OSSR | TIM_BDTR_OSSI;         /* MOE = 0: выход в 0 */
  /* OIS1 = 0; TRGO = OC4REF (MMS = 111). Триггер АЦП берём именно с TRGO:
   * событие CC4 у TIM1 не запускало АЦП при MOE = 0, а MOE включается только
   * из прерывания АЦП - получался замкнутый круг. OC4REF от MOE не зависит. */
  TIM1->CR2  = (7UL << TIM_CR2_MMS_Pos);

  TIM1->PSC = 0;
  TIM1->ARR = BUCK_PWM_ARR;                           /* 100 МГц / 1000 = 100 кГц */
  TIM1->RCR = 0;

  /* CH1: PWM mode 1, предзагрузка CCR1 */
  TIM1->CCMR1 = (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
  /* CH4: PWM mode 2 (OC4REF поднимается при CNT = CCR4) - триггер АЦП */
  TIM1->CCMR2 = (7UL << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;

  TIM1->CCR1 = 0;
  TIM1->CCR4 = BUCK_PWM_ARR / 2U;

  /* CH4 на ножку не выводим (CC4E = 0): нужен только внутренний OC4REF */
  TIM1->CCER = TIM_CCER_CC1E;

  TIM1->CR1 = TIM_CR1_ARPE;
  TIM1->EGR = TIM_EGR_UG;                             /* загрузить предзагрузку */
  TIM1->SR  = 0;
  TIM1->CR1 |= TIM_CR1_CEN;                           /* счётчик крутится всегда:
                                                         АЦП и защита работают и
                                                         при выключенном ключе */
}

static void Tim3_Init(void)
{
  TIM3->CR1   = 0;
  TIM3->PSC   = 0;
  TIM3->ARR   = LM_PWM_ARR;                           /* 25 кГц, 4000 шагов */
  TIM3->CCMR1 = (6UL << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;
  TIM3->CCR1  = LM_PWM_ARR + 1U;                      /* 100% = как подтяжка R30 */
  TIM3->CCER  = TIM_CCER_CC1E;
  TIM3->CR1   = TIM_CR1_ARPE;
  TIM3->EGR   = TIM_EGR_UG;
  TIM3->CR1  |= TIM_CR1_CEN;
}

static void Adc_Init(void)
{
  ADC1->CR2 &= ~ADC_CR2_ADON;

  /* Время выборки: IN0 (MCU buck) 28 тактов, IN4 (LM25116) 84 такта */
  ADC1->SMPR2 = (ADC1->SMPR2 & ~(ADC_SMPR2_SMP0 | ADC_SMPR2_SMP4))
              | (ADC_SMP_28 << ADC_SMPR2_SMP0_Pos)
              | (ADC_SMP_84 << ADC_SMPR2_SMP4_Pos);

  /* Регулярная группа: 1 преобразование, IN4, запуск программно из главного цикла */
  ADC1->SQR1 = 0;
  ADC1->SQR3 = 4U;

  /* Injected-группа: 1 преобразование. ВНИМАНИЕ: при JL = 0 у STM32F4
   * преобразуется канал из JSQ4 (а не JSQ1), результат в JDR1 */
  ADC1->JSQR = (0UL << ADC_JSQR_JL_Pos) | (0UL << ADC_JSQR_JSQ4_Pos);

  /* Триггер injected: TIM1_TRGO (JEXTSEL = 0001), по фронту (JEXTEN = 01) */
  ADC1->CR2 = (ADC1->CR2 & ~(ADC_CR2_JEXTSEL | ADC_CR2_JEXTEN | ADC_CR2_CONT))
            | (1UL << ADC_CR2_JEXTSEL_Pos)
            | (1UL << ADC_CR2_JEXTEN_Pos);

  ADC1->CR1 |= ADC_CR1_JEOCIE;                       /* прерывание по концу injected */
  ADC1->SR   = 0;

  ADC1->CR2 |= ADC_CR2_ADON;
  for (volatile uint32_t i = 0; i < 1000U; i++) { }  /* tSTAB ~3 мкс */

  ADC1->CR2 |= ADC_CR2_SWSTART;                      /* первое регулярное (LM) */

  NVIC_SetPriority(ADC_IRQn, 0);                     /* самый высокий приоритет */
  NVIC_ClearPendingIRQ(ADC_IRQn);
  NVIC_EnableIRQ(ADC_IRQn);
}

static void Iwdg_Init(void)
{
  /* LSI ~32 кГц / 32 = ~1 кГц, перезагрузка 250 -> ~250 мс (LSI гуляет 17..47 кГц) */
  IWDG->KR  = 0xCCCC;          /* старт (заодно включает LSI) */
  IWDG->KR  = 0x5555;          /* доступ к PR/RLR */
  IWDG->PR  = 3;               /* /32 */
  IWDG->RLR = 250;
  while (IWDG->SR != 0) { }
  IWDG->KR  = 0xAAAA;
}

void Power_Init(void)
{
  /* Отладка: на точке останова TIM1 стоит и выход принудительно в 0,
   * IWDG не сбрасывает МК, пока ядро остановлено */
  DBGMCU->APB2FZ |= DBGMCU_APB2_FZ_DBG_TIM1_STOP;
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;

  Buck_UpdateCoeffs();   /* до первого прерывания */
  DebugPin_Init();
  CycleCounter_Init();
  Tim1_Init();
  Tim3_Init();
  Adc_Init();
  Iwdg_Init();
}

/* ===========================================================================*/
/*  Быстрый контур: прерывание по концу injected-преобразования (100 кГц)    */
/* ===========================================================================*/
void ADC_IRQHandler(void)
{
  uint32_t t0 = DWT->CYCCNT;
  DBG_PIN_HIGH();

  /* Сброс только JEOC/JSTRT (биты rc_w0), флаг EOC регулярной группы не трогаем */
  ADC1->SR = ~(ADC_SR_JEOC | ADC_SR_JSTRT);

  uint32_t raw  = ADC1->JDR1;
  float    vout = (float)raw * buck.vout_gain;
  buck.adc_raw = (uint16_t)raw;
  buck.vout    = vout;
  buck.isr_count++;

  /* ---- Защита от перенапряжения ---------------------------------------- */
  float ovp = buck.ovp_level;
  if (ovp > VOUT_ADC_MAX - 0.3f)
  {
    ovp = VOUT_ADC_MAX - 0.3f;      /* порог должен быть в пределах шкалы АЦП */
  }
  if ((vout > ovp) || (raw >= ADC_SAT_RAW))
  {
    if (++ovp_cnt >= OVP_COUNT)
    {
      Buck_Trip((raw >= ADC_SAT_RAW) ? BUCK_FAULT_ADC_SAT : BUCK_FAULT_OVP);
    }
  }
  else
  {
    ovp_cnt = 0;
  }

  /* ---- Режимы ----------------------------------------------------------- */
  float      duty = buck.duty;
  BuckMode_t req  = buck.mode_request;

  if (buck.mode == BUCK_MODE_FAULT)
  {
    duty = 0.0f;
  }
  else if ((req == BUCK_MODE_OPEN_LOOP) || (req == BUCK_MODE_CLOSED_LOOP))
  {
    if (buck.mode != req)
    {
      /* Переход в работу. Из OFF стартуем с нулевой скважности.
       * Состояние регулятора ставим "безударно": уставка начинается с
       * текущего напряжения, интегратор - так, чтобы u = текущая скважность*Vin */
      if (buck.mode == BUCK_MODE_OFF)
      {
        duty = 0.0f;
        TIM1->CCR1 = 0;
        Buck_OutputOn();            /* активный CCR1 сейчас 0 - импульсов нет */
      }
      buck.vref   = vout;
      buck.i_term = duty * buck.vin - vout;
      buck.d_term = 0.0f;
      buck.duty_filt = duty;
      for (uint32_t k = 0; k < VHIST_LEN; k++) vhist[k] = vout;
      fast_persist = 0U;
      y_prev      = vout;
      buck.mode   = req;
    }

    if (req == BUCK_MODE_OPEN_LOOP)
    {
      /* плавное изменение скважности к цели */
      float target = buck.duty_target;
      if (target > buck.duty_max) target = buck.duty_max;
      if (target < 0.0f)          target = 0.0f;

      float step = buck.duty_slew;
      if      (duty < target - step) duty += step;
      else if (duty > target + step) duty -= step;
      else                           duty  = target;
    }
    else
    {
      /* ===== ПИД по напряжению =====
       * u - "среднее напряжение на узле переключения", В. duty = u / Vin,
       * поэтому коэффициенты не зависят от входного напряжения.
       * Прямая связь по уставке: u = vref + P + I + D (I доводит потери). */

      /* плавная уставка */
      float vset = buck.v_set;
      if (vset > buck.ovp_level - 0.5f) vset = buck.ovp_level - 0.5f;
      if (vset < 0.0f)                  vset = 0.0f;
      float vref = buck.vref;
      float s    = c_slew;
      if      (vref < vset - s) vref += s;
      else if (vref > vset + s) vref -= s;
      else                      vref  = vset;
      buck.vref = vref;

      /* ---- выбор коэффициентов по режиму (CCM / DCM) ----
       * В CCM скважность ~ Vref/Vin (+ потери), т.е. r ~ 1..1.1.
       * В DCM для того же напряжения нужна заметно меньшая скважность. */
      float kp = buck.kp, ki = buck.ki, kd = buck.kd;
      float alpha = 0.0f;
      if (buck.sched_enable)
      {
        float d_ccm = vref * c_inv_vin;
        if (d_ccm < 0.02f) d_ccm = 0.02f;

        /* Резкий провал при лёгкой нагрузке = подключили нагрузку:
         * сразу считаем режим "непрерывный ток" и убираем отрицательный
         * интегратор, накопленный в режиме лёгкой нагрузки */
        /* Сравниваем средние по 4 отсчётам (сейчас и ~50 мкс назад) и
         * требуем 2 отсчёта подряд: одиночный всплеск помехи в АЦП
         * (звон узла переключения на лёгкой нагрузке) больше не срабатывает.
         * Текущий отсчёт ещё не записан в историю, поэтому "сейчас" =
         * текущий + 3 последних. */
        float v_new = vout;
        float v_old = 0.0f;
        for (uint32_t k = 1U; k <= 3U; k++)
        {
          v_new += vhist[(vhist_idx + VHIST_LEN - k) % VHIST_LEN];
        }
        for (uint32_t k = 4U; k <= 7U; k++)
        {
          v_old += vhist[(vhist_idx + VHIST_LEN - k) % VHIST_LEN];
        }
        v_new *= 0.25f;
        v_old *= 0.25f;

        if (((vref - v_new) > buck.sched_fast_err) &&
            ((v_old - v_new) > buck.sched_fast_drop) &&
            (buck.duty_filt < buck.sched_r_hi * d_ccm))
        {
          fast_persist++;
        }
        else
        {
          fast_persist = 0U;
        }

        if (fast_persist == 2U)               /* срабатываем один раз */
        {
          buck.duty_filt = d_ccm;
          if (buck.i_term < 0.0f) buck.i_term = 0.0f;
          buck.fast_trig_count++;
        }

        float r    = buck.duty_filt / d_ccm;
        float span = buck.sched_r_hi - buck.sched_r_lo;
        if (span < 0.01f) span = 0.01f;
        alpha = (buck.sched_r_hi - r) / span;
        if (alpha < 0.0f) alpha = 0.0f;
        if (alpha > 1.0f) alpha = 1.0f;
        kp += alpha * (buck.kp_dcm - kp);
        ki += alpha * (buck.ki_dcm - ki);
        kd += alpha * (buck.kd_dcm - kd);
      }
      buck.sched_alpha = alpha;
      vhist[vhist_idx] = vout;
      vhist_idx = (vhist_idx + 1U) % VHIST_LEN;

      float e = vref - vout;
      float p = kp * e;

      /* D по измерению (а не по ошибке): нет "пинка" при смене уставки.
       * Фильтр 1-го порядка: d = a*d - Kd/(Tf+Ts) * (y - y_prev) */
      float d = c_d_a * buck.d_term - kd * c_d_inv * (vout - y_prev);
      y_prev  = vout;

      float i     = buck.i_term;
      float u_max = buck.duty_max * buck.vin;
      float u_pre = vref + p + i + d;

      /* anti-windup: не интегрируем, если выход в упоре и ошибка тянет дальше */
      if (!(((u_pre >= u_max) && (e > 0.0f)) || ((u_pre <= 0.0f) && (e < 0.0f))))
      {
        i += ki * BUCK_TS * e;
        if (i >  buck.vin) i =  buck.vin;
        if (i < -buck.vin) i = -buck.vin;
      }

      float u = vref + p + i + d;
      buck.err    = e;
      buck.p_term = p;
      buck.i_term = i;
      buck.d_term = d;
      buck.u      = u;

      duty = u * c_inv_vin;
      if (duty > buck.duty_max) duty = buck.duty_max;
      if (duty < 0.0f)          duty = 0.0f;
      buck.duty_filt += 0.02f * (duty - buck.duty_filt);   /* ~0.5 мс */

      /* Защита "нет регулирования": если вход пропал (или КЗ/перегрузка),
       * регулятор упирается в duty_max, интегратор копится, и при появлении
       * входа будет бросок напряжения. Лучше выключиться. */
      if ((duty >= buck.duty_max - 0.001f) && (vref > 1.0f) && (vout < 0.5f * vref))
      {
        if (++noreg_cnt >= NOREG_TRIP_CYCLES)
        {
          Buck_Trip(BUCK_FAULT_NO_REG);
          duty = 0.0f;
        }
      }
      else
      {
        noreg_cnt = 0;
      }
    }
  }
  else
  {
    if (buck.mode != BUCK_MODE_OFF)
    {
      Buck_OutputOff();
      buck.mode = BUCK_MODE_OFF;
    }
    duty = 0.0f;
  }

  /* ---- Обновление ШИМ (применится со следующего периода) ----------------- */
  if (duty > buck.duty_max) duty = buck.duty_max;
  if (duty < 0.0f)          duty = 0.0f;
  buck.duty = duty;

  uint32_t period = BUCK_PWM_ARR + 1U;
  uint32_t ccr1   = (uint32_t)(duty * (float)period + 0.5f);
  uint32_t ccr4;

  /* Точка выборки: середина более длинного интервала (вкл или выкл) */
  if (ccr1 >= period / 2U)
  {
    ccr4 = ccr1 / 2U;
  }
  else
  {
    ccr4 = (ccr1 + period) / 2U;
  }
  ccr4 = (ccr4 > ADC_SAMPLE_LEAD) ? (ccr4 - ADC_SAMPLE_LEAD) : 0U;
  if (ccr4 < CCR4_GUARD)                 ccr4 = CCR4_GUARD;
  if (ccr4 > BUCK_PWM_ARR - CCR4_GUARD)  ccr4 = BUCK_PWM_ARR - CCR4_GUARD;

  if ((buck.mode == BUCK_MODE_OPEN_LOOP) || (buck.mode == BUCK_MODE_CLOSED_LOOP))
  {
    TIM1->CCR1 = ccr1;
  }
  else
  {
    TIM1->CCR1 = 0;
  }
  TIM1->CCR4 = ccr4;

  DBG_PIN_LOW();
  uint32_t dt = DWT->CYCCNT - t0;
  isr_cyc_acc += dt + ISR_OVERHEAD_CYCLES;
  buck.isr_cycles = dt;
  if (dt > buck.isr_cycles_max) buck.isr_cycles_max = dt;
}

/* ===========================================================================*/
/*  Медленные задачи (главный цикл)                                          */
/* ===========================================================================*/
static void Lm_Update(void)
{
  /* Измерение: регулярное преобразование IN4, запускается раз в 1 мс */
  if (ADC1->SR & ADC_SR_EOC)
  {
    uint16_t raw = (uint16_t)ADC1->DR;              /* чтение сбрасывает EOC */
    lm.adc_raw = raw;
    float v = (float)raw * lm.vout_gain;
    lm.v_meas += 0.1f * (v - lm.v_meas);            /* простой ФНЧ ~10 мс */
  }
  ADC1->CR2 |= ADC_CR2_SWSTART;

  /* Уставка по модели + медленная интегральная подстройка по измерению */
  float v = lm.v_set;
  if (v < LM_V_MIN) v = LM_V_MIN;
  if (v > LM_V_MAX) v = LM_V_MAX;

  if (lm.trim_enable)
  {
    float t = lm.trim + 0.002f * (v - lm.v_meas);   /* раз в 1 мс -> ~0.5 с */
    if (t >  1.0f) t =  1.0f;                        /* модель не может врать */
    if (t < -1.0f) t = -1.0f;                        /* больше чем на 1 В     */
    lm.trim = t;
  }
  else
  {
    lm.trim = 0.0f;
  }

  float vop  = (lm.v_at_op0 - (v + lm.trim)) / lm.dv_dvop;
  float duty = vop / ADC_VREF;
  if (duty < 0.0f) duty = 0.0f;
  if (duty > 1.0f) duty = 1.0f;
  lm.duty = duty;

  TIM3->CCR1 = (uint32_t)(duty * (float)(LM_PWM_ARR + 1U) + 0.5f);
}

/* Пересчёт коэффициентов ПИД из удобных величин (можно менять на ходу) */
static void Buck_UpdateCoeffs(void)
{
  float ts = BUCK_TS;
  float fd = buck.d_filter_hz;
  if (fd < 100.0f) fd = 100.0f;
  float tf = 1.0f / (2.0f * 3.14159265f * fd);

  float vin = buck.vin;
  if (vin < 5.0f) vin = 5.0f;

  c_d_a     = tf / (tf + ts);
  c_d_inv   = 1.0f / (tf + ts);
  c_slew    = buck.vref_slew * ts;
  c_inv_vin = 1.0f / vin;
}

static void Buck_Supervise(void)
{
  static uint32_t last_isr_count;
  static uint32_t stall_ms;

  /* Прерывание АЦП должно приходить ~100 раз за 1 мс */
  uint32_t cnt = buck.isr_count;
  if (cnt == last_isr_count)
  {
    if (++stall_ms >= 2U)
    {
      Buck_Trip(BUCK_FAULT_ISR_STALL);
    }
  }
  else
  {
    stall_ms = 0;
  }
  last_isr_count = cnt;

  /* Автоперезапуск ("hiccup"): авария держится restart_delay_ms, потом
   * сброс. Если запрошен режим работы, ISR сам стартует заново с плавным
   * пуском. Причина не ушла (нет входа, КЗ) - снова авария, снова пауза. */
  static uint32_t fault_ms;
  uint8_t do_clear = 0;
  if (buck.mode == BUCK_MODE_FAULT)
  {
    if (++fault_ms >= buck.restart_delay_ms)
    {
      BuckMode_t req = buck.mode_request;
      if (buck.auto_restart &&
          ((req == BUCK_MODE_OPEN_LOOP) || (req == BUCK_MODE_CLOSED_LOOP)))
      {
        do_clear = 1;
      }
    }
  }
  else
  {
    fault_ms = 0;
  }

  /* Ручной сброс: buck.cmd_clear_fault = 1 (режим mode_request сохраняется,
   * чтобы остаться выключенным - сначала mode_request = 0) */
  if (buck.cmd_clear_fault || do_clear)
  {
    NVIC_DisableIRQ(ADC_IRQn);
    buck.cmd_clear_fault = 0;
    fault_ms             = 0;
    stall_ms             = 0;
    buck.mode            = BUCK_MODE_OFF;
    buck.fault           = BUCK_FAULT_NONE;
    buck.duty            = 0.0f;
    buck.isr_cycles_max  = 0;
    ovp_cnt              = 0;
    noreg_cnt            = 0;
    NVIC_EnableIRQ(ADC_IRQn);
  }
}

static void Cpu_LoadUpdate(uint32_t now_ms)
{
  static uint32_t win_start_ms;
  static uint32_t win_start_cyc;
  static uint32_t win_start_isr;

  if ((now_ms - win_start_ms) < CPU_LOAD_WINDOW_MS)
  {
    return;
  }

  uint32_t cyc   = DWT->CYCCNT;
  uint32_t isr   = isr_cyc_acc;
  uint32_t total = cyc - win_start_cyc;
  uint32_t isr_w = isr - win_start_isr;

  if ((win_start_ms != 0U) && (total != 0U))
  {
    cpu_isr_pct  = 100.0f * (float)isr_w / (float)total;
    cpu_load_pct = 100.0f * (float)(isr_w + task_cyc_acc) / (float)total;
  }

  win_start_ms  = now_ms;
  win_start_cyc = cyc;
  win_start_isr = isr;
  task_cyc_acc  = 0;
}

/*
 * Тестовый автомат. Опыты (8 с каждый, по кругу):
 *   1: обычная работа, замкнутый контур 5 В
 *   2: без быстрого переключения (sched_fast_err = 100 В)
 *   3: без переключения коэффициентов (только набор CCM)
 *   4..7: разомкнутый контур, скважность 3 / 5 / 8 / 12 %
 * Нагрузку при опытах 4..7 держать ту же, что сейчас (генератор в паузе):
 * совсем без нагрузки выход может подняться до порога защиты 13 В
 * (сработает защита, через 1 с перезапуск - это не страшно).
 */
volatile uint8_t test_stage;

__attribute__((unused)) static void TestSeq_Apply(uint8_t st)
{
  static const float open_duty[4] = { 0.03f, 0.05f, 0.08f, 0.12f };

  buck.v_set          = 5.0f;
  buck.sched_enable   = 1;
  buck.sched_fast_err = 0.10f;

  switch (st)
  {
    case 1: buck.mode_request = BUCK_MODE_CLOSED_LOOP;                          break;
    case 2: buck.mode_request = BUCK_MODE_CLOSED_LOOP; buck.sched_fast_err = 100.0f; break;
    case 3: buck.mode_request = BUCK_MODE_CLOSED_LOOP; buck.sched_enable = 0;   break;
    default:
      buck.duty_target  = open_duty[st - 4U];
      buck.mode_request = BUCK_MODE_OPEN_LOOP;
      break;
  }
}

static void TestSeq_Process(uint32_t now_ms)
{
#if TEST_SEQ_ENABLE
  static uint32_t stage_start;
  if ((test_stage == 0U) || ((now_ms - stage_start) >= TEST_SEQ_STAGE_MS))
  {
    stage_start = now_ms;
    test_stage  = (uint8_t)((test_stage % TEST_SEQ_STAGES) + 1U);
    TestSeq_Apply(test_stage);
  }
#else
  (void)now_ms;
#endif
}

void Power_Process(void)
{
  static uint32_t last_tick;

  IWDG->KR = 0xAAAA;                         /* главный цикл жив */

  uint32_t now = HAL_GetTick();
  if (now != last_tick)
  {
    last_tick = now;

    /* время задач без учёта прерываний, которые их вытесняли */
    uint32_t t0   = DWT->CYCCNT;
    uint32_t isr0 = isr_cyc_acc;
    Buck_UpdateCoeffs();
    Buck_Supervise();
    Lm_Update();
    task_cyc_acc += (DWT->CYCCNT - t0) - (isr_cyc_acc - isr0);

    Cpu_LoadUpdate(now);
    TestSeq_Process(now);
  }
}
