/**
  ******************************************************************************
  * @file    power.h
  * @brief   Управление двумя DC-DC на плате STM32 DC-DC:
  *            - "MCU buck": V3 + IR2127 + L3 + D8, полностью под управлением МК
  *              (ШИМ PA8/TIM1_CH1, обратная связь PA0/ADC1_IN0);
  *            - "LM buck":  LM25116, МК только задаёт уставку подмешиванием в FB
  *              (ШИМ PA6/TIM3_CH1 -> RC -> LM358 -> R18, измерение PA4/ADC1_IN4).
  *
  *          Вся настройка TIM1/TIM3/ADC1 для силовой части сделана здесь на
  *          регистрах, ПОСЛЕ инициализации от CubeMX. Поэтому перегенерация
  *          проекта в Кубе её не ломает.
  ******************************************************************************
  */
#ifndef POWER_H
#define POWER_H

#include <stdint.h>

/* ---- Параметры силовой части ---------------------------------------------*/
#define PWR_TIM_CLK_HZ        100000000UL   /* TIM1 тактируется от APB2 x1 = 100 МГц */
#define BUCK_PWM_FREQ_HZ      100000UL      /* частота ШИМ MCU buck                */
#define BUCK_PWM_ARR          (PWR_TIM_CLK_HZ / BUCK_PWM_FREQ_HZ - 1U)  /* 999 */

#define LM_PWM_FREQ_HZ        25000UL       /* ШИМ "ЦАП" для LM25116 (TIM3, 100 МГц) */
#define LM_PWM_ARR            (PWR_TIM_CLK_HZ / LM_PWM_FREQ_HZ - 1U)    /* 3999 */

/* Делители обратной связи: R21 33k / R26 10k и R28 33k / R29 10k */
#define VDIV_K                (10.0f / (33.0f + 10.0f))
#define ADC_VREF              3.3f
#define ADC_FULL_SCALE        4095.0f
/* Предел шкалы АЦП по выходу: 3.3 / 0.2326 = 14.19 В. Выше МК ничего не видит! */
#define VOUT_ADC_MAX          (ADC_VREF / VDIV_K)

/* ---- Режимы MCU buck ------------------------------------------------------*/
typedef enum
{
  BUCK_MODE_OFF = 0,      /* ключ выключен, АЦП работает, защита работает     */
  BUCK_MODE_OPEN_LOOP,    /* фиксированная скважность с плавным нарастанием   */
  BUCK_MODE_CLOSED_LOOP,  /* ПИД по напряжению, уставка buck.v_set           */
  BUCK_MODE_FAULT         /* авария: ключ выключен до сброса buck.cmd_clear_fault */
} BuckMode_t;

typedef enum
{
  BUCK_FAULT_NONE = 0,
  BUCK_FAULT_OVP,         /* перенапряжение на выходе                         */
  BUCK_FAULT_ISR_STALL,   /* прерывание АЦП перестало приходить               */
  BUCK_FAULT_ADC_SAT,     /* АЦП в насыщении: выход > ~14.2 В, не видим его   */
  BUCK_FAULT_NO_REG       /* скважность в упоре, а выход < 50% уставки 20 мс:
                             нет входа, КЗ или перегрузка                   */
} BuckFault_t;

/* Всё, что удобно смотреть/менять из STM32CubeMonitor, лежит в этих структурах */
typedef struct
{
  /* --- команды (пишем из CubeMonitor) --- */
  volatile BuckMode_t  mode_request;     /* желаемый режим                       */
  volatile float       duty_target;      /* открытый контур: целевая скважность 0..1 */
  volatile float       duty_slew;        /* макс. изменение скважности за такт ШИМ */
  volatile float       duty_max;         /* ограничение скважности (бутстреп!)   */
  volatile float       ovp_level;        /* порог защиты от перенапряжения, В    */
  volatile uint8_t     cmd_clear_fault;  /* 1 = сбросить аварию сейчас (режим mode_request сохраняется) */
  volatile uint8_t     auto_restart;     /* 1 = после аварии сам перезапускается ("hiccup") */
  volatile uint32_t    restart_delay_ms; /* пауза перед автоперезапуском, мс     */

  /* --- состояние (только чтение) --- */
  volatile BuckMode_t  mode;
  volatile BuckFault_t fault;            /* текущая авария (NONE после сброса)  */
  volatile BuckFault_t last_fault;       /* последняя авария (не сбрасывается)  */
  volatile uint32_t    fault_count;      /* сколько раз срабатывала защита      */
  volatile float       duty;             /* текущая скважность                   */
  volatile float       vout;             /* выходное напряжение, В               */
  volatile uint16_t    adc_raw;
  volatile uint32_t    isr_count;        /* счётчик прерываний (живость контура) */
  volatile uint32_t    isr_cycles;       /* длительность ISR в тактах CPU        */
  volatile uint32_t    isr_cycles_max;

  /* --- калибровка --- */
  volatile float       vout_gain;        /* В на отсчёт АЦП (подстроить по мультиметру) */

  /* --- замкнутый контур: команды --- */
  volatile float       v_set;            /* уставка выхода, В                    */
  volatile float       vref_slew;        /* скорость изменения уставки, В/с      */
  volatile float       vin;              /* входное напряжение, В (пока константа) */
  volatile float       kp;               /* ПИД: В скважности*Vin на 1 В ошибки  */
  volatile float       ki;               /* 1/с                                  */
  volatile float       kd;               /* с                                    */
  volatile float       d_filter_hz;      /* полюс фильтра производной, Гц        */

  /* --- переключение коэффициентов по режиму (gain scheduling) ---
   * Режим определяется по r = скважность / (Vref/Vin):
   *   r >= sched_r_hi -> ток дросселя непрерывный (CCM), набор kp/ki/kd;
   *   r <= sched_r_lo -> прерывистый (DCM, лёгкая нагрузка), набор *_dcm;
   *   между ними - плавное смешивание. */
  volatile uint8_t     sched_enable;     /* 1 - включено, 0 - всегда набор CCM   */
  volatile float       kp_dcm;
  volatile float       ki_dcm;
  volatile float       kd_dcm;
  volatile uint32_t    fast_trig_count;  /* сколько раз сработало быстрое переключение
                                            (без нагрузки должно стоять на месте) */
  volatile float       sched_r_hi;
  volatile float       sched_r_lo;
  volatile float       sched_fast_err;   /* провал больше этого (В) при лёгкой нагрузке ->
                                            сразу набор CCM и сброс отриц. интегратора */
  volatile float       sched_fast_drop;  /* ...и выход упал больше этого (В) за последние
                                            50 мкс: отличает подключение нагрузки
                                            от медленного спада без нагрузки       */

  /* --- замкнутый контур: состояние (только чтение) --- */
  volatile float       vref;             /* текущая (плавно идущая) уставка      */
  volatile float       err;
  volatile float       p_term;
  volatile float       i_term;
  volatile float       d_term;
  volatile float       u;                /* выход регулятора, В (= duty * Vin)   */
  volatile float       duty_filt;        /* сглаженная скважность (~0.5 мс)      */
  volatile float       sched_alpha;      /* 0 = набор CCM, 1 = набор DCM         */
} Buck_t;

typedef struct
{
  volatile float    v_set;              /* уставка выхода LM25116, В            */
  volatile float    v_meas;             /* измеренное напряжение (фильтр), В    */
  volatile float    duty;               /* текущая скважность TIM3              */
  volatile uint16_t adc_raw;

  /* Модель подмешивания в FB (см. power.c), можно подстроить по факту */
  volatile float    v_at_op0;           /* Vout при Vop = 0 В                   */
  volatile float    dv_dvop;            /* на сколько В падает Vout на 1 В Vop  */
  volatile float    vout_gain;

  /* Медленная подстройка по измерению PA4: убирает ошибку модели и разброс
   * резисторов. Быстро напряжение держит сама LM25116, МК только чуть
   * сдвигает уставку (постоянная времени ~0.5 с). */
  volatile uint8_t  trim_enable;        /* 1 - подстройка включена              */
  volatile float    trim;               /* текущая поправка уставки, В          */
} LmBuck_t;

extern Buck_t   buck;
extern LmBuck_t lm;

/* Загрузка ядра, обновляется раз в 100 мс:
 *   cpu_load_pct - всего (прерывание регулятора + задачи главного цикла), %
 *   cpu_isr_pct  - только прерывание регулятора (100 кГц), %
 * Остальное время главный цикл крутится вхолостую - это запас под новые функции. */
extern volatile float cpu_load_pct;
extern volatile float cpu_isr_pct;

/* ---- Тестовый автомат: сам перебирает опыты по кругу ----------------------
 * Нужен, когда осциллограф далеко от ПК. Номер опыта = число коротких
 * вспышек LD2 (PB5) в серии; LD3 (PB6) горит в опытах с разомкнутым контуром.
 * Включается TEST_SEQ_ENABLE = 1 (ниже). Для обычной работы поставить 0. */
#define TEST_SEQ_ENABLE      0
#define TEST_SEQ_STAGE_MS    8000U    /* длительность одного опыта */
#define TEST_SEQ_STAGES      7U
extern volatile uint8_t test_stage;   /* 0 = автомат выключен, иначе 1..7 */

void Power_Init(void);          /* вызвать после всех MX_xxx_Init()                */
void Power_Process(void);       /* вызывать из главного цикла как можно чаще      */
void Power_EmergencyOff(void);  /* мгновенно выключить ключ (можно из HardFault)  */

#endif /* POWER_H */
