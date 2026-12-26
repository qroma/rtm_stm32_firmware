#pragma once
#include <Arduino.h>

// --- Піни керування НВЧ-комутатором HMC349 ---
constexpr uint8_t PIN_SW_V1       = D8;  // Керування станом SPDT (Антена / Еталон)
constexpr uint8_t PIN_SW_EN       = D9;  // Enable комутатора (LOW = активний для HMC349ALP4CE)
constexpr uint8_t PIN_ADC_DET     = A0;  // Вхід АЦП від детектора (PA0 / ADC1_IN1)

// --- Часові параметри модуляції (Схема Дікке) ---
//constexpr uint32_t DICKE_FREQ_HZ        = 20;                       // частота 20 Гц
constexpr uint32_t DICKE_FREQ_HZ    = 2;
constexpr uint32_t HALF_PERIOD_US       = 500000UL / DICKE_FREQ_HZ; // 250 мс при поточних 2 Гц
constexpr uint32_t BLANKING_TIME_US = 200000; // 200 мс; близько 50 мс лишається на фазу
//constexpr uint32_t BLANKING_TIME_US     = 20000;                    // Пауза 20 мс (залишається 5000 мкс під 2048 мкс АЦП)

// --- Параметри апаратного оцифрування (TIM6 -> ADC1 -> DMA1_Channel1) ---
// 256 вибірок на 125 кГц тривають 2048 мкс
constexpr uint32_t ADC_SAMPLE_RATE_HZ   = 125000;  // Точний дільник 72 МГц (72 000 000 / 125 000 = 576)
constexpr size_t   ADC_SAMPLES_PER_HALF = 256;     // Кількість вибірок DMA за одну напівфазу
constexpr float    TRIM_PERCENTAGE      = 0.125f;  // Відсікання 12.5% знизу і зверху (по 32 із 256 -> 192 валідні)
constexpr float    ADC_VREF_MV          = 3300.0f; // Опорна напруга АЦП у мВ (3.3 В)
constexpr float    ADC_MAX_COUNTS       = 4095.0f; // 12-бітний АЦП

// --- Децимація та компенсація асиметрії k(t) ---
constexpr uint32_t TARGET_TELEMETRY_HZ  = 10;      // Бажана гранична частота; зараз джерело дає 2 Гц
constexpr uint16_t DECIMATION_FACTOR    = (DICKE_FREQ_HZ >= TARGET_TELEMETRY_HZ)
                                              ? static_cast<uint16_t>(DICKE_FREQ_HZ / TARGET_TELEMETRY_HZ)
                                              : 1U; // 1 при 2 Гц; 20 при 200 Гц і цілі 10 Гц
constexpr size_t   INTERP_BUFFER_SIZE   = 300;     // 300 відліків: 150 с при поточних 2 Гц
constexpr uint32_t I2C_POLL_INTERVAL_MS = 1000;    // Період опитування термодатчика еталона (1 с)

// --- Параметри алгоритму девіації Аллана ---
constexpr size_t   ALLAN_WINDOW_SIZE    = 128;     // Оперативне вікно відліків (64 с при 2 Гц; m до 32 -> tau до 16 с)
constexpr size_t   ALLAN_MIN_SAMPLES    = 32;      // Мінімум відліків для старту оцінки (16 с при 2 Гц)
constexpr size_t   ALLAN_EVAL_STEP      = 8;       // Перерахунок кожні 8 відліків (4 с при 2 Гц)
constexpr size_t   ALLAN_MEDIAN_LEN     = 5;       // Довжина медіанного фільтра стабілізації tau_opt (2.3.5)
// --- Параметри RFI-детектора (відбракування насичення та імпульсів) ---
constexpr float    RFI_SAT_THRESHOLD_MV = 3100.0f;  // Поріг насичення АЦП (макс. 3300 мВ)
constexpr float    RFI_ET_JUMP_MV       = 20.0f;    // Макс. допустимий стрибок еталона v_et_mv
constexpr float    RFI_ET_EMA_ALPHA     = 0.10f;    // Згладжування базової лінії v_et_mv
constexpr float    DEFAULT_K_CAL        = 1.21f;   // Крутизна k_cal (синхронізовано з профілем ПК-клієнта)
constexpr float    DEFAULT_DT_DOP       = 0.20f;   // Допустима похибка готовності системи (0.2 °C)

// --- Параметри логарифмічного детектора ADL5902 для програмної лінеаризації ---
constexpr float    DETECTOR_SLOPE_MV_DB = 53.0f;   // Типова крутизна ADL5902 (~53 мВ/дБ)
constexpr float    DETECTOR_V_REF_MV    = 1500.0f; // Опорна точка нормування (~ -30 дБм) для точності float

// --- Інтерфейси ---
constexpr uint32_t UART_BAUD_RATE       = 460800;  // Висока швидкість VCP ST-LINK (~2 мс на кадр CSV)
constexpr uint8_t  SHT3X_I2C_ADDR       = 0x44;    // Адреса I2C датчика температури еталона (SHT3x)
constexpr size_t   CAL_ASYM_SAMPLES     = 10;      // 10 децимованих відліків = 1.0 с усереднення калібрування k
